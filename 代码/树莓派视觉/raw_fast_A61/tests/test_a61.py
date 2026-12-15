"""Motion-only replay and action gating; synthetic captures, no real devices."""
from pathlib import Path
import sys
import threading
import unittest
from collections import deque
from types import SimpleNamespace
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT.parent/'.cv-deps'))
sys.path.insert(0,str(ROOT/'backups/vision_c667_raw_fast'))
import cv2
import numpy as np
from raw_motion import MotionGate
from raw_observation import Monitor,Responder,Observation,packet
from dual_camera_preview import Camera
from route2_top_center import EdgeRawTarget
from ring_metric import RingMetric
from stacking_vision import DIRECTIONS
from test_a52 import Clock,Port,decode

COLOURS={'RED':(0,0,210),'YELLOW':(0,200,230),'BLUE':(210,0,0),
         'BLACK':(25,25,25),'GREEN':(0,180,0),'LIGHTBLUE':(220,180,30)}


def image(color='RED', shift=(0.,0.), present=True):
    frame=np.full((300,400,3),190,np.uint8)
    if present:
        disk=np.full_like(frame,190)
        cv2.circle(disk,(200,150),40,COLOURS[color],-1,cv2.LINE_AA)
        frame=cv2.warpAffine(disk,np.float32([[1,0,shift[0]],[0,1,shift[1]]]),
                             (400,300),borderValue=(190,190,190))
    # Stationary clamp-like edges OUTSIDE the material's rim are irrelevant.
    cv2.rectangle(frame,(95,85),(135,225),(245,245,245),-1)
    cv2.line(frame,(100,90),(130,210),(15,15,15),7)
    return frame


def item(color='RED',offset=(0.,0.)):
    return dict(center=np.array([200.,150.]),rim=np.array([200.,150.])+40*DIRECTIONS,
                color=color,source='TOP',height_uncertain=False,offset=offset,radius_px=40.)


def captures(color='RED', speed=0., shifts=None):
    # 5px/mm; 40ms independent acquisition intervals.
    return [(image(color,(speed*.04*i*5,0) if shifts is None else shifts[i-1]),i+1,.04*i)
            for i in range(1,7)]


class MotionTests(unittest.TestCase):
    def setUp(self):
        cv2.setNumThreads(2)
        self.gate=MotionGate(lambda center,shifts:shifts*.2)

    def test_static_all_six_colours_without_second_full_detection(self):
        for color in COLOURS:
            with self.subTest(color=color):
                result=self.gate.evaluate(image(color),1,0.,item(color),captures(color))
                self.assertTrue(result.correction,result.status)
                self.assertTrue(result.pickup,result.status)

    def test_continuous_movement_both_axes_is_rejected(self):
        for axis in (0,1):
            shifts=[np.eye(2)[axis]*i*2 for i in range(1,7)]
            result=self.gate.evaluate(image(),1,0.,item(),captures(shifts=shifts))
            self.assertFalse(result.correction,result.status)
            self.assertFalse(result.pickup,result.status)

    def test_correction_and_pickup_have_distinct_motion_limits(self):
        result=self.gate.evaluate(image(),1,0.,item(),captures(speed=5.))
        self.assertTrue(result.correction,result.status)
        self.assertFalse(result.pickup,result.status)

    def test_short_span_is_waiting_not_a_stop(self):
        result=self.gate.evaluate(image(),1,0.,item(),captures()[:2])
        self.assertFalse(result.correction);self.assertFalse(result.pickup)
        self.assertTrue(result.waiting)

    def test_departure_return_occlusion_and_colour_switch_are_rejected(self):
        history=captures(shifts=[(0,0),(0,0),(10,0),(0,0),(0,0),(0,0)])
        self.assertFalse(self.gate.evaluate(image(),1,0.,item(),history).correction)
        for changed in (image(present=False), image('BLUE')):
            history=captures();history[3]=(changed,5,.16)
            self.assertFalse(self.gate.evaluate(image(),1,0.,item(),history).correction)

    def test_missing_duplicate_gap_and_invalid_geometry_fail_closed(self):
        for history in [[],captures()[:1],[(image(),2,.04),(image(),2,.08)],
                        [(image(),2,.04),(image(),3,.24)]]:
            self.assertFalse(self.gate.evaluate(image(),1,0.,item(),history).pickup)
        invalid=item();invalid['rim']=np.zeros((72,2))
        self.assertFalse(self.gate.evaluate(image(),1,0.,invalid,captures()).correction)
        edge=item();edge['rim']-=190
        self.assertFalse(self.gate.evaluate(image(),1,0.,edge,captures()).correction)

    def test_uniform_exposure_change_keeps_matching_static_target(self):
        history=[(cv2.convertScaleAbs(f,alpha=.92),s,t) for f,s,t in captures()]
        result=self.gate.evaluate(image(),1,0.,item(),history)
        self.assertTrue(result.pickup,result.status)

    def test_bad_settings_cannot_silently_disable_motion_gate(self):
        for settings in [{'pickup_speed_mm_s':100}, {'match_score':0},
                         {'pickup_span_ms':30}, {'disabled':True}, {'search_px':float('nan')}]:
            with self.assertRaises(ValueError):MotionGate(lambda c,d:d,settings)

    def test_saved_material_frames_static_and_shifted(self):
        import json
        modules=ROOT/'backups/vision_c667_raw_fast'
        detector=EdgeRawTarget(RingMetric.load(modules/'ring_metric_20261129_camera2.json'),
            json.loads((modules/'raw_config.json').read_text())).observation_monitor.detector
        gate=MotionGate(detector.pixel_displacements)
        for name in ('scene_yellow_raw.jpg','synthetic_raw_red.png','scene_red_blue_raw.jpg'):
            frame=cv2.imdecode(np.frombuffer((ROOT/'tests/data'/name).read_bytes(),np.uint8),1)
            for target in detector(frame):
                with self.subTest(name=name,color=target['color']):
                    history=[(frame,i+1,.04*i) for i in range(1,7)]
                    result=gate.evaluate(frame,1,0.,target,history)
                    self.assertTrue(result.pickup,result.status)
                    moved=cv2.warpAffine(frame,np.float32([[1,0,18],[0,1,0]]),frame.shape[1::-1])
                    history[-1]=(moved,7,.24)
                    self.assertFalse(gate.evaluate(frame,1,0.,target,history).correction)


class IntegrationTests(unittest.TestCase):
    def fixture(self,offset=(0.,0.),speed=0.):
        self.clock=Clock(0.)
        self.calls=0
        def detect(frame):
            self.calls+=1;self.clock.now=.26
            return [item(offset=offset)]
        self.history=captures(speed=speed)
        self.monitor=Monitor(detect,(0,0),None,clock=self.clock,
                             motion_gate=MotionGate(lambda c,d:d*.2))
        self.monitor.activate()
        self.capture=SimpleNamespace(snapshot=lambda:(None,7,''))
        self.port=Port()
        camera=SimpleNamespace(capture=self.capture,raw_observer=self.monitor,
                               set_vision_request_mode=lambda *args:None)
        self.responder=Responder(self.port,camera,lambda *args:None,clock=self.clock)

    def test_any_colour_reference_can_correct_but_weak_aligned_target_cannot_grab(self):
        self.fixture(offset=(12.,0.),speed=5.)
        self.monitor.process(image(),1,0.,history_reader=lambda:self.history)
        result=self.monitor.snapshot()[0]
        self.assertEqual(result.color,1);self.assertTrue(result.stable)
        self.assertEqual(result.verified_sequence,7)
        self.fixture(offset=(0.,0.),speed=5.)
        self.monitor.process(image(),1,0.,history_reader=lambda:self.history)
        self.assertEqual(decode(packet(1,self.monitor.snapshot()[0],.3))[4:],['0','0','0','0'])

    def test_short_wait_reuses_full_detection_and_gets_live_history_after_detection(self):
        self.fixture();self.history=captures()[:2]
        self.monitor.process(image(),1,0.,history_reader=lambda:self.history)
        self.assertTrue(self.monitor.snapshot()[0].awaiting_motion)
        self.history=captures()
        self.monitor.process(image(),7,.24,history_reader=lambda:self.history)
        result=self.monitor.snapshot()[0]
        self.assertTrue(result.stable);self.assertEqual(self.calls,1)
        self.assertEqual((result.sequence,result.captured_at),(1,0.))

    def test_no_history_and_motion_never_send_actionable_colour_even_to_old_mcu(self):
        for history in [(),captures(speed=40.)]:
            self.fixture(offset=(12.,0.));self.history=history
            self.monitor.process(image(),1,0.,history_reader=lambda:self.history)
            fields=decode(packet(1,self.monitor.snapshot()[0],.3))
            self.assertEqual(fields[4:],['0','0','0','0'])

    def test_cancel_during_motion_check_discards_inflight_result(self):
        self.fixture()
        evaluate=self.monitor.motion_gate.evaluate
        def interrupted(*args):
            result=evaluate(*args);self.monitor.cancel();self.monitor.activate();return result
        self.monitor.motion_gate.evaluate=interrupted
        self.monitor.process(image(),1,0.,history_reader=lambda:self.history)
        self.assertIsNone(self.monitor.snapshot()[0])

    def test_delayed_uart_cannot_use_expired_motion_check(self):
        self.fixture()
        self.responder.pending=(42,-.01,0);self.responder.mode_active=True
        self.responder.last_request_at=0.
        self.monitor.latest=Observation(1,0.,1,0.,0.,True,verified_sequence=4)
        self.responder.poll(.26);self.assertFalse(self.port.tx)
        self.monitor.latest=Observation(1,0.,1,0.,0.,True,verified_sequence=7)
        self.responder.poll(.26);self.assertEqual(len(self.port.tx),1)

    def test_capture_history_disabled_and_pause_clear_old_frames(self):
        camera=Camera.__new__(Camera)
        camera.lock=threading.Lock();camera.history_enabled=False;camera.history=deque(maxlen=16)
        camera.pause_event=threading.Event();camera.frame=None
        camera.set_history(True)
        for seq in range(20):camera.history.append((image(),seq,seq*.04))
        camera.set_history(True) # repeated ROQ cannot clear useful evidence.
        self.assertEqual(len(camera.history_snapshot()),16)
        camera.set_paused(True);self.assertFalse(camera.history_snapshot())
        camera.history.append((image(),30,1.2));camera.set_history(False)
        self.assertFalse(camera.history_snapshot())


if __name__=='__main__':unittest.main()
