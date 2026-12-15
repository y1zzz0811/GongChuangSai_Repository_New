"""Production parsers/worker state with fake camera/serial; never opens hardware."""
from pathlib import Path
import math
import threading
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT.parent/'.cv-deps'))
sys.path.insert(0, str(ROOT/'backups/vision_c667_raw_fast'))
import numpy as np
import cv2
from raw_observation import Evidence, Monitor, Observation, Responder, crc8, packet, parse_request
from route2_vision import RingLink, parse_vision_request
from dual_camera_recognition import QRTransmitter, RecognitionCamera, VisionSerialService
from numbered_ring_detector import NumberedRingDetector, _TEMPLATE_FILE, _EXTRA_ONE_FILE
from ring_metric import RingMetric
from route2_top_center import EdgeRawTarget
from raw_pickup_axis_vision import RAW_FWD_SCALE
from stacking_vision import DIRECTIONS


def record(color='RED', offset=(0., 0.), **values):
    return dict(dict(source='TOP', height_uncertain=False, color=color, offset=offset), **values)


class Clock:
    def __init__(self, value=100.): self.now=value
    def __call__(self): return self.now


class Port:
    def __init__(self): self.rx=bytearray(); self.tx=[]
    @property
    def in_waiting(self): return len(self.rx)
    def read(self, count):
        data=bytes(self.rx[:count]); del self.rx[:count]; return data
    def write(self, data): self.tx.append(data); return len(data)
    def flush(self): pass


def decode(data):
    body, crc=data.strip().rsplit(b',',1)
    assert crc8(body)==int(crc,16)
    return body.decode().split(',')


class ProtocolTests(unittest.TestCase):
    def test_request_boundaries_and_crlf(self):
        for text, value in [(b'ROQ,1',1),(b'ROQ,4294967295\r',0xffffffff)]:
            self.assertEqual(parse_request(text),value)
        for text in [b'ROQ,0',b'ROQ,01',b'ROQ,-1',b'ROQ,+1',b'ROQ,4294967296',b'ROQ,1,2',b'ROQ, 1',b'roq,1',b'ROQ,1\n',b'ROQ,1\r\r',b'ROQ,1\xff']:
            self.assertIsNone(parse_request(text),text)

    def test_all_handoff_examples_crc_and_fields(self):
        examples=[b'ROR,42,901,36,4,-7200,4300,1,AF\n',b'ROR,43,908,24,4,-1800,3500,1,27\n',
                  b'ROR,44,914,28,4,-1600,3400,1,9A\n',b'ROR,45,920,18,0,0,0,0,63\n',b'ROR,46,923,19,4,-4500,3500,0,19\n']
        for expected in examples:
            fields=decode(expected)
            _,request,frame,age,color,fwd,left,stable=fields
            observation=Observation(int(frame),0.,int(color),int(fwd)/1000,int(left)/1000,bool(int(stable)))
            self.assertEqual(packet(int(request),observation,int(age)/1000),expected)

    def test_true_age_latest_frame_and_bounds(self):
        observation=Observation(0xffffffff,100.,6,-500.,500.,True)
        fields=decode(packet(0xffffffff,observation,100.0001))
        self.assertEqual(fields[3],'1');self.assertEqual(fields[5:8],['-500000','500000','1'])
        self.assertLessEqual(len(packet(0xffffffff,observation,100.1).strip()),79)
        self.assertEqual(decode(packet(1,observation,100.2001))[3],'201')
        self.assertEqual(decode(packet(1,Observation(4,0,1,1,2),.254))[3],'254')
        self.assertIsNone(packet(1,observation,99.999))
        self.assertIsNone(packet(0,observation,100.))
        self.assertEqual(decode(packet(1,Observation(0x100000000,0),0))[2],'1')
        self.assertEqual(decode(packet(1,Observation(4,0,0,400,200,True),0))[4:],['0','0','0','0'])
        self.assertIsNone(packet(1,Observation(4,0,1,500.01,0),0))


class EvidenceTests(unittest.TestCase):
    def setUp(self): self.e=Evidence()
    def stable(self, **kwargs):
        return [self.e.update([record(**kwargs)],i+1,i*.06) for i in range(3)]

    def test_independent_frames_still_require_120ms_span(self):
        samples=self.stable()
        self.assertEqual([s.stable for s in samples],[False,False,True])
        self.e.clear()
        for i in range(3):result=self.e.update([record()],i+1,i*.01)
        self.assertFalse(result.stable)
        self.e.clear()
        self.assertFalse(self.e.update([record()],1,0.).stable)
        self.assertTrue(self.e.update([record()],2,.13).stable)

    def test_unique_actual_color_not_requested_task_color(self):
        for color,number in [('RED',1),('YELLOW',2),('BLUE',3),('GREEN',4),('BLACK',5),('LIGHTBLUE',6)]:
            self.e.clear();self.assertEqual(self.stable(color=color)[-1].color,number)

    def test_full_view_keeps_offsets_beyond_old_8mm_window(self):
        result=self.stable(offset=(7.2,0.))[-1]
        self.assertTrue(result.stable);self.assertEqual(result.forward_mm,7.2)
        self.assertEqual(self.e.update([record(offset=(80.,35.))],4,.18).color,1)
        self.assertEqual(self.e.update([record(offset=(-80.,-35.))],5,.24).color,1)
        self.assertEqual(self.e.update([record(offset=(500.01,0))],6,.30).color,0)

    def test_multiple_unknown_height_and_missing_target_clear_evidence(self):
        for records in [[],[record(),record('BLUE',(1,1))],[record(),record(None,(1,1))],
                        [record(None)],[record(height_uncertain=True)],[record(offset=(math.nan,0))]]:
            self.e.clear();self.stable()
            result=self.e.update(records,4,.18)
            self.assertEqual((result.color,result.forward_mm,result.left_mm,result.stable),(0,0,0,False))
            self.assertFalse(self.e.update([record()],5,.24).stable)

    def test_target_movement_switch_occlusion_and_gap_reset(self):
        changes=[record('BLUE'),record(offset=(2.01,0)),record(track_id=99),record(radius_px=20)]
        for changed in changes:
            self.e.clear();self.stable(track_id=1,radius_px=10)
            self.assertFalse(self.e.update([changed],4,.18).stable)
        self.e.clear();self.stable()
        self.assertFalse(self.e.update([record()],4,1.13).stable)
        self.assertFalse(self.e.update([record()],4,1.3).stable)

    def test_full_view_processing_cadence_can_exceed_old_250ms_limit(self):
        self.assertFalse(self.e.update([record(offset=(12.,0.))],1,100.).stable)
        self.assertTrue(self.e.update([record(offset=(12.2,.1))],2,100.36).stable)

    def test_continuous_drift_cannot_accumulate_stable_evidence(self):
        for i in range(7):
            result=self.e.update([record(offset=(i*1.1,0))],i+1,i*.06)
            self.assertFalse(result.stable)

    def test_two_mm_peak_to_peak_jitter_is_allowed_on_both_axes(self):
        self.assertFalse(self.e.update([record(offset=(-1.,1.))],1,0.).stable)
        result=self.e.update([record(offset=(1.,-1.))],2,.13)
        self.assertTrue(result.stable)
        self.assertEqual((result.forward_mm,result.left_mm),(1.,-1.))

    def test_over_two_mm_spread_resets_each_axis_and_large_jump(self):
        for offset in [(2.01,0),(0,-2.01),(-24.730,-61.417)]:
            self.e.clear()
            first=(-15.668,21.083) if offset[0]<-20 else (0.,0.)
            self.e.update([record(offset=first)],1,0.)
            self.assertTrue(self.e.update([record(offset=first)],2,.13).stable)
            self.assertFalse(self.e.update([record(offset=offset)],3,.26).stable)

    def test_accumulated_spread_is_not_only_a_neighbour_frame_check(self):
        for seq,offset in enumerate([0.,1.5,3.],1):
            self.assertFalse(self.e.update([record(offset=(offset,0))],seq,seq*.06).stable)


class WorkerTests(unittest.TestCase):
    def fixture(self):
        self.clock=Clock();self.port=Port();self.sequence=10
        self.capture=SimpleNamespace(snapshot=lambda:(None,self.sequence,''))
        self.monitor=Monitor(lambda frame:frame,(0.,0.),8.,clock=self.clock)
        self.mode=None;self.logs=[]
        def mode(value,*args):self.mode=value
        self.camera=SimpleNamespace(capture=self.capture,raw_observer=self.monitor,set_vision_request_mode=mode)
        self.link=Responder(self.port,self.camera,lambda message,now:self.logs.append(message),clock=self.clock)
        return self.link

    def feed(self,sequence,stamp,records=None):
        self.sequence=sequence;self.clock.now=stamp+.01
        self.monitor.process([record()] if records is None else records,sequence,stamp)

    def test_reply_uses_post_request_frame_not_cached_or_next_buffer(self):
        link=self.fixture();link.begin(42,100.)
        self.feed(11,100.02);link.poll(self.clock.now);self.assertFalse(self.port.tx)
        self.feed(12,100.06);link.poll(self.clock.now)
        self.assertEqual(decode(self.port.tx[0])[1:3],['42','12'])
        self.assertEqual(decode(self.port.tx[0])[-1],'0')
        link.poll(self.clock.now);self.assertEqual(len(self.port.tx),1)
        link.begin(42,self.clock.now);self.feed(14,100.12);link.poll(self.clock.now)
        self.assertEqual(len(self.port.tx),1)

    def test_stability_from_background_frames_and_fresh_frame_each_id(self):
        link=self.fixture();link.begin(42,100.)
        for sequence,stamp in [(11,100.02),(12,100.08),(13,100.15)]:self.feed(sequence,stamp)
        link.poll(self.clock.now)
        self.assertEqual(decode(self.port.tx[-1])[-1],'1')
        link.begin(43,100.17);link.poll(100.18);self.assertEqual(len(self.port.tx),1)
        for sequence,stamp in [(14,100.19),(15,100.23)]:self.feed(sequence,stamp)
        link.poll(self.clock.now)
        self.assertEqual(decode(self.port.tx[-1])[1:3],['43','15'])
        self.assertEqual(decode(self.port.tx[-1])[-1],'1')

    def test_superseded_id_timeout_and_no_frame_never_fabricate_reply(self):
        link=self.fixture();link.begin(1,100.);link.begin(2,100.01)
        self.feed(12,100.06,[]);link.poll(self.clock.now)
        self.assertEqual(decode(self.port.tx[0])[1:3],['2','12'])
        self.assertEqual(decode(self.port.tx[0])[4:],['0','0','0','0'])
        link.begin(3,100.1);link.poll(101.1001)
        self.assertIsNone(link.pending);self.assertEqual(len(self.port.tx),1)
        self.feed(15,101.12);link.poll(self.clock.now);self.assertEqual(len(self.port.tx),1)
        link.poll(101.4);self.assertFalse(link.mode_active);self.assertIsNone(self.mode)

    def test_age_recomputed_without_200ms_rejection_but_pre_activation_rejected(self):
        link=self.fixture();link.begin(1,100.);self.feed(12,100.02)
        self.clock.now=100.274;link.poll(100.10)
        self.assertEqual(len(self.port.tx),1)
        self.assertGreaterEqual(int(decode(self.port.tx[0])[3]),254)
        self.monitor.process([record()],13,99.9)
        self.assertIsNone(self.monitor.snapshot()[0])
        link.begin(2,100.30);self.feed(14,100.34);link.poll(self.clock.now)
        self.assertEqual(decode(self.port.tx[-1])[-1],'0')

    def test_processing_itself_can_exceed_200ms(self):
        link=self.fixture();link.begin(1,100.)
        def detect(frame):self.clock.now=100.30;return [record()]
        self.monitor.detector=detect
        self.clock.now=100.04
        self.monitor.process(None,12,100.04)
        self.assertIsNotNone(self.monitor.snapshot()[0])
        link.poll(self.clock.now)
        self.assertEqual(decode(self.port.tx[0])[4],'1')
        self.assertGreaterEqual(int(decode(self.port.tx[0])[3]),260)

    def test_legacy_switch_or_stop_discards_inflight_detector_work(self):
        link=self.fixture();link.begin(1,100.)
        def detect(frame):
            link.cancel();self.monitor.activate();return [record()]
        self.monitor.detector=detect;self.clock.now=100.06
        self.monitor.process(None,12,100.05);link.poll(self.clock.now)
        self.assertIsNone(self.monitor.snapshot()[0]);self.assertFalse(self.port.tx)

    def test_uart_short_write_raises_without_marking_request_complete(self):
        link=self.fixture();link.begin(1,100.);self.feed(12,100.02)
        self.port.write=lambda data:len(data)-1
        with self.assertRaises(OSError):link.poll(self.clock.now)
        self.assertIsNotNone(link.pending)


class IntegratedLinkTests(unittest.TestCase):
    def test_camera_two_worker_runs_observer_and_bypasses_slow_ring_detector(self):
        clock=Clock();event=threading.Event();frame=np.zeros((600,800,3),np.uint8)
        center=np.array([424.,282.]);rim=center+20*DIRECTIONS
        second_center=np.array([500.,282.]);second_rim=second_center+20*DIRECTIONS
        sequence=[0]
        class Detector:
            roi_outline=np.array([[0,0],[799,0],[799,599],[0,599]])
            def __call__(self,image):
                records=[record(center=center,rim=rim)]
                if sequence[0]>=4:records.append(record('BLUE',center=second_center,rim=second_rim))
                return records
        monitor=Monitor(Detector(),(0,0),8,clock=clock);monitor.activate()
        worker=RecognitionCamera.__new__(RecognitionCamera)
        worker.index=1;worker.enable_uart=False;worker.stop_event=event;worker.lock=threading.Lock()
        worker.raw_observer=monitor;worker.processed=0;worker.error=None
        worker._vision_request=('ROQ',None);worker._vision_reply=None
        worker._vision_status='';worker._vision_detections=([],0)
        worker.ring_metric=worker.placement_metric=SimpleNamespace(zero_pixel=(424,282))
        def capture():
            sequence[0]+=1;stamp=100.+sequence[0]*.065;clock.now=stamp+.005
            if sequence[0]>=4:event.set()
            return frame,sequence[0],'fake live capture',stamp
        worker.capture=SimpleNamespace(timed_snapshot=capture,stop_event=threading.Event())
        with patch('dual_camera_recognition.time.monotonic',side_effect=clock), \
             patch('dual_camera_recognition.NumberedRingDetector') as ring:
            worker.run()
            ring.return_value.detect.assert_not_called()
        self.assertIsNone(worker.error)
        self.assertEqual(monitor.snapshot()[0].color,0)
        self.assertEqual(worker.result['sequence'],4)
        self.assertEqual(worker.result['rings'],{})
        yy,xx=np.indices(frame.shape[:2])
        green=np.all(worker.result['display']==(0,255,0),axis=2)
        for cx,cy in (center,second_center):
            rim_pixels=(np.abs(np.hypot(xx-cx,yy-cy)-20)<2)&(np.abs(xx-cx)>6)&(np.abs(yy-cy)>6)
            self.assertTrue(np.any(green&rim_pixels))

    def fixture(self):
        self.clock=Clock();self.port=Port();self.sequence=0;self.stamp=100.
        self.frame=np.zeros((3,3,3),np.uint8);self.mode=None
        capture=SimpleNamespace(snapshot=lambda:(self.frame,self.sequence,''),
                                timed_snapshot=lambda:(self.frame,self.sequence,'',self.stamp))
        monitor=Monitor(lambda frame:[record('GREEN')],(0,0),8,clock=self.clock)
        def mode(value,*args):self.mode=value
        self.camera=SimpleNamespace(capture=capture,raw_observer=monitor,set_vision_request_mode=mode,
            snapshot=lambda:({'rings':{'2':{'offset_mm':(1.,2.)}},'sequence':self.sequence,'captured_at':self.stamp},None))
        self.monitor=monitor;self.link=RingLink(self.port,self.camera)

    def poll(self,now):
        self.clock.now=now
        with patch('route2_vision.time.monotonic',return_value=now):self.link.poll(now)

    def test_fragmentation_crlf_single_uart_and_legacy_request_cancels_roq(self):
        self.fixture();self.port.rx.extend(b'ROQ,4');self.poll(100.)
        self.assertFalse(self.monitor.active)
        self.port.rx.extend(b'2\r\n');self.poll(100.01);self.assertEqual(self.mode,'ROQ')
        self.sequence=2;self.stamp=100.04;self.clock.now=100.05
        self.monitor.process(self.frame,2,self.stamp);self.poll(100.05)
        self.assertEqual(decode(self.port.tx[0])[0:2],['ROR','42'])
        self.port.rx.extend(b'ROQ,43\nVQ,44,2\n');self.poll(100.06)
        self.assertEqual(self.mode,'RING');self.assertFalse(self.monitor.active)
        for i,stamp in enumerate([100.08,100.14,100.20],4):
            self.sequence=i;self.stamp=stamp;self.poll(stamp+.01)
        self.assertEqual(decode(self.port.tx[-1])[0:3],['VR','44','2'])
        self.assertEqual(len(self.port.tx),2)

    def test_malformed_and_overlong_roq_cannot_start_or_spoof_observation(self):
        self.fixture()
        self.port.rx.extend(b'ROQ,0\nROQ,4294967296\n'+b'ROQ,'+b'1'*100+b'\n')
        for _ in range(3):self.poll(100.)
        self.assertFalse(self.monitor.active);self.assertFalse(self.port.tx)

    def test_legacy_request_shapes_and_qr_sender_unchanged(self):
        for line in [b'VQ,1,1',b'VQ,2,1,TOP,3',b'VQ,3,5,RAW',b'VQ,4,0,RAW']:
            self.assertIsNotNone(parse_vision_request(line))
        port=Port();sender=QRTransmitter(port)
        for now in [0.,.1,.2,.3]:sender.update(('156+123+516+231',),now)
        self.assertEqual(port.tx,[b'QR,156+123+516+231\n'])

    def test_old_raw0_and_requested_colour_raw_still_reply_vr(self):
        for target in (0,3):
            self.fixture()
            self.camera.set_vision_detections=lambda records,stamp:None
            raw=SimpleNamespace(static_test=True,static_manual=True,dwell=math.inf,action=0.,
                vision=SimpleNamespace(vision=SimpleNamespace(axis_records=[])),
                observe=lambda frame,stamp,wanted,tracker,moved_mm:(12.,-13.))
            self.link=RingLink(self.port,self.camera,raw=raw)
            self.port.rx.extend(f'VQ,10,{target},RAW\n'.encode());self.poll(100.)
            for seq,stamp in [(2,100.05),(3,100.12)]:
                self.sequence=seq;self.stamp=stamp;self.poll(stamp+.01)
            fields=decode(self.port.tx[0])
            self.assertEqual(fields[:3],['VR','10',str(target)])
            self.assertEqual(fields[5:],['12000','-13000','RAW'])
            self.assertFalse(self.monitor.active)

    def test_colour_top_retains_legacy_color_field_and_sampling_window(self):
        self.fixture();self.camera.set_vision_detections=lambda records,stamp:None
        calls=[]
        def detect(frame,color):calls.append(color);return 'TOP',((1,2),None,(1.,-2.),1.)
        top=SimpleNamespace(detect_color=detect,vision=SimpleNamespace(axis_records=[]))
        self.link=RingLink(self.port,self.camera,top=top)
        self.port.rx.extend(b'VQ,11,2,TOP,4\n');self.poll(100.)
        for seq,stamp in [(2,100.05),(3,100.23),(4,100.42)]:
            self.sequence=seq;self.stamp=stamp;self.poll(stamp+.01)
        fields=decode(self.port.tx[0])
        self.assertEqual(fields[:3],['VR','11','2'])
        self.assertEqual(fields[5:],['1000','-2000','TOP','4'])
        self.assertEqual(calls,['4','4','4'])


class FontTests(unittest.TestCase):
    def test_original_atlas_every_digit_and_rotation_still_matches(self):
        atlas=cv2.imdecode(np.fromfile(_TEMPLATE_FILE,np.uint8),0);detector=NumberedRingDetector()
        self.assertTrue(_EXTRA_ONE_FILE.exists())
        for number,tile in enumerate(np.hsplit(atlas,3),1):
            for angle in range(0,360,30):
                rotation=cv2.getRotationMatrix2D((23.5,23.5),angle,1)
                glyph=cv2.warpAffine(tile,rotation,(48,48))
                self.assertEqual(detector._read(glyph)[0],number,(number,angle))
        self.assertIsNone(detector._read(np.zeros((48,48),np.uint8))[0])

    def test_real_hook_one_full_image_and_rotation_with_same_thresholds(self):
        path=ROOT/'tests/data/hook_one_raw.jpg'
        frame=cv2.imdecode(np.fromfile(path,np.uint8),1);detector=NumberedRingDetector()
        self.assertIsNotNone(frame)
        for turns in range(4):
            rotated=np.ascontiguousarray(np.rot90(frame,turns))
            rings=detector.detect(rotated,target=1)
            self.assertTrue(any(r.number==1 and r.score>=.69 for r in rings),turns)
        blank=frame.copy();cv2.circle(blank,(455,285),55,(110,120,110),-1)
        self.assertFalse(any(r.number==1 and np.linalg.norm(np.asarray(r.center)-[455,285])<10 for r in detector.detect(blank,target=1)))


class CalibratedDetectorTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import json
        root=ROOT/'backups/vision_c667_raw_fast'
        cls.raw=EdgeRawTarget(RingMetric.load(root/'ring_metric_20261129_camera2.json'),
                              json.loads((root/'raw_config.json').read_text()))

    def image(self,color,offset):
        frame=np.full((600,800,3),120,np.uint8)
        reference=self.raw.vision.vision
        fwd,left=offset
        center=reference.map_center-np.array([left,fwd/RAW_FWD_SCALE])*3
        rim=reference.project(center+reference.radius*DIRECTIONS)
        cv2.fillPoly(frame,[np.rint(rim).astype(np.int32)],color)
        return frame

    def test_actual_raw_calibration_color_and_signed_coordinates(self):
        palette=[('RED',(0,0,255)),('YELLOW',(0,255,255)),('BLUE',(255,0,0)),
                 ('GREEN',(0,255,0)),('BLACK',(20,20,20)),('LIGHTBLUE',(255,200,0))]
        detector=self.raw.observation_monitor.detector
        for name,bgr in palette:
            for offset in [(6.5,0.),(-6.,3.)]:
                records=detector(self.image(bgr,offset))
                self.assertEqual(len(records),1,(name,offset))
                self.assertEqual(records[0]['color'],name)
                np.testing.assert_allclose(records[0]['offset'],offset,atol=.25)

    def test_unknown_color_is_dropped_like_original_raw_fast(self):
        records=self.raw.observation_monitor.detector(self.image((180,0,180),(0,0)))
        self.assertFalse(records)
        legacy_records=self.raw.vision.detect_records(self.image((180,0,180),(0,0)))
        self.assertFalse(legacy_records)

    def test_roi_center_and_limits_dont_change_raw_calibration(self):
        monitor=self.raw.observation_monitor
        np.testing.assert_allclose(monitor.evidence.center,[0,0],atol=1e-8)
        self.assertIsNone(monitor.evidence.radius)
        self.assertEqual(monitor.detector.vision.roi,(0,0,800,600))
        self.assertGreater(monitor.detector.vision.visible.size,self.raw.vision.vision.visible.size)
        result=monitor.detector(np.zeros((100,100,3),np.uint8))
        self.assertFalse(result)

    def test_target_above_old_crop_and_far_from_old_window_is_detected(self):
        reference=self.raw.vision.vision
        pixel=np.array([[200.,110.]])
        ray=reference.calibration._plane_points(pixel)[0]
        geometric=10*reference.calibration.camera_position[:2]+ray*reference.depth-reference.origin
        offset=(geometric[0]*RAW_FWD_SCALE,geometric[1])
        self.assertGreater(math.hypot(*offset),8.)
        records=self.raw.observation_monitor.detector(self.image((0,0,255),offset))
        self.assertEqual(len(records),1)
        self.assertLess(records[0]['center'][1],130)
        np.testing.assert_allclose(records[0]['offset'],offset,atol=.3)


if __name__=='__main__':unittest.main()
