"""QR camera lifecycle with fake capture and UART; opens no physical devices."""
from pathlib import Path
import sys
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT.parent/'.cv-deps'))
sys.path.insert(0,str(ROOT/'backups/vision_c667_raw_fast'))
import numpy as np
from dual_camera_preview import Camera
from dual_camera_recognition import RecognitionCamera,VisionSerialService
from raw_observation import Monitor,crc8
from route2_vision import parse_qr_control
from test_a56 import FakePort


def control(enabled):
    body=b'QRC,'+(b'1' if enabled else b'0')
    return body+f',{crc8(body):02X}\n'.encode()


def wait_until(predicate,timeout=1.):
    deadline=time.monotonic()+timeout
    while time.monotonic()<deadline:
        if predicate():return True
        time.sleep(.005)
    return False


def camera_two():
    monitor=Monitor(lambda frame:[],(0,0),None)
    camera=SimpleNamespace(raw_observer=monitor,capture=SimpleNamespace(snapshot=lambda:(None,10,'')),
                           set_vision_request_mode=lambda *args:None)
    return camera,monitor


class QRControlTests(unittest.TestCase):
    def test_crc_crlf_and_invalid_commands(self):
        for enabled in (False,True):
            self.assertIs(parse_qr_control(control(enabled).strip()),enabled)
            self.assertIs(parse_qr_control(control(enabled).strip()+b'\r'),enabled)
        for line in [b'QRC,2,00',b'QRC,1,00',b'QRC,0,FF',b'QRC,01,12',b'QRC,1',b'QRC,1,11,2']:
            self.assertIsNone(parse_qr_control(line))

    def test_qr_paused_but_roq_uart_and_camera_two_keep_working(self):
        port=FakePort();camera,monitor=camera_two();errors=[];switches=[]
        service=VisionSerialService(port,camera,None,None,False,errors.append,qr_switch=switches.append)
        try:
            port.inject(control(False)+b'ROQ,42\n')
            self.assertTrue(wait_until(lambda:not service.qr_state()[0] and monitor.active))
            for i in range(3):service.publish_qr(('156+123+516+231',),time.monotonic())
            monitor.process(None,12,time.monotonic());self.assertTrue(port.sent.wait(.5))
            self.assertTrue(port.tx[0].startswith(b'ROR,42,12,'));self.assertEqual(len(port.tx),1)
            port.inject(b'QRC,1,00\n');time.sleep(.03);self.assertFalse(service.qr_state()[0])
            port.inject(control(True));self.assertTrue(wait_until(lambda:service.qr_state()[0]))
            self.assertEqual(switches,[False,True]);self.assertEqual(port.owners,{'vision-uart'})
        finally:service.close()
        self.assertFalse(errors)

    def test_same_qr_rescans_after_resume_and_mcu_restart_without_old_decode(self):
        port=FakePort();camera,_=camera_two();errors=[]
        service=VisionSerialService(port,camera,None,None,False,errors.append)
        value=('156+123+516+231',)
        try:
            original_generation=service.qr_state()[1]
            port.inject(control(False));self.assertTrue(wait_until(lambda:not service.qr_state()[0]))
            port.inject(control(True));self.assertTrue(wait_until(lambda:service.qr_state()[0]))
            for i in range(3):service.publish_qr(value,time.monotonic(),original_generation)
            time.sleep(.03);self.assertFalse(port.tx)
            generation=service.qr_state()[1]
            service.publish_qr(value,time.monotonic(),generation)
            port.inject(control(True));time.sleep(.03)
            self.assertEqual(service.qr_state()[1],generation) # heartbeat must not reset incomplete acquisition.
            for i in range(2):service.publish_qr(value,time.monotonic(),generation)
            self.assertTrue(wait_until(lambda:len(port.tx)==1))
            port.inject(control(True)) # MCU restart: ENABLE rearms the already transmitted same code.
            self.assertTrue(wait_until(lambda:service.qr_state()[1]>generation))
            for i in range(3):service.publish_qr(value,time.monotonic(),service.qr_state()[1])
            self.assertTrue(wait_until(lambda:len(port.tx)==2))
            self.assertEqual(port.tx[0],port.tx[1])
        finally:service.close()
        self.assertFalse(errors)

    def test_capture_releases_device_and_reopens_without_cached_frame(self):
        captures=[]
        class Capture:
            def __init__(self,*unused):
                self.released=threading.Event();self.reads=0;captures.append(self)
            def isOpened(self):return True
            def set(self,*unused):pass
            def read(self):
                time.sleep(.002);self.reads+=1
                return True,np.full((4,4,3),len(captures),np.uint8)
            def release(self):self.released.set()
        with patch('dual_camera_preview.cv2.VideoCapture',side_effect=Capture):
            camera=Camera('/fake-camera',('MJPG',4,4,30))
            try:
                self.assertTrue(wait_until(lambda:camera.sequence>=2));before=camera.sequence
                camera.set_paused(True);self.assertTrue(captures[0].released.wait(.5))
                reads=captures[0].reads;time.sleep(.03);self.assertEqual(captures[0].reads,reads)
                self.assertIsNone(camera.snapshot()[0]);resumed=time.monotonic();camera.set_paused(False)
                self.assertTrue(wait_until(lambda:camera.sequence>before))
                self.assertEqual(len(captures),2);self.assertGreaterEqual(camera.captured_at,resumed)
                self.assertTrue(np.all(camera.snapshot()[0]==2))
            finally:camera.stop_event.set();camera.thread.join(1.)
        self.assertFalse(camera.thread.is_alive());self.assertTrue(captures[1].released.is_set())

    def test_recognition_worker_stops_qr_decode_and_recovers_automatically(self):
        port=FakePort();camera,monitor=camera_two();paused=threading.Event();decodes=[];sequence=[0]
        worker=RecognitionCamera.__new__(RecognitionCamera)
        worker.index=0;worker.enable_uart=True;worker.stop_event=threading.Event();worker.lock=threading.Lock()
        worker.vision_camera=camera;worker.top_detector=worker.raw_detector=None;worker.vision_debug=False
        worker.processed=0;worker.error=None;worker.result=None
        def capture():
            sequence[0]+=1
            return np.zeros((4,4,3),np.uint8),sequence[0],'fake',time.monotonic()
        def pause(value):
            if value:paused.set()
            else:paused.clear()
        worker.capture=SimpleNamespace(stop_event=threading.Event(),timed_snapshot=capture,set_paused=pause)
        def qr(frame,detector):decodes.append(time.monotonic());return frame,[]
        thread=threading.Thread(target=worker.run)
        with patch('dual_camera_recognition.serial.Serial',return_value=port), \
             patch('dual_camera_recognition.cv2.QRCodeDetector'), \
             patch('dual_camera_recognition.qr_result',side_effect=qr):
            thread.start()
            try:
                self.assertTrue(wait_until(lambda:len(decodes)>=1))
                port.inject(control(False));self.assertTrue(paused.wait(.5))
                self.assertTrue(wait_until(lambda:worker.result and worker.result.get('paused')))
                count=len(decodes);time.sleep(.15);self.assertEqual(len(decodes),count)
                port.inject(b'ROQ,44\n');self.assertTrue(wait_until(lambda:monitor.active))
                monitor.process(None,12,time.monotonic());self.assertTrue(port.sent.wait(.5))
                self.assertTrue(port.tx[0].startswith(b'ROR,44,'))
                port.inject(control(True));self.assertTrue(wait_until(lambda:len(decodes)>count))
            finally:worker.stop_event.set();thread.join(2.)
        self.assertIsNone(worker.error);self.assertTrue(port.closed.is_set())


if __name__=='__main__':unittest.main()
