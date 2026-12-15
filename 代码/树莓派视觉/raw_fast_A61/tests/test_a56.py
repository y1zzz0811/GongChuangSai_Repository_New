"""UART scheduling regression; uses fake capture/serial and opens no hardware."""
from pathlib import Path
import sys
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT.parent/'.cv-deps'))
sys.path.insert(0, str(ROOT/'backups/vision_c667_raw_fast'))
import numpy as np
from raw_observation import Monitor, crc8
from dual_camera_recognition import RecognitionCamera, VisionSerialService


class FakePort:
    def __init__(self):
        self.lock=threading.Lock();self.rx=bytearray();self.tx=[];self.owners=set()
        self.sent=threading.Event();self.closed=threading.Event();self.fail=False
    @property
    def in_waiting(self):
        with self.lock:return len(self.rx)
    def inject(self,data):
        with self.lock:self.rx.extend(data)
    def read(self,count):
        with self.lock:
            data=bytes(self.rx[:count]);del self.rx[:count];return data
    def write(self,data):
        if self.fail:raise OSError('injected UART failure')
        with self.lock:
            self.owners.add(threading.current_thread().name);self.tx.append(data)
        self.sent.set();return len(data)
    def flush(self):pass
    def close(self):self.closed.set()


class SerialSchedulingTests(unittest.TestCase):
    def camera_two(self):
        self.monitor=Monitor(lambda frame:[],(0.,0.),None)
        self.active=threading.Event();self.mode=None
        def mode(value,*unused):
            self.mode=value
            if value=='ROQ':self.active.set()
        return SimpleNamespace(raw_observer=self.monitor,
            capture=SimpleNamespace(snapshot=lambda:(None,10,'')),set_vision_request_mode=mode)

    def test_roq_reply_is_not_blocked_by_camera_one_qr_decode(self):
        port=FakePort();camera=self.camera_two();entered=threading.Event();release=threading.Event()
        worker=RecognitionCamera.__new__(RecognitionCamera)
        worker.index=0;worker.enable_uart=True;worker.stop_event=threading.Event()
        worker.lock=threading.Lock();worker.vision_camera=camera
        worker.top_detector=worker.raw_detector=None;worker.vision_debug=False
        worker.processed=0;worker.error=None;worker.result=None
        worker.capture=SimpleNamespace(stop_event=threading.Event(),
            timed_snapshot=lambda:(np.zeros((3,3,3),np.uint8),1,'fake',time.monotonic()))
        def slow_qr(frame,detector):
            entered.set();release.wait(2.);return frame,[]
        thread=threading.Thread(target=worker.run,name='fake-qr-worker')
        with patch('dual_camera_recognition.serial.Serial',return_value=port), \
             patch('dual_camera_recognition.cv2.QRCodeDetector'), \
             patch('dual_camera_recognition.qr_result',side_effect=slow_qr):
            thread.start()
            try:
                self.assertTrue(entered.wait(1.))
                port.inject(b'ROQ,42\n');self.assertTrue(self.active.wait(.5))
                self.monitor.process(None,12,time.monotonic())
                self.assertTrue(port.sent.wait(.5),'ROR waited for QR decode')
                self.assertFalse(release.is_set())
                body,check=port.tx[0].strip().rsplit(b',',1)
                self.assertEqual(crc8(body),int(check,16))
                self.assertEqual(body.split(b',')[1:3],[b'42',b'12'])
                self.assertEqual(port.owners,{'vision-uart'})
            finally:
                worker.stop_event.set();release.set();thread.join(2.)
        self.assertFalse(thread.is_alive());self.assertIsNone(worker.error)
        self.assertTrue(port.closed.is_set());self.assertFalse(self.monitor.active)

    def test_qr_frames_still_require_three_real_observations_and_single_uart_owner(self):
        port=FakePort();errors=[]
        service=VisionSerialService(port,None,None,None,False,errors.append)
        try:
            for i in range(2):service.publish_qr(('156+123+516+231',),time.monotonic())
            time.sleep(.04);self.assertFalse(port.tx)
            service.publish_qr(('156+123+516+231',),time.monotonic())
            self.assertTrue(port.sent.wait(.5))
            self.assertEqual(port.tx,[b'QR,156+123+516+231\n'])
            self.assertEqual(port.owners,{'vision-uart'})
        finally:service.close()
        self.assertFalse(errors);self.assertTrue(port.closed.is_set())

    def test_uart_error_clears_observation_and_closes_without_retrying_motion(self):
        port=FakePort();camera=self.camera_two();errors=[]
        service=VisionSerialService(port,camera,None,None,False,errors.append)
        try:
            port.inject(b'ROQ,43\n');self.assertTrue(self.active.wait(.5))
            port.fail=True;self.monitor.process(None,12,time.monotonic())
            self.assertTrue(port.closed.wait(.5))
            self.assertEqual(len(errors),1);self.assertFalse(self.monitor.active)
            self.assertIsNone(self.mode);self.assertFalse(port.tx)
        finally:service.close()


if __name__=='__main__':unittest.main()
