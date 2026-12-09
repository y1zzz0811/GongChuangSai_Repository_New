"""Exercise the Pi VQ/VR handlers with simulated images and UART.
No camera, serial device, motor or network connection is opened.
"""
import argparse
import ast
from contextlib import redirect_stdout
import io
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--pi-root',type=Path,default=Path.home()/'Documents/ChatGPT/树莓派/raspberrypi_code')
args=parser.parse_args()
sys.path.insert(0,str(args.pi_root))
import numpy as np
from route2_vision import RingLink,crc8,parse_vision_request,TOP_COLOR_IDS
from top_center_uart import TopCenterLink,StaticRawGate


class Port:
    def __init__(self): self.rx=bytearray(); self.tx=[]
    @property
    def in_waiting(self): return len(self.rx)
    def read(self,size):
        value=bytes(self.rx[:size]); del self.rx[:size]; return value
    def write(self,value): self.tx.append(value); return len(value)


class Capture:
    def __init__(self): self.sequence=0; self.stamp=100.; self.frame=np.zeros((4,4,3),dtype=np.uint8)
    def snapshot(self): return self.frame,self.sequence,None
    def timed_snapshot(self): return self.frame,self.sequence,None,self.stamp


class Camera:
    def __init__(self): self.capture=Capture(); self.offset=(10.,12.)
    def set_vision_request_mode(self,*unused): pass
    def set_vision_status(self,*unused): pass
    def snapshot(self):
        return dict(sequence=self.capture.sequence,captured_at=self.capture.stamp,
                    rings={'3':dict(offset_mm=self.offset)}),None


class Detector:
    static_test=static_manual=unlimited_stop=True
    dwell=float('inf'); action=0
    def __init__(self,camera): self.camera=camera; self.displacements=[]
    def detect(self,frame): return 'TOP',(None,None,self.camera.offset,1)
    def observe(self,frame,stamp,target,tracker,moved_mm):
        self.displacements.append(moved_mm); return self.camera.offset


class Compatibility(unittest.TestCase):
    def adapter(self, records):
        # Execute the production adapter class without importing the UI launcher
        # (which imports serial/tk). No camera or detector model is opened.
        source=args.pi_root/'route2_top_center.py'
        tree=ast.parse(source.read_text(encoding='utf-8'))
        node=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='TopAdapter')
        namespace={'np':np,'TOP_COLOR_IDS':TOP_COLOR_IDS}
        exec(compile(ast.Module(body=[node],type_ignores=[]),str(source),'exec'),namespace)
        adapter=namespace['TopAdapter'].__new__(namespace['TopAdapter'])
        adapter.vision=SimpleNamespace(axis_records=records,detect=lambda frame:('OK',None))
        return adapter

    def records(self):
        return [dict(source='TOP',height_uncertain=False,color=name,offset=np.array((int(number)*2.,-int(number)*3.)),
                     center=np.array((2.,2.)),rim=np.array(((1.,1.),(3.,3.))),score=10)
                for name,number in TOP_COLOR_IDS.items()]

    def test_color_parser_rejects_invalid_extensions(self):
        for line in (b'VQ,1,1,TOP,0',b'VQ,1,1,TOP,7',b'VQ,1,4,TOP,2',
                     b'VQ,4294967296,1,TOP,3',b'VQ,1,1,TOP,2,3',b'VQ,1,1,RAW,3'):
            self.assertIsNone(parse_vision_request(line),line)
        self.assertEqual(parse_vision_request(b'VQ,4294967295,3,TOP,6\r'),
                         (4294967295,'3',b'TOP',(0.,0.),'6'))

    def test_adapter_selects_only_requested_color_and_rejects_ambiguity(self):
        records=self.records(); adapter=self.adapter(records)
        self.assertIsNone(adapter.detect(None)[1])
        for number in range(1,7):
            self.assertEqual(tuple(adapter.detect_color(None,str(number))[1][2]),(number*2.,-number*3.))
        adapter.vision.axis_records=[records[0],dict(records[0])]
        self.assertIsNone(adapter.detect_color(None,'1')[1])
        adapter.vision.axis_records=[dict(records[0],height_uncertain=True)]
        self.assertIsNone(adapter.detect_color(None,'1')[1])
        self.assertIsNone(adapter.detect_color(None,'6')[1])

    def test_color_top_both_handlers_six_colors_with_multiple_objects(self):
        for independent in (False,True):
            for color in range(1,7):
                with self.subTest(independent=independent,color=color):
                    clock=[100.]; port=Port(); records=self.records()
                    camera=Camera(); adapter=self.adapter(records)
                    link=(TopCenterLink(port,clock=lambda:clock[0],log_path=None) if independent else
                          RingLink(port,camera,top=adapter))
                    def observe():
                        if independent: link.observe(records,clock[0])
                        else:
                            camera.capture.sequence+=2; camera.capture.stamp=clock[0]; link.poll(clock[0])
                    with patch('route2_vision.time.monotonic',lambda:clock[0]),redirect_stdout(io.StringIO()):
                        port.rx.extend(f'VQ,1,3,TOP,{color}\n'.encode()); observe()
                        for elapsed in (.2,.4,.6,.8): clock[0]=100.+elapsed; observe()
                    self.assertEqual(len(port.tx),1)
                    body,checksum=port.tx[0].strip().rsplit(b',',1)
                    self.assertEqual(crc8(body),int(checksum,16))
                    fields=body.decode().split(',')
                    self.assertEqual(fields[:3],['VR','1','3'])
                    self.assertEqual(fields[5:],[str(color*2000),str(-color*3000),'TOP',str(color)])

    def test_color_absent_duplicate_and_new_request_clear_samples(self):
        for independent in (False,True):
            clock=[100.]; port=Port(); camera=Camera(); records=self.records()[:1]
            adapter=self.adapter(records)
            link=(TopCenterLink(port,clock=lambda:clock[0],log_path=None) if independent else
                  RingLink(port,camera,top=adapter))
            def observe():
                if independent: link.observe(records,clock[0])
                else:
                    camera.capture.sequence+=2; camera.capture.stamp=clock[0]; link.poll(clock[0])
            with patch('route2_vision.time.monotonic',lambda:clock[0]),redirect_stdout(io.StringIO()):
                port.rx.extend(b'VQ,1,3,TOP,3\n'); observe()
                for elapsed in (.2,.4,.6,.8): clock[0]=100.+elapsed; observe()
                self.assertFalse(port.tx)  # only red is visible, blue was requested
                records[:]=self.records()[2:3]*2
                for elapsed in (1.,1.2,1.4): clock[0]=100.+elapsed; observe()
                self.assertFalse(port.tx)  # two blue candidates cannot choose one
                records[:]=self.records()[2:3]
                clock[0]=101.6; observe(); clock[0]=101.8; observe()
                port.rx.extend(b'VQ,2,3,TOP,1\n'); observe()
                for elapsed in (2.,2.2,2.4): clock[0]=100.+elapsed; observe()
                self.assertFalse(port.tx)  # buffered blue samples cannot satisfy new red request
                records[:]=self.records()[:1]
                for elapsed in (2.6,2.8,3.,3.2): clock[0]=100.+elapsed; observe()
            self.assertEqual(len(port.tx),1)
            self.assertTrue(port.tx[0].startswith(b'VR,2,3,'))
            self.assertIn(b',TOP,1,',port.tx[0])

    def test_old_unified_detector_never_falls_back_for_color_request(self):
        clock=[100.]; camera=Camera(); port=Port(); detector=Detector(camera)
        link=RingLink(port,camera,top=detector)
        with patch('route2_vision.time.monotonic',lambda:clock[0]):
            port.rx.extend(b'VQ,1,3,TOP,3\n'); link.poll(clock[0])
            for tick in range(1,5):
                clock[0]=100.+tick*.4; camera.capture.sequence+=2; camera.capture.stamp=clock[0]; link.poll(clock[0])
        self.assertFalse(port.tx)

    def test_unified_350ms_boundary(self):
        clock=[100.]; camera=Camera(); port=Port(); detector=Detector(camera)
        link=RingLink(port,camera,top=detector)
        with patch('route2_vision.time.monotonic',lambda:clock[0]):
            port.rx.extend(b'VQ,1,3,TOP\n'); link.poll(clock[0])
            for elapsed in (.1,.2,.44):
                clock[0]=100.+elapsed; camera.capture.sequence+=2
                camera.capture.stamp=clock[0]; link.poll(clock[0])
                self.assertFalse(port.tx)
            clock[0]=100.45; camera.capture.sequence+=2
            camera.capture.stamp=clock[0]; link.poll(clock[0])
            self.assertEqual(len(port.tx),1)

    def test_unified_static_window_rejects_short_plateau_and_residual_sway(self):
        clock=[100.]; camera=Camera(); port=Port(); detector=Detector(camera)
        link=RingLink(port,camera,top=detector,raw=detector)
        with patch('route2_vision.time.monotonic',lambda:clock[0]):
            port.rx.extend(b'VQ,1,3,TOP\n'); link.poll(clock[0])
            for elapsed,offset in [(0.1,0),(0.2,0),(0.3,0),(0.5,5),(0.9,0)]:
                clock[0]=100.+elapsed; camera.offset=(offset,0.)
                camera.capture.sequence+=2; camera.capture.stamp=clock[0]
                link.poll(clock[0]); self.assertFalse(port.tx)
            for elapsed in (1.3,1.7,2.1):
                clock[0]=100.+elapsed; camera.offset=(0.,0.)
                camera.capture.sequence+=2; camera.capture.stamp=clock[0]
                link.poll(clock[0])
            self.assertEqual(len(port.tx),1)
            self.assertEqual(self.packet(port.tx[0],1,'TOP'),(0,0))

    def test_independent_requires_stable_elapsed_time(self):
        clock=[100.]; port=Port()
        link=TopCenterLink(port,clock=lambda:clock[0],log_path=None)
        record=dict(source='TOP',height_uncertain=False,color='BLUE',offset=np.array((0.,0.)),center=np.array((2.,2.)))
        with redirect_stdout(io.StringIO()):
            port.rx.extend(b'VQ,1,3,TOP\n'); link.observe([record],clock[0])
            for elapsed in (.1,.2,.3,.4):
                clock[0]=100.+elapsed; link.observe([record],clock[0])
                self.assertFalse(port.tx)
            clock[0]=101.; link.observe([record],clock[0])
        self.assertEqual(len(port.tx),1)

    def packet(self,value,request,kind):
        body,checksum=value.strip().rsplit(b',',1)
        self.assertEqual(int(checksum,16),crc8(body))
        fields=body.decode().split(',')
        self.assertEqual(fields[0:3],['VR',str(request),'3'])
        self.assertEqual(len(fields),8 if kind else 7)
        if kind: self.assertEqual(fields[-1],kind)
        return tuple(map(int,fields[5:7]))

    def test_unified_ring_top_raw_and_combined_raw_displacement(self):
        for kind in ('','TOP','RAW'):
            with self.subTest(kind=kind):
                clock=[100.]; camera=Camera(); port=Port(); detector=Detector(camera)
                link=RingLink(port,camera,top=detector,raw=detector)
                with patch('route2_vision.time.monotonic',lambda:clock[0]):
                    for request in (1,2):
                        suffix=','+kind if kind else ''
                        if kind=='RAW' and request==2: suffix+=',27,12'
                        port.rx.extend(f'VQ,{request},3{suffix}\n'.encode())
                        requested=clock[0]; link.poll(clock[0])
                        camera.offset=(10.,12.) if request==1 else (0.,0.)
                        # A high sequence with a pre-request timestamp cannot reply.
                        camera.capture.sequence+=2; camera.capture.stamp=requested-.01
                        link.poll(clock[0]); self.assertEqual(len(port.tx),request-1)
                        for index in range(3):
                            clock[0]=requested+.4*(index+1)
                            camera.capture.sequence+=1; camera.capture.stamp=clock[0]
                            link.poll(clock[0])
                        self.assertEqual(len(port.tx),request)
                        self.assertEqual(self.packet(port.tx[-1],request,kind),(10000,12000) if request==1 else (0,0))
                        # Movement without a new VQ causes no unsolicited coordinate reply.
                        clock[0]+=1.; camera.capture.sequence+=10
                        link.poll(clock[0]); self.assertEqual(len(port.tx),request)
                if kind=='RAW': self.assertIn((27.,12.),detector.displacements)

    def test_independent_top_raw_keeps_extended_request_and_crc(self):
        for kind in ('TOP','RAW'):
            clock=[100.]; port=Port()
            link=TopCenterLink(port,clock=lambda:clock[0],raw=StaticRawGate(),log_path=None)
            record=dict(source='TOP',height_uncertain=False,color='BLUE',offset=np.array((0.,0.)),center=np.array((2.,2.)))
            request=f'VQ,2,3,{kind}'+(',27,12' if kind=='RAW' else '')+'\n'
            port.rx.extend(request.encode())
            with redirect_stdout(io.StringIO()):
                link.observe([record],clock[0],frame=np.zeros((4,4,3),dtype=np.uint8))
                for tick in range(1,5):
                    clock[0]=100.+tick*.4
                    link.observe([record],clock[0],frame=np.zeros((4,4,3),dtype=np.uint8))
            self.assertEqual(len(port.tx),1)
            self.assertEqual(self.packet(port.tx[0],2,kind),(0,0))
            if kind=='RAW': np.testing.assert_equal(link.displacement_mm,(27.,12.))


if __name__=='__main__': unittest.main(argv=[sys.argv[0]],verbosity=2)
