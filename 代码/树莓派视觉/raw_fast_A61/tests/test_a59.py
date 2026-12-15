"""Exact mask/seed equivalence and request-start latency regression; no hardware."""
from pathlib import Path
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT.parent/'.cv-deps'))
sys.path.insert(0,str(ROOT/'backups/vision_c667_raw_fast'))
import cv2
import numpy as np
from raw_edge_score import lab_mask
from raw_observation import Monitor
from raw_pickup_axis_vision import material_possible_seeds
import raw_edge_score


class LabMaskTests(unittest.TestCase):
    def test_native_mask_exact_for_strides_thresholds_and_half_integer_medians(self):
        self.assertIsNotNone(raw_edge_score._native,'Build native kernel before verification')
        rng=np.random.default_rng(66759)
        full=rng.integers(0,256,(121,175,3)).astype(np.float32)
        full[0,0]=[128.,128.,128.]
        for image in [full,full[3:110,5:160],full[::2,::2],full[::-1,::-1]]:
            for median in [np.array([128,128,128],np.float32),np.array([100.5,130.5,120.5],np.float32)]:
                for l,c in [(12.,6.),(24.,12.),(255.,360.),(16.75,np.sqrt(32.))]:
                    expected=((np.abs(image[...,0]-median[0])<=l)&
                        (np.linalg.norm(image[...,1:]-median[1:],axis=2)<=c)).astype(np.uint8)
                    np.testing.assert_array_equal(lab_mask(image,median,l,c),expected)

    def test_native_mask_absent_falls_back_and_invalid_shapes_are_rejected(self):
        with patch('raw_edge_score._functions',None):
            self.assertIsNone(lab_mask(np.zeros((3,3,3),np.float32),[0,0,0],12,6))
        self.assertIsNone(lab_mask(np.zeros((3,3),np.float32),[0,0,0],12,6))

    def test_integral_colour_count_preserves_original_seed_selection(self):
        # Compare scaled 0/255 integrals with the old exact 0/1 integral path
        # through a wrapped OpenCV function, not a changed colour threshold.
        rng=np.random.default_rng(59)
        image=rng.integers([0,0,0],[180,256,256],(160,230,3),dtype=np.uint8)
        seeds=[np.array([x,y,r],np.float32) for x,y,r in zip(
            rng.uniform(0,230,200),rng.uniform(0,160,200),rng.uniform(36,59,200))]
        plane=SimpleNamespace(radius=45.,height=140)
        expected=material_possible_seeds(image,seeds,plane)
        function=cv2.integral
        def old_scale(mask,**kwargs):
            return function(mask//255,**kwargs)*255
        with patch('raw_pickup_axis_vision.cv2.integral',side_effect=old_scale):
            actual=material_possible_seeds(image,seeds,plane)
        np.testing.assert_array_equal(actual,expected)


class CaptureAdmissionTests(unittest.TestCase):
    def test_pre_activation_and_future_frames_never_run_expensive_detector(self):
        calls=[];clock=lambda:100.
        monitor=Monitor(lambda f:calls.append(f) or [],(0,0),None,clock=clock)
        monitor.activate()
        for sequence,stamp in enumerate([99.9,float('nan'),100.1],1):
            monitor.process(object(),sequence,stamp)
            self.assertIsNone(monitor.snapshot()[0])
        self.assertFalse(calls)
        monitor.process(object(),4,100.)
        self.assertEqual(len(calls),1)
        self.assertEqual(monitor.snapshot()[0].sequence,4)

    def test_cancel_during_detection_does_not_publish_or_reuse_result(self):
        monitor=Monitor(lambda f:[],(0,0),None,clock=lambda:100.)
        def detector(frame):
            monitor.cancel();monitor.activate();return []
        monitor.detector=detector;monitor.activate();monitor.process(None,1,100.)
        self.assertIsNone(monitor.snapshot()[0])


if __name__=='__main__':unittest.main()
