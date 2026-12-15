"""Original six-colour admission, full-view noise rejection and native equivalence."""
from pathlib import Path
import json
import sys
import unittest
from unittest.mock import patch

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT.parent/'.cv-deps'))
sys.path.insert(0,str(ROOT/'backups/vision_c667_raw_fast'))
import cv2
import numpy as np
import raw_edge_score
from raw_edge_score import color_stats,score_rims
from raw_pickup_axis_vision import FixedSurfaceTopVision,material_possible_seeds,RAW_FWD_SCALE
from raw_observation import Evidence
from ring_metric import RingMetric
from route2_top_center import EdgeRawTarget
from stacking_vision import DIRECTIONS


class NativeTests(unittest.TestCase):
    def test_native_is_loaded_and_matches_rim_statistics(self):
        self.assertIsNotNone(raw_edge_score._native,'Compile native kernel before candidate verification')
        rng=np.random.default_rng(66757)
        contrast=rng.integers(-255,256,(5000,72,3)).astype(np.float32)
        contrast[:3]=0;contrast[3:6]=4;contrast[6:9]=-4
        for base in (False,True):
            signed=contrast*np.sign(np.median(contrast,axis=1))[:,None,:]
            support=signed>=4;coverage=support.mean(axis=1)
            broad=(support.reshape(-1,8,9,3).sum(axis=2)>=3).sum(axis=1)>=(7 if base else 5)
            strength=np.sqrt(np.clip(signed,0,90)).mean(axis=1)*np.sqrt(18)
            expected=np.where((coverage>=(.65 if base else .48))&broad,strength*coverage,0).max(axis=1)
            np.testing.assert_allclose(score_rims(contrast,base),expected,rtol=1e-12,atol=1e-12)

    def test_histogram_stats_match_numpy_for_odd_even_and_threshold_values(self):
        rng=np.random.default_rng(57)
        for n in (1,2,5,6,10,100,3000,5000,7000,20000):
            values=rng.integers(0,256,(n,3)).astype(np.float32)
            median,spread=color_stats(values)
            np.testing.assert_array_equal(median,np.median(values,axis=0))
            np.testing.assert_array_equal(spread,np.quantile(np.abs(values-median),.9,axis=0))
        self.assertIsNone(color_stats(np.array([[np.nan,1,2]],np.float32)))
        self.assertIsNone(color_stats(np.array([[1.25,1,2]],np.float32)))


class FullViewTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        p=ROOT/'backups/vision_c667_raw_fast'
        cls.raw=EdgeRawTarget(RingMetric.load(p/'ring_metric_20261129_camera2.json'),
                             json.loads((p/'raw_config.json').read_text()))
        cls.detector=cls.raw.observation_monitor.detector

    def frame(self,disks):
        frame=np.full((600,800,3),120,np.uint8);reference=self.raw.vision.vision
        for color,offset in disks:
            forward,left=offset
            center=reference.map_center-np.array([left,forward/RAW_FWD_SCALE])*3
            rim=reference.project(center+reference.radius*DIRECTIONS)
            cv2.fillPoly(frame,[np.rint(rim).astype(np.int32)],color)
        return frame

    def test_white_gripper_like_disk_does_not_block_yellow_material(self):
        frame=self.frame([((0,255,255),(0,0)),((190,190,190),(30,-35))])
        records=self.detector(frame)
        self.assertEqual([r['color'] for r in records],['YELLOW'])
        evidence=Evidence();evidence.update(records,1,0.)
        self.assertTrue(evidence.update(records,2,.13).stable)
        self.assertFalse(self.detector(self.frame([((190,190,190),(0,0))])))
        self.assertFalse(self.detector(self.frame([((180,0,180),(0,0))])))

    def test_two_valid_colours_still_block_uniqueness(self):
        records=self.detector(self.frame([((0,255,255),(0,25)),((255,0,0),(0,-25))]))
        self.assertEqual({r['color'] for r in records},{'YELLOW','BLUE'})
        self.assertEqual(Evidence().update(records,1,0.).color,0)

    def test_six_colours_above_old_crop_and_around_full_view(self):
        reference=self.raw.vision.vision
        palette=[('RED',(0,0,255)),('YELLOW',(0,255,255)),('GREEN',(0,255,0)),
                 ('BLUE',(255,0,0)),('BLACK',(20,20,20)),('LIGHTBLUE',(255,200,0))]
        for pixel in [(200.,110.),(610.,110.),(190.,450.),(610.,450.)]:
            ray=reference.calibration._plane_points(np.array([pixel]))[0]
            geometric=10*reference.calibration.camera_position[:2]+ray*reference.depth-reference.origin
            offset=(geometric[0]*RAW_FWD_SCALE,geometric[1])
            for name,bgr in palette:
                records=self.detector(self.frame([(bgr,offset)]))
                self.assertEqual([r['color'] for r in records],[name],(pixel,name))
                np.testing.assert_allclose(records[0]['offset'],offset,atol=.4)

    def test_native_full_scores_match_python_for_10000_candidates(self):
        vision=self.detector.vision
        frame=self.frame([((0,0,255),(5,10)),((255,0,0),(-5,-30))])
        rectified=cv2.remap(frame,*vision.rectification_maps,cv2.INTER_LINEAR)
        lab=cv2.GaussianBlur(cv2.cvtColor(rectified,cv2.COLOR_BGR2LAB),(5,5),1.).astype(np.float32)
        rng=np.random.default_rng(66757)
        candidates=np.column_stack((rng.uniform(-10,lab.shape[1]+10,5000),
            rng.uniform(-10,lab.shape[0]+10,5000),rng.uniform(30,65,5000))).astype(np.float32)
        try:
            for base in (False,True):
                vision.native_edge_score=False;expected=vision.score(lab,candidates,base)
                vision.native_edge_score=True;actual=vision.score(lab,candidates,base)
                np.testing.assert_allclose(actual,expected,rtol=1e-12,atol=1e-12)
        finally:vision.native_edge_score=True

    def test_missing_native_library_falls_back_with_same_detection(self):
        frame=self.frame([((0,255,255),(0,0))])
        expected=self.detector(frame)
        with patch('raw_edge_score._functions',None):
            actual=self.detector(frame)
        self.assertEqual([r['color'] for r in actual],[r['color'] for r in expected])
        np.testing.assert_array_equal(actual[0]['offset'],expected[0]['offset'])

    def test_early_colour_bound_keeps_black_lightblue_and_map_edge_proposals(self):
        vision=self.detector.vision
        for bgr in [(20,20,20),(255,200,0),(0,255,255)]:
            frame=self.frame([(bgr,(0,0))])
            hsv=cv2.cvtColor(cv2.remap(frame,*vision.rectification_maps,cv2.INTER_LINEAR),cv2.COLOR_BGR2HSV)
            seed=np.array([*vision.map_center,vision.radius],np.float32)
            self.assertEqual(len(material_possible_seeds(hsv,[seed],vision)),1)
        hsv=np.full((*vision.visible.shape,3),(0,0,180),np.uint8)
        self.assertEqual(len(material_possible_seeds(hsv,[seed],vision)),0)
        self.assertEqual(len(material_possible_seeds(hsv,[np.array([1,1,45],np.float32)],vision)),1)


if __name__=='__main__':unittest.main()
