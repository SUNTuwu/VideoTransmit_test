"""Synthetic geometry fit and rejection tests; never opens a camera."""
import tempfile
import unittest
from pathlib import Path
import cv2
import numpy as np
from calibrate_fisheye import parser, object_points, calibrate, save_result, detect_board

class CalibrationTests(unittest.TestCase):
    def test_known_lens_and_rejected_write(self):
        args=parser().parse_args([])
        size=(1280,960)
        K=np.array([[530.,0,610.],[0,525.,480.],[0,0,1.]])
        D=np.array([.025,-.003,0.,0.])
        objects=object_points(args.cols,args.rows,args.square_mm)
        observations=[]
        rng=np.random.default_rng(341)
        for i in range(30):
            r=np.array([rng.uniform(-.55,.55),rng.uniform(-.65,.65),rng.uniform(-.35,.35)])
            t=np.array([rng.uniform(-330,120),rng.uniform(-250,100),rng.uniform(330,550)])
            points,_=cv2.fisheye.projectPoints(objects,r,t,K,D)
            if np.all(points>4) and np.all(points[:,:,0]<1276) and np.all(points[:,:,1]<956):
                observations.append(points.reshape(-1,1,2))
        report=calibrate(observations,[str(i) for i in range(len(observations))],size,args)
        self.assertTrue(report['accepted'], report)
        self.assertLess(report['rms_px'],1e-4)
        self.assertLess(np.max(np.abs(np.array(report['K'])-K)),.01)
        self.assertLess(np.max(np.abs(np.array(report['D'])-D)),1e-4)
        with tempfile.TemporaryDirectory() as directory:
            output=Path(directory)/'lens.cfg'; diagnostic=Path(directory)/'report.json'
            self.assertTrue(save_result(report,output,diagnostic))
            previous=output.read_bytes()
            failed=calibrate(observations[:3],['a','b','c'],size,args)
            self.assertFalse(save_result(failed,output,diagnostic))
            self.assertEqual(previous,output.read_bytes())
            self.assertIn('k4=',output.read_text())
            self.assertNotIn('camera_latency',output.read_text())

    def test_board_detection(self):
        image=np.full((560,800,3),255,np.uint8)
        for y in range(7):
            for x in range(10):
                if (x+y)%2==0:
                    image[60+y*60:60+(y+1)*60,100+x*60:100+(x+1)*60]=0
        corners,info=detect_board(image,(9,6))
        self.assertIsNotNone(corners,info)
        self.assertEqual(corners.shape,(54,1,2))
        blank,info=detect_board(np.full((480,640,3),127,np.uint8),(9,6))
        self.assertIsNone(blank)

if __name__=='__main__': unittest.main()
