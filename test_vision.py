import unittest
from pathlib import Path
import numpy as np
import cv2 as cv
from vision import detect, Target, solve, turns


class VisionTests(unittest.TestCase):
    def setUp(self):
        self.image = cv.imread(str(Path(__file__).parent/'sample/blue.png'))
        self.K = np.array([[1108.512,0,640],[0,1108.512,360],[0,0,1.]])

    def test_camera_frame(self):
        t, = detect(self.image)
        self.assertEqual(t.state,'PENDING')
        np.testing.assert_allclose(t.center,[442,104],atol=1)
        self.assertAlmostEqual(solve(t,self.K)[0][2],1.90,delta=.03)

    def test_red(self):
        self.assertEqual(detect(self.image[:,:,::-1],'red')[0].state,'PENDING')

    def test_active(self):
        self.image[45:90,390:490] = 0
        self.image[117:160,390:490] = 0
        t, = detect(self.image)
        self.assertEqual(t.state,'ACTIVE')
        self.assertIsNone(solve(t,self.K))

    def test_black(self):
        self.assertFalse(detect(np.zeros_like(self.image)))

    def test_tilted_pose(self):
        obj = .0475*np.array([[1.,0,0],[0,1,0],[-1,0,0],[0,-1,0]])
        t = np.array([.13,.21,2.12])
        pts = cv.projectPoints(obj,np.array([.15,.2,.37]),t,self.K,None)[0]
        xyz,rotation,err = solve(Target('PENDING',pts.reshape(4,2)),self.K)
        np.testing.assert_allclose(xyz,t,atol=1e-5)
        self.assertLess(err,.01)

    def test_sign(self):
        self.assertEqual(turns([0,.075,2]),(0,0))
        y,p = turns([.1,-.1,2])
        self.assertLess(y,0)
        self.assertGreater(p,0)


if __name__=='__main__':
    unittest.main()
