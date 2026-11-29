import unittest
import cv2
import numpy as np
from chess_robot.camera_vision import analyze
class CameraTests(unittest.TestCase):
    def frame(self):
        image=np.zeros((640,640,3),np.uint8)
        for r in range(8):
            for c in range(8):
                image[r*80:(r+1)*80,c*80:(c+1)*80]=(180,195,205) if (r+c)%2 else (110,140,165)
                if r in [0,1,6,7]:
                    cv2.circle(image,(c*80+40,r*80+40),25,(80,80,80) if r<2 else (220,220,220),-1)
        return image
    def test_initial_occupancy(self):
        states,_,_=analyze(self.frame(),[[0,0],[639,0],[639,639],[0,639]])
        for name,count in [('white',16),('black',16),('empty',32)]:
            self.assertEqual(list(states.values()).count(name),count)
    def test_move_changes_source_and_destination(self):
        image=self.frame();image[480:560,320:400]=(110,140,165)
        cv2.circle(image,(360,360),25,(220,220,220),-1)
        states,_,_=analyze(image,[[0,0],[639,0],[639,639],[0,639]])
        self.assertEqual(states['e2'],'empty');self.assertEqual(states['e4'],'white')
    def test_bad_calibration(self):
        with self.assertRaises(ValueError): analyze(self.frame(),[[0,0],[1000,0],[639,639],[0,639]])
if __name__=='__main__': unittest.main()
