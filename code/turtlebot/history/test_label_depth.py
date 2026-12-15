import unittest
from types import SimpleNamespace
import numpy as np
from unittest.mock import Mock
import importlib.util
from pathlib import Path
from unittest.mock import patch
import sys


def load(name, stubs):
    source = Path(__file__).with_name(name + '.py')
    spec = importlib.util.spec_from_file_location(name, source)
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, stubs):
        spec.loader.exec_module(module)
    return module


# Run the actual depth math with synthetic arrays. No ROS or camera is required.
localize = load('upper_label_localize', {name: Mock() for name in (
    'rclpy', 'tf2_ros', 'rclpy.qos', 'rclpy.signals', 'sensor_msgs.msg',
    'std_msgs.msg', 'rgbd_check',
)})
bottle_point = localize.bottle_point
paired_label_point = localize.paired_label_point
upper_label_point = localize.upper_label_point


class LabelDepth(unittest.TestCase):
    def setUp(self):
        self.cam = SimpleNamespace(width=640, height=480, header=SimpleNamespace(frame_id='rgb'),
            distortion_model='plumb_bob', d=[0.]*5, k=[500.,0,320.,0,500.,240.,0,0,1.])
        self.depth = np.zeros((480,640),dtype=np.float32)
        self.box = [250,180,350,479]

    def measure(self,band=True):
        return bottle_point(self.box,self.cam,self.cam,self.depth,label_band=band)

    def pair(self,lower=.36,rows=6):
        self.depth[333:339,262:289]=.358
        self.depth[423:423+rows,276:308]=lower
        return paired_label_point([244,212,351,476],self.cam,self.cam,self.depth)

    def seam(self):
        return upper_label_point([242,216,347,479],self.cam,self.cam,self.depth)

    def test_seam(self):
        self.depth[325:343,258:332]=.36
        self.depth[344:400,:]=1.25
        self.assertAlmostEqual(self.seam()[0][2],.36,places=5)

    def test_one_sided(self):
        self.depth[325:343,258:294]=.36
        with self.assertRaises(ValueError): self.seam()

    def test_seam_difference(self):
        self.depth[325:343,258:295]=.36
        self.depth[325:343,295:332]=.37
        with self.assertRaises(ValueError): self.seam()

    def test_seam_mixed(self):
        self.depth[325:343,258:332:2]=.36
        self.depth[325:343,259:332:2]=.94
        with self.assertRaises(ValueError): self.seam()

    def test_pair(self):
        pt,n=self.pair()
        self.assertAlmostEqual(pt[2],.359,places=5)
        self.assertEqual(n,354)

    def test_pair_disagrees(self):
        with self.assertRaises(ValueError): self.pair(.48)

    def test_pair_missing_or_thin(self):
        for rows in (0,1,2):
            with self.assertRaises(ValueError): self.pair(rows=rows)

    def test_pair_cropped(self):
        self.pair()
        with self.assertRaises(ValueError):
            paired_label_point([244,212,351,450],self.cam,self.cam,self.depth)

    def test_transparent_shoulder(self):
        self.depth[240:305,:]=1.2
        self.depth[331:339,:]=.36
        self.assertAlmostEqual(self.measure()[0][2],.36,places=5)
        self.assertAlmostEqual(self.measure(False)[0][2],1.2,places=5)

    def test_empty_and_line(self):
        with self.assertRaises(ValueError): self.measure()
        self.depth[331:333,:]=.35
        with self.assertRaises(ValueError): self.measure()

    def test_mixed(self):
        for i in range(5): self.depth[:,i::5]=.35+.22*i
        with self.assertRaises(ValueError): self.measure()

    def test_small_unchanged(self):
        self.box=[250,180,305,330]
        self.depth[:]=.5
        self.assertEqual(self.measure()[1],self.measure(False)[1])

    def test_partly_occluded_label(self):
        self.depth[255:325,:]=1.3
        self.depth[345:358,250:320]=.32
        for bottom in (446,449,455):
            self.box=[237,221,335,bottom]
            self.assertAlmostEqual(self.measure()[0][2],.32,places=5)
            self.assertAlmostEqual(self.measure(False)[0][2],1.3,places=5)

    def test_occlusion_rejects_thin_or_missing_label(self):
        self.box=[237,221,335,449]
        with self.assertRaises(ValueError): self.measure()
        self.depth[346:348,:]=.32
        with self.assertRaises(ValueError): self.measure()

    def test_unclipped_middle_unchanged(self):
        self.box=[237,101,335,329]
        self.depth[:]=.5
        self.assertEqual(self.measure()[1],self.measure(False)[1])

    def test_wide_clipped_label(self):
        self.box=[243,224,349,450]
        self.depth[270:330,:]=1.3
        self.depth[342:355,262:327]=.32
        self.assertAlmostEqual(self.measure()[0][2],.32,places=5)
        self.depth[342:355,:]=0
        with self.assertRaises(ValueError): self.measure()

if __name__=='__main__':
    unittest.main()
