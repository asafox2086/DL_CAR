"""Offline regression and malformed-URDF checks. No files are written."""
import copy
from unittest import TestCase, main
import sys
sys.dont_write_bytecode = True
import geometry_audit as audit


class GeometryTests(TestCase):
    @classmethod
    def setUpClass(cls):
        cls.result = audit.review()

    def test_topology_and_counts(self):
        model = self.result["offline_model"]
        self.assertEqual((model["links"], model["joints"]), (48, 47))
        self.assertEqual(model["collisions"]["shape_counts"],
                         {"cylinder": 3, "mesh": 8, "sphere": 1, "box": 2})
        self.assertEqual(model["collisions"]["mesh_triangles"], 82410)

    def test_finger_kinematics(self):
        model = self.result["offline_model"]
        self.assertEqual([x["origin_spacing_mm"] for x in model["jaw_model_samples"]], [22, 42, 80])

    def test_signed_raw_counts(self):
        motor = self.result["encoder_records"][-1]
        self.assertEqual(motor["mode"], 5)
        self.assertEqual(motor["recorded_home_tick"], -211)
        self.assertEqual(motor["sampled_ticks"], [4050, 4050])

    def test_bad_gripper_cases(self):
        model = self.result["offline_model"]
        for change in [{"factor": -1}, {"offset": .002}, {"follows": "omx_joint4"},
                       {"axis": [0, 1, 0]}, {"kind": "revolute"}]:
            with self.subTest(change=change):
                joints = copy.deepcopy(model["topology"])
                joints["omx_gripper_sub"].update(change)
                with self.assertRaises(ValueError):
                    audit.jaws(joints, model["collisions"]["link_groups"])

    def test_missing_finger_mesh(self):
        model = self.result["offline_model"]
        groups = copy.deepcopy(model["collisions"]["link_groups"])
        groups["arm"].remove("omx_gripper_link_sub")
        with self.assertRaises(ValueError):
            audit.jaws(model["topology"], groups)

    def test_cycle(self):
        root = audit.ET.parse(audit.MODEL).getroot()
        root.find("./joint[@name='omx_joint2']/parent").set("link", "omx_link4")
        with self.assertRaisesRegex(ValueError, "Cycle"):
            audit.topology(root)


if __name__ == "__main__":
    main()
