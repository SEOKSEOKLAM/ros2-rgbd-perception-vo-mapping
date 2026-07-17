#!/usr/bin/python3
import importlib.util
import math
from pathlib import Path
import unittest

import numpy as np

MODULE_PATH = Path(__file__).parents[1] / "evaluate_rgbd_vo.py"
SPEC = importlib.util.spec_from_file_location("evaluator", MODULE_PATH)
evaluator = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(evaluator)


def trajectory(count=10):
    poses = []
    for index in range(count):
        pose = np.eye(4)
        pose[0, 3] = 0.1 * index
        poses.append((float(index), pose))
    return poses


class EvaluationTests(unittest.TestCase):
    def test_identical_trajectory_zero_ate(self):
        result, _ = evaluator.evaluate(trajectory(), trajectory(), 0.01, 1)
        self.assertLess(result["ate_translation_m"]["rmse"], 1e-12)

    def test_rigid_transform_aligns_without_scale(self):
        gt = trajectory()
        transformed = []
        rotation = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]], dtype=float)
        for timestamp, pose in gt:
            changed = np.eye(4); changed[:3, :3] = rotation @ pose[:3, :3]
            changed[:3, 3] = rotation @ pose[:3, 3] + np.array([2, 3, 1])
            transformed.append((timestamp, changed))
        result, _ = evaluator.evaluate(transformed, gt, 0.01, 1)
        self.assertLess(result["ate_translation_m"]["rmse"], 1e-12)
        self.assertEqual(result["alignment_scale"], 1.0)

    def test_known_translation_scale_error_is_not_hidden(self):
        gt = trajectory()
        estimated = []
        for timestamp, pose in gt:
            changed = pose.copy(); changed[0, 3] *= 2.0; estimated.append((timestamp, changed))
        result, _ = evaluator.evaluate(estimated, gt, 0.01, 1)
        self.assertGreater(result["ate_translation_m"]["rmse"], 0.2)
        self.assertGreater(result["path_length_ratio"], 1.9)

    def test_known_rotation_rpe_and_timestamp_exclusion(self):
        gt = trajectory(5)
        estimated = trajectory(5)
        angle = math.radians(10)
        estimated[2][1][:3, :3] = np.array([[math.cos(angle), -math.sin(angle), 0],
                                             [math.sin(angle), math.cos(angle), 0], [0, 0, 1]])
        result, _ = evaluator.evaluate(estimated, gt, 0.01, 1)
        self.assertGreater(result["rpe_rotation_deg"]["rmse"], 1.0)
        shifted = [(timestamp + 0.1, pose) for timestamp, pose in estimated]
        self.assertEqual(evaluator.associate(shifted, gt, 0.01), [])


if __name__ == "__main__":
    unittest.main()
