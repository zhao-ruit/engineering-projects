import unittest

import numpy as np

from fk import ArmParameters, forward_kinematics


class ForwardKinematicsTests(unittest.TestCase):
    def test_known_positions(self):
        cases = [
            ([0, 0, 0, 0], [0, 0, 552]),
            ([0, 90, 0, 0], [340, 0, 212]),
            ([90, 90, 0, 0], [0, 340, 212]),
            ([0, 0, 90, 0], [190, 0, 362]),
            ([0, 0, 0, 90], [60, 0, 492]),
            ([0, 0, 0, -90], [-60, 0, 492]),
        ]
        for angles, expected in cases:
            with self.subTest(angles=angles):
                pose = forward_kinematics(angles, degrees=True)
                np.testing.assert_allclose(pose[:3, 3], expected, atol=1e-10)

    def test_general_pose_matches_independent_planar_equations(self):
        q = np.deg2rad([37, -25, 62, -18])
        pitch = np.cumsum(q[1:])
        lengths = np.array([150, 130, 60])
        radius = lengths @ np.sin(pitch)
        expected = [radius * np.cos(q[0]), radius * np.sin(q[0]),
                    212 + lengths @ np.cos(pitch)]
        pose = forward_kinematics(q)
        np.testing.assert_allclose(pose[:3, 3], expected, atol=1e-10)
        rotation = pose[:3, :3]
        np.testing.assert_allclose(rotation.T @ rotation, np.eye(3), atol=1e-12)
        self.assertAlmostEqual(np.linalg.det(rotation), 1)
        np.testing.assert_allclose(rotation[:, 2],
                                   [np.cos(q[0]) * np.sin(pitch[-1]),
                                    np.sin(q[0]) * np.sin(pitch[-1]),
                                    np.cos(pitch[-1])], atol=1e-12)
        np.testing.assert_array_equal(pose[3], [0, 0, 0, 1])

    def test_custom_dimensions_and_units(self):
        parameters = ArmParameters(100, 80, 70, 20)
        np.testing.assert_allclose(
            forward_kinematics([0, 0, 0, 0], parameters)[:3, 3], [0, 0, 270])
        angles = [20, 30, -40, 50]
        np.testing.assert_allclose(
            forward_kinematics(angles, degrees=True),
            forward_kinematics(np.deg2rad(angles)))

    def test_limits_and_invalid_inputs(self):
        for angles in ([0, -45, 0, 0], [-135, 90, 90, -90], [135, 0, -90, 90]):
            forward_kinematics(angles, degrees=True)
        for angles in ([136, 0, 0, 0], [0, -46, 0, 0], [0, 91, 0, 0],
                       [0, 0, 91, 0], [0, 0, 0, -91], [0, 0, 0],
                       [0, np.nan, 0, 0], [0, 0, np.inf, 0]):
            with self.subTest(angles=angles), self.assertRaises(ValueError):
                forward_kinematics(angles, degrees=True)
        for kwargs in ({"upper_arm": -1}, {"tool_offset": np.nan},
                       {"joint_limits_deg": ((0, 1),)}):
            with self.assertRaises(ValueError):
                ArmParameters(**kwargs)


if __name__ == "__main__":
    unittest.main()
