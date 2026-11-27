import math
import unittest

import numpy as np

from dexman_calibrate.installation_solver import matrix_to_rpy, solve_installation


def calibration(side, point):
    return {
        "parameters": {
            "name": f"{side}_arm_handeye",
            "calibration_type": "eye_on_base",
            "robot_base_frame": f"{side}_base_link",
            "robot_effector_frame": f"{side}_link7",
            "tracking_base_frame": "camera_top_link",
            "tracking_marker_frame": "apriltag_marker_top",
        },
        "transform": {
            "translation": {"x": -point[0], "y": -point[1], "z": -point[2]},
            "rotation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
        },
    }


def plane():
    return {"tracking_base_frame": "camera_top_link", "point": [0, 0, 0], "normal": [0, 0, 1], "sample_count": 100}


class InstallationSolverTest(unittest.TestCase):
    def test_constrained_installation_and_camera_transform(self):
        result = solve_installation(
            calibration("left", [0.02, 0.12, 0.42]),
            calibration("right", [0.02, -0.08, 0.42]),
            plane(),
        )
        left = result["installation"]["left_base_joint"]["xyz"]
        right = result["installation"]["right_base_joint"]["xyz"]
        np.testing.assert_allclose(left, [0.0, 0.1, 0.42])
        np.testing.assert_allclose(right, [0.0, -0.1, 0.42])
        np.testing.assert_allclose(result["base_link_to_camera_top_link"]["xyz"], [-0.02, -0.02, 0])
        self.assertAlmostEqual(result["geometry"]["line_to_table_normal_angle_deg"], 0.0)

    def test_separation_is_projected_onto_table_plane(self):
        result = solve_installation(
            calibration("left", [0.0, 0.1, 0.4]),
            calibration("right", [0.0, -0.1, 0.45]),
            plane(),
        )
        # The raw measurements contain a height mismatch.  Preserve the
        # individual heights while using the table-plane projection for Y.
        np.testing.assert_allclose(
            result["installation"]["left_base_joint"]["xyz"], [0.0, 0.1, 0.4]
        )
        np.testing.assert_allclose(
            result["installation"]["right_base_joint"]["xyz"], [0.0, -0.1, 0.45]
        )
        self.assertGreater(result["geometry"]["measured_base_separation_m"], 0.2)
        self.assertAlmostEqual(result["geometry"]["base_separation_m"], 0.2)
        self.assertAlmostEqual(result["geometry"]["raw_left_right_height_difference_m"], -0.05)
        self.assertAlmostEqual(result["geometry"]["full_3d_base_line_to_base_y_angle_deg"], math.degrees(math.atan2(0.05, 0.2)))
        self.assertEqual(result["installation_model"], "independent_z")

    def test_normal_sign_is_chosen_toward_arm_origins(self):
        inverted_plane = {**plane(), "normal": [0, 0, -1]}
        result = solve_installation(
            calibration("left", [0, 0.1, 0.4]), calibration("right", [0, -0.1, 0.4]), inverted_plane
        )
        np.testing.assert_allclose(result["geometry"]["table_normal_tracking"], [0, 0, 1])

    def test_rejects_wrong_arm_frames_and_degenerate_data(self):
        bad = calibration("left", [0, 0.1, 0.4])
        bad["parameters"]["robot_base_frame"] = "base_link"
        with self.assertRaisesRegex(ValueError, "left hand-eye"):
            solve_installation(bad, calibration("right", [0, -0.1, 0.4]), plane())
        with self.assertRaisesRegex(ValueError, "degenerate"):
            solve_installation(calibration("left", [0, 0, 0.4]), calibration("right", [0, 0, 0.4]), plane())

    def test_matrix_to_rpy_identity(self):
        np.testing.assert_allclose(matrix_to_rpy(np.eye(3)), [0, 0, 0])


if __name__ == "__main__":
    unittest.main()
