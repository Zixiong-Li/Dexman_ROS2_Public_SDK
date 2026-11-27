import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import yaml

from dexman_calibrate.apply_installation import apply_profile, profile_values


def profile():
    return {
        "version": 2,
        "profile_type": "dexman_installation",
        "installation_model": "independent_z",
        "installation": {
            "left_base_joint": {"xyz": [1, 2, 3], "rpy": [0.1, 0.2, 0.3]},
            "right_base_joint": {"xyz": [-1, -2, -3], "rpy": [-0.1, -0.2, -0.3]},
        },
    }


class ApplyInstallationTest(unittest.TestCase):
    def test_render_and_apply(self):
        with TemporaryDirectory() as directory:
            tmp_path = Path(directory)
            source = tmp_path / "profile.yaml"
            source.write_text(yaml.safe_dump(profile()), encoding="utf-8")
            destination = tmp_path / "active_installation_params.xacro"
            destination.write_text("old", encoding="utf-8")
            apply_profile(source, destination)
            self.assertEqual(destination.with_name(destination.name + ".bak").read_text(), "old")
            text = destination.read_text()
            self.assertIn('dexman_active_left_base_z" value="3"', text)
            self.assertIn('dexman_active_right_base_yaw" value="-0.3"', text)
            self.assertEqual(profile_values(profile())["left"], [1.0, 2.0, 3.0, 0.1, 0.2, 0.3])


if __name__ == "__main__":
    unittest.main()
