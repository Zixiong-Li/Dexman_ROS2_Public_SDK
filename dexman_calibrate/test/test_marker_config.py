import tempfile
import unittest
from pathlib import Path

import yaml

from dexman_calibrate.marker_config import (
    apriltag_parameters,
    load_marker_config,
    resolve_marker_topics,
)


CONFIG = Path(__file__).resolve().parents[1] / "config" / "marker.yaml"


def _load_mapping(config):
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as stream:
        yaml.safe_dump(config, stream)
        path = stream.name
    try:
        return load_marker_config(path)
    finally:
        Path(path).unlink(missing_ok=True)


class MarkerConfigTest(unittest.TestCase):
    def test_default_board_is_36h11_id0_20cm(self):
        config = load_marker_config(CONFIG)
        self.assertEqual(config["family"], "36h11")
        self.assertEqual(config["marker_id"], 0)
        self.assertAlmostEqual(config["marker_size_m"], 0.20)
        self.assertIs(config["image_is_rectified"], False)

        topics = resolve_marker_topics(config)
        self.assertEqual(topics.source_image, "/camera/camera_top/color/image_raw")
        self.assertEqual(topics.apriltag_image, "/camera/camera_top/color/image_rect")
        self.assertEqual(topics.camera_info, "/camera/camera_top/color/camera_info")

        parameters = apriltag_parameters(config)
        self.assertEqual(parameters["family"], "36h11")
        self.assertEqual(parameters["pose_estimation_method"], "pnp")
        self.assertEqual(parameters["detector.decimate"], 1.0)
        self.assertEqual(parameters["tag.ids"], [0])
        self.assertEqual(parameters["tag.frames"], ["apriltag_marker_top"])
        self.assertEqual(parameters["tag.sizes"], [0.20])
        self.assertIsInstance(parameters["tag.sizes"][0], float)

    def test_raw_image_with_rectified_flag_is_rejected(self):
        config = load_marker_config(CONFIG)
        config["image_is_rectified"] = True
        with self.assertRaisesRegex(ValueError, "image_raw"):
            resolve_marker_topics(config)

    def test_rectified_image_without_flag_is_rejected(self):
        config = load_marker_config(CONFIG)
        config["image_topic"] = "/camera/camera_top/color/image_rect"
        config["image_is_rectified"] = False
        with self.assertRaisesRegex(ValueError, "already rectified"):
            resolve_marker_topics(config)

    def test_rectified_image_is_forwarded_without_a_second_rectify(self):
        config = load_marker_config(CONFIG)
        config["image_topic"] = "/camera/camera_top/color/image_rect_color"
        config["image_is_rectified"] = True
        topics = resolve_marker_topics(config)
        self.assertIsNone(topics.source_image)
        self.assertEqual(topics.apriltag_image, config["image_topic"])

    def test_camera_info_must_stay_beside_the_image(self):
        config = load_marker_config(CONFIG)
        config["camera_info_topic"] = "/other/camera_info"
        with self.assertRaisesRegex(ValueError, "sibling"):
            resolve_marker_topics(config)

    def test_string_bool_is_rejected(self):
        config = load_marker_config(CONFIG)
        config["image_is_rectified"] = "false"
        with self.assertRaisesRegex(ValueError, "boolean"):
            _load_mapping(config)
