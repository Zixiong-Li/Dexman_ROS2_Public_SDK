"""Shared AprilTag board settings for the Dexman calibration launches.

``apriltag_ros`` estimates pose from ``CameraInfo.P`` and ignores distortion.
Its image must already be rectified. ``image_raw`` stays the default camera
topic; the launch rectifies it before the detector when ``image_is_rectified``
is false.
"""

from __future__ import annotations

import os
from dataclasses import dataclass

import yaml


_TAG_FAMILIES = {
    "16h5",
    "25h9",
    "36h11",
    "Circle21h7",
    "Circle49h12",
    "Custom48h12",
    "Standard41h12",
    "Standard52h13",
}

_REQUIRED = (
    "family",
    "marker_id",
    "marker_size_m",
    "image_topic",
    "camera_info_topic",
    "image_is_rectified",
    "tracking_base_frame",
    "tracking_marker_frame",
)


@dataclass(frozen=True)
class MarkerTopics:
    """Image topics used by rectification and by ``apriltag_node``.

    ``source_image`` is the distorted input of ``image_proc`` rectify.
    It is ``None`` when the configured image is already rectified.
    ``apriltag_image`` is the rectified image ``apriltag_ros`` subscribes to.
    """

    source_image: str | None
    apriltag_image: str
    camera_info: str


def default_marker_config_path() -> str:
    from ament_index_python.packages import get_package_share_directory

    return os.path.join(
        get_package_share_directory("dexman_calibrate"), "config", "marker.yaml"
    )


def load_marker_config(path: str | None = None) -> dict:
    config_path = path or default_marker_config_path()
    with open(config_path, encoding="utf-8") as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict):
        raise ValueError(f"{config_path} must contain a YAML mapping")
    missing = [key for key in _REQUIRED if key not in data]
    if missing:
        raise ValueError(f"{config_path} is missing {missing}")
    if not isinstance(data["image_is_rectified"], bool):
        raise ValueError("image_is_rectified must be a boolean, not a string")
    if data["family"] not in _TAG_FAMILIES:
        raise ValueError(
            f"family {data['family']!r} is not supported by apriltag_ros; "
            f"expected one of {sorted(_TAG_FAMILIES)}"
        )
    if int(data["marker_id"]) < 0:
        raise ValueError("marker_id must be >= 0")
    if float(data["marker_size_m"]) <= 0.0:
        raise ValueError("marker_size_m must be positive")
    return data


def camera_info_topic_for_image(image_topic: str) -> str:
    """Sibling ``camera_info`` topic used by image_transport."""
    parent, separator, _name = image_topic.rpartition("/")
    if not separator:
        return "camera_info"
    return f"{parent}/camera_info"


def _basename(topic: str) -> str:
    return topic.rstrip("/").rpartition("/")[2]


def _is_raw_topic(topic: str) -> bool:
    return _basename(topic) == "image_raw" or _basename(topic).endswith("_raw")


def _is_rectified_topic(topic: str) -> bool:
    name = _basename(topic)
    return "image_rect" in name or name.endswith("_rect")


def rectified_topic_for(image_topic: str) -> str:
    """Rectified sibling that stays in the same namespace as ``camera_info``."""
    parent, separator, name = image_topic.rpartition("/")
    if name == "image_raw":
        rect_name = "image_rect"
    elif name.endswith("_raw"):
        rect_name = name[: -len("_raw")] + "_rect"
    else:
        rect_name = "image_rect"
    if not separator:
        return rect_name
    return f"{parent}/{rect_name}"


def resolve_marker_topics(config: dict) -> MarkerTopics:
    """Choose the rectified image that ``apriltag_ros`` is allowed to consume.

    ``apriltag_ros`` derives ``camera_info`` as the sibling of its image topic
    and does not apply ``CameraInfo.D``. Feeding it ``image_raw`` repeats the
    old hand-eye failure mode.
    """
    image = str(config["image_topic"])
    info = str(config["camera_info_topic"])
    rectified = config["image_is_rectified"]
    expected_info = camera_info_topic_for_image(image)
    if info != expected_info:
        raise ValueError(
            f"camera_info_topic {info} must be the sibling of {image} "
            f"({expected_info}). apriltag_ros subscribes to that sibling."
        )
    if rectified and _is_raw_topic(image):
        raise ValueError(
            f"{image} is not a rectified image, but image_is_rectified is true. "
            "apriltag_ros would ignore distortion and bias the hand-eye result."
        )
    if not rectified and _is_rectified_topic(image):
        raise ValueError(
            f"{image} is already rectified, but image_is_rectified is false. "
            "Set image_is_rectified true, or pass the matching image_raw topic "
            "so the launch can rectify it once."
        )
    if rectified:
        return MarkerTopics(source_image=None, apriltag_image=image, camera_info=info)
    return MarkerTopics(
        source_image=image,
        apriltag_image=rectified_topic_for(image),
        camera_info=info,
    )


def apriltag_parameters(config: dict) -> dict:
    """Parameters for ``apriltag_ros`` ``apriltag_node``.

    ``marker_size_m`` is the outer edge of the black square, in meters.
    ``detector.decimate`` stays at 1 so quad detection keeps full resolution.
    """
    size = float(config["marker_size_m"])
    return {
        "image_transport": "raw",
        "family": str(config["family"]),
        "size": size,
        "max_hamming": 0,
        "qos_profile": "default",
        "pose_estimation_method": "pnp",
        "detector.threads": 2,
        "detector.decimate": 1.0,
        "detector.blur": 0.0,
        "detector.refine": True,
        "detector.sharpening": 0.25,
        "detector.debug": False,
        "tag.ids": [int(config["marker_id"])],
        "tag.frames": [str(config["tracking_marker_frame"])],
        "tag.sizes": [size],
    }
