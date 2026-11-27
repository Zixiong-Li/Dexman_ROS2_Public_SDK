"""Start the control stack and MoveIt (Gazebo by default)."""
import os
import sys

sys.path.insert(0, os.path.dirname(__file__))
from moveit_common import generate  # noqa: E402


def generate_launch_description():
    return generate(bringup=True)
