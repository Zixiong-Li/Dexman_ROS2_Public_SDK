from glob import glob
import os
from setuptools import setup

package_name = "dexman_calibrate"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "test"), glob("test/*.py")),
        ("share/" + package_name, ["README.md"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "capture_table_plane = dexman_calibrate.table_plane_calibrator:main",
            "generate_installation_params = dexman_calibrate.installation_solver:main",
            "apply_installation_params = dexman_calibrate.apply_installation:main",
            "publish_top_camera_calibration = dexman_calibrate.calibration_publisher:main",
        ],
    },
)
