import unittest
import xml.etree.ElementTree as ET

import xacro
from ament_index_python.packages import get_package_share_directory


class XacroConsistencyTest(unittest.TestCase):
    def test_description_and_moveit_use_same_installation_origins(self):
        paths = [
            f"{get_package_share_directory('dexman_description')}/robots/dexman/dexman.urdf.xacro",
            f"{get_package_share_directory('dexman_moveit')}/config/dexman.urdf.xacro",
        ]
        origins = []
        for path in paths:
            root = ET.fromstring(xacro.process_file(path).toxml())
            values = {}
            for joint in root.findall("joint"):
                if joint.attrib.get("name") in {"left_base_joint", "right_base_joint"}:
                    values[joint.attrib["name"]] = joint.find("origin").attrib
            origins.append(values)
        self.assertEqual(origins[0], origins[1])


if __name__ == "__main__":
    unittest.main()
