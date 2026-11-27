import importlib.util
import os


def generate_launch_description():
    spec = importlib.util.spec_from_file_location(
        'dexman_control_launch_common',
        os.path.join(os.path.dirname(__file__), 'control_common.py'))
    common = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(common)
    return common.generate('gazebo')
