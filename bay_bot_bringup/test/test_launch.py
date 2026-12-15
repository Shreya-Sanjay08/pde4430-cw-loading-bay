"""Check that the launch files load and describe the expected nodes."""

import importlib.util
import os

from launch_ros.actions import Node

LAUNCH_DIR = os.path.join(os.path.dirname(__file__), '..', 'launch')


def load_launch_description(file_name):
    """Import a launch file and call generate_launch_description()."""
    path = os.path.join(LAUNCH_DIR, file_name)
    spec = importlib.util.spec_from_file_location('launch_under_test', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description()


def test_sim_launch_generates():
    description = load_launch_description('sim.launch.py')
    assert len(description.entities) > 0


def test_sim_launch_starts_the_robot_nodes():
    description = load_launch_description('sim.launch.py')
    executables = {e.node_executable for e in description.entities if isinstance(e, Node)}
    assert 'robot_state_publisher' in executables
    assert 'create' in executables
    assert 'parameter_bridge' in executables
