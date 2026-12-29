from pathlib import Path
import runpy
from unittest import TestCase
from xml.etree import ElementTree

from launch import LaunchDescription
from launch_ros.actions import Node


ROOT = Path(__file__).resolve().parents[1]


class TestLaunch(TestCase):
    def test_runtime_dependencies(self):
        package = ElementTree.parse(ROOT / 'package.xml')
        dependencies = {e.text for e in package.getroot() if e.tag in ('depend', 'exec_depend')}
        self.assertIn('launch', dependencies)
        self.assertIn('launch_ros', dependencies)

    def test_launch_descriptions(self):
        for filename in ('ntrip_client_launch.py', 'ntrip_serial_device_launch.py'):
            with self.subTest(filename=filename):
                module = runpy.run_path(str(ROOT / 'launch' / filename))
                description = module['generate_launch_description']()
                self.assertIsInstance(description, LaunchDescription)
                self.assertTrue(any(isinstance(e, Node) for e in description.entities))
