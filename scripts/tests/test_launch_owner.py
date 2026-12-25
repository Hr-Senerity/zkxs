"""Run on Linux with Python and PyYAML. No ROS domain traffic or hardware."""
import os
from pathlib import Path
import subprocess
import sys
import unittest
from uuid import uuid4

SUPPORT = Path(__file__).resolve().parents[2] / 'model/common/aether_device_launch'


@unittest.skipUnless(sys.platform == 'linux', 'deployment uses Linux flock and procfs')
class LaunchOwnerTest(unittest.TestCase):
    def setUp(self):
        self.env = dict(os.environ, PYTHONPATH=str(SUPPORT),
                        AETHER_VEHICLE_ID='qa-' + uuid4().hex, ROS_DOMAIN_ID='42')

    def claim(self, key='mola_grid', **overrides):
        return subprocess.run(
            [sys.executable, '-B', '-c',
             'from aether_device_launch import Owner; import sys; Owner(sys.argv[1])', key],
            env={**self.env, **overrides}, capture_output=True, text=True, timeout=10)

    def test_parallel_names_and_crash_recovery(self):
        with subprocess.Popen(
                [sys.executable, '-B', '-c',
                 "from aether_device_launch import Owner; import time; "
                 "Owner('mola_grid'); print('ready', flush=True); time.sleep(30)"],
                env=self.env, stdout=subprocess.PIPE, text=True) as owner:
            try:
                self.assertEqual(owner.stdout.readline().strip(), 'ready')
                self.assertIn('already running', self.claim().stderr)
                self.assertEqual(self.claim(ROS_DOMAIN_ID='43').returncode, 0)
                self.assertEqual(self.claim(AETHER_VEHICLE_ID='qa-' + uuid4().hex).returncode, 0)
                self.assertEqual(self.claim('mola').returncode, 0)
                self.assertIsNone(owner.poll())
            finally:
                owner.kill()
        self.assertEqual(self.claim().returncode, 0)

    def test_invalid_lock_keys(self):
        for env in ({'AETHER_VEHICLE_ID': '../a'}, {'ROS_DOMAIN_ID': 'x'}, {'ROS_DOMAIN_ID': '233'}):
            with self.subTest(env=env):
                self.assertNotEqual(self.claim(**env).returncode, 0)
        self.assertNotEqual(self.claim('../grid').returncode, 0)


if __name__ == '__main__':
    unittest.main()
