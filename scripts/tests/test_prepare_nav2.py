"""Nav2 workspace initialization, additive upgrades and one-time migration."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import yaml

from scripts.prepare_nav2 import prepare


TEMPLATE = (Path(__file__).resolve().parents[2] /
            'model/launch/track_launch/robot_core/config/function/nav2.default.yaml')


class PrepareNav2Test(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.factory = self.root / 'nav2.default.yaml'
        self.factory.write_bytes(TEMPLATE.read_bytes())
        self.runtime = self.root / 'nav2.yaml'
        self.legacy = self.root / 'p1-parameters.json'

    def test_first_build_and_rebuild(self):
        prepare(self.root)
        original = self.runtime.read_text()
        self.assertEqual(original, self.factory.read_text())
        defaults = yaml.safe_load(original)['controller_server']['ros__parameters']['FollowPath']
        tuned = '# 本车\n' + original.replace(
            f"PathAlign.scale: {defaults['PathAlign.scale']}", 'PathAlign.scale: 7.5  # tuned')
        self.assertIn('PathAlign.scale: 7.5  # tuned', tuned)
        self.runtime.write_text(tuned)
        before = self.runtime.stat()
        prepare(self.root)
        self.assertEqual(before.st_ino, self.runtime.stat().st_ino)
        self.assertEqual(self.runtime.read_text(), tuned)
        self.assertEqual(self.factory.read_text(), original)

    def test_additive_upgrade(self):
        prepare(self.root)
        local = self.runtime.read_text().replace('xy_goal_tolerance: 0.15', 'xy_goal_tolerance: 0.18  # 本车', 1)
        self.runtime.write_text(local)
        factory = yaml.safe_load(self.factory.read_text())
        params = factory['controller_server']['ros__parameters']
        params['goal_checker'].update(xy_goal_tolerance=0.12, new_value=3.2)
        params['new_group'] = {'enabled': True, 'plugins': ['A', 'B']}
        self.factory.write_text(yaml.safe_dump(factory))
        prepare(self.root)
        merged = self.runtime.read_text()
        self.assertIn('xy_goal_tolerance: 0.18  # 本车', merged)
        params['goal_checker']['xy_goal_tolerance'] = 0.18
        self.assertEqual(yaml.safe_load(merged), factory)
        prepare(self.root)
        self.assertEqual(self.runtime.read_text(), merged)

    def test_migrate_only_when_missing(self):
        saved = {'nav2_goal_progress': {'values': {'xy_goal_tolerance': 0.21}},
                 'nav2_critics': {'values': {'path_align': 9}},
                 'mola_gicp': {'values': {'max_icp_iterations': 10}}}
        self.legacy.write_text(json.dumps(saved))
        prepare(self.root, self.root)
        first = self.runtime.read_text()
        self.assertIn('PathAlign.scale: 9.0', first)
        self.assertIn('xy_goal_tolerance: 0.21', first)
        self.assertEqual(json.loads(self.legacy.read_text()), saved)
        self.runtime.write_text(first.replace('PathAlign.scale: 9.0', 'PathAlign.scale: 6.0'))
        prepare(self.root, self.root)
        self.assertIn('PathAlign.scale: 6.0', self.runtime.read_text())
        self.assertEqual(self.factory.read_bytes(), TEMPLATE.read_bytes())

    def test_bad_legacy_never_creates_partial_file(self):
        for bad in ({'unknown': 5}, {'base_obstacle': 0}, {'path_dist': True}):
            self.legacy.write_text(json.dumps({'nav2_critics': {'values': bad}}))
            with self.assertRaises(ValueError):
                prepare(self.root, self.root)
            self.assertFalse(self.runtime.exists())

    def test_invalid_local_file_not_replaced(self):
        for bad in ('x: 1\nx: 2\n', 'controller_server: 5\n', 'not: [valid', ''):
            self.runtime.write_text(bad)
            with self.assertRaises((ValueError, yaml.YAMLError)):
                prepare(self.root)
            self.assertEqual(self.runtime.read_text(), bad)

    def test_refuse_runtime_symlink(self):
        self.runtime.symlink_to(self.factory)
        with self.assertRaises(ValueError):
            prepare(self.root)
        self.assertEqual(self.factory.read_bytes(), TEMPLATE.read_bytes())
