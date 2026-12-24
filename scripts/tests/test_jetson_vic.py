"""No host package commands are executed."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from scripts import jetson_vic as vic


class VicTest(unittest.TestCase):
    version = '36.4.4-20250616085344'

    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.calls = []
        self.present = None
        self.index = self.version
        self.plan = f'Inst {vic.API} ({self.version} test [arm64])\nConf {vic.API} ({self.version} test [arm64])'
        for name in vic.LIBRARIES:
            (self.root / name).touch()
        stub = patch.multiple(vic, INCLUDE=self.root, LIB=self.root, run=self.fake)
        stub.start()
        self.addCleanup(stub.stop)

    def fake(self, *args):
        self.calls.append(args)
        if args[0] == 'dpkg-query':
            version = self.version if args[-1] == vic.RUNTIME else self.present
            return 'installed ' + version if version else ''
        if args[0] == 'apt-cache':
            return f'{vic.API} | {self.index} | repo'
        if '--simulate' in args:
            return self.plan
        if args == ('apt-get', 'update'):
            return ''
        self.assertEqual(args[0:2], ('apt-get', '-y'))
        self.assertIn('--no-remove', args)
        self.assertEqual(args[-1], f'{vic.API}={self.version}')
        self.present = self.version
        for name in vic.HEADERS:
            (self.root / name).touch()
        return ''

    def changes(self):
        return [cmd for cmd in self.calls if cmd[0] == 'apt-get' and '--simulate' not in cmd]

    def test_check_and_incremental_never_install(self):
        vic.ensure('check')
        with self.assertRaisesRegex(ValueError, 'full deployment'):
            vic.ensure('update')
        self.assertFalse(self.changes())

    def test_install_once(self):
        vic.ensure('prepare')
        vic.ensure('prepare')
        self.assertEqual(len(self.changes()), 1)

    def test_no_substitution(self):
        self.index = '36.4.7'
        with self.assertRaisesRegex(ValueError, 'index'):
            vic.ensure('check')
        self.assertFalse(self.changes())
        with self.assertRaisesRegex(ValueError, 'No matching'):
            vic.ensure('prepare')
        self.assertEqual(self.changes(), [('apt-get', 'update')])

    def test_unsafe_transactions(self):
        for extra in ['Remv libx [1]', 'Inst nvidia-l4t-core (36.4.7 repo)',
                      'Inst another [2] (3 repo)', 'Conf another (2 repo)']:
            with self.subTest(extra=extra), patch.object(self, 'plan', self.plan + '\n' + extra):
                with self.assertRaises(ValueError):
                    vic.ensure('prepare')
        self.assertFalse(self.changes())

    def test_mismatched_installed_api(self):
        self.present = '36.4.7'
        with self.assertRaisesRegex(ValueError, 'differs'):
            vic.ensure('prepare')
        self.assertFalse(self.changes())

    def test_no_runtime_repair(self):
        (self.root / vic.LIBRARIES[0]).unlink()
        with self.assertRaisesRegex(ValueError, 'runtime missing'):
            vic.ensure('prepare')
        self.assertFalse(self.changes())
