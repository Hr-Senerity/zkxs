"""Offline F28 tests. All host files live in an isolated temporary directory."""
from contextlib import closing
import json
from pathlib import Path
import sqlite3
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from scripts import vehicle_identity as identity


def cbor(value):
    # Definite lengths as written by nlohmann::json. Use non-shortest lengths
    # deliberately to exercise multi-byte reads and bounds checks.
    if isinstance(value, dict):
        return bytes([160 + len(value)]) + b''.join(cbor(k) + cbor(v) for k, v in value.items())
    if isinstance(value, str):
        return b'\x78' + bytes([len(value)]) + value.encode()
    if isinstance(value, bytes):
        return b'\x59' + len(value).to_bytes(2, 'big') + value
    return bytes([value])


def task(owner, endian='little'):
    return (bytes([0, endian == 'little', 0, 0]) + (len(owner) + 1).to_bytes(4, endian)
            + owner.encode() + b'\0' + bytes(80))


class IdentityTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.state = self.root / 'deployment.json'
        self.env = {'AETHER_VEHICLE_ID': 'track-7'}
        self.core = {'environment': self.env, 'volumes': [
            {'type': 'bind', 'target': '/workspace/aether', 'source': str(self.root)}]}
        self.journal = self.root / 'maps/task_executor/state.cbor'
        self.journal.parent.mkdir(parents=True)

    def check(self):
        identity.check_identity(self.core, self.root, config_dir=self.root, state_file=self.state)

    def test_first_deploy_and_retry(self):
        self.check()
        self.assertFalse(self.journal.exists() or self.state.exists())
        self.state.write_text('{"vehicle_id":null,"status":"FAILED"}')
        self.check()
        self.state.write_text('{"vehicle_id":null,"status":"SUCCESS"}')
        with self.assertRaises(ValueError):
            self.check()

    def test_bound_even_without_journal(self):
        for status in ('SUCCESS', 'FAILED', 'DEPLOYING'):
            self.state.write_text(json.dumps(dict(vehicle_id='track-7', status=status)))
            self.env.update(AETHER_VEHICLE_ID='track-7', AETHER_GATEWAY_ADDRESSES='192.168.0.55',
                            AETHER_LIDAR_MODEL='livox_mid360s')
            self.check()
            self.env['AETHER_VEHICLE_ID'] = 'aether-001'
            with self.assertRaisesRegex(ValueError, 'deployment.json.*AETHER_VEHICLE_ID=track-7'):
                self.check()

    def test_previous_product_only_proves_identity(self):
        def check():
            identity.check_previous_identity(self.core, self.root, self.root, self.state)
        self.state.write_text('{"vehicle_id":"track-7","status":"SUCCESS"}')
        old = self.root / 'robot-core.env'
        old.write_text('ZKXS_VEHICLE_ID=track-7')
        connect = self.root / 'connect-runtime.env'
        connect.write_text(f'ZKXS_CONNECT_HOST_DIR={self.root}/connect/track-7')
        with patch.object(identity, '_installed_vehicle', return_value='track-7') as read:
            check()
            read.assert_called_once_with(old, legacy=True)
            connect.write_text('ZKXS_CONNECT_HOST_DIR=/home/other/connect/track-7')
            with self.assertRaisesRegex(ValueError, 'Previous identity'):
                check()
        self.env['AETHER_VEHICLE_ID'] = 'aether-001'
        with self.assertRaisesRegex(ValueError, 'deployment.json'):
            check()

    def test_pre_state_deployment(self):
        old = self.root / 'robot-core.env'
        old.write_text('AETHER_VEHICLE_ID=previous')
        with patch.object(identity, '_installed_vehicle', return_value='previous'):
            with self.assertRaisesRegex(ValueError, 'robot-core.env.*previous'):
                self.check()
        self.assertEqual(old.read_text(), 'AETHER_VEHICLE_ID=previous')

    def test_old_gateway_directory(self):
        old = self.root / 'connect-runtime.env'
        old.write_text(f'AETHER_CONNECT_HOST_DIR={self.root}/connect/previous\n')
        with self.assertRaisesRegex(ValueError, 'connect-runtime.env.*previous'):
            self.check()

    def test_only_legacy_pairing_remains(self):
        other = self.root / 'connect/old-vehicle'
        other.mkdir(parents=True)
        (other / 'gateway.sqlite3').touch()
        with self.assertRaisesRegex(ValueError, 'AETHER_VEHICLE_ID=old-vehicle'):
            self.check()
        self.assertFalse((self.root / 'connect/track-7').exists())

    def test_reassigned_device_uses_clean_storage(self):
        self.state.write_text('{"vehicle_id":"old-vehicle","status":"SUCCESS"}')
        with self.assertRaisesRegex(ValueError, 'old-vehicle'):
            self.check()
        # Simulate a new administrator-provisioned storage root. Deployment never clears the old one.
        new = self.root / 'reset'
        self.core['volumes'][0]['source'] = str(new)
        identity.check_identity(self.core, new, config_dir=new, state_file=new / 'deployment.json')
        self.assertIn('old-vehicle', self.state.read_text())
        self.assertFalse(new.exists())

    def test_gateway_database_is_preserved(self):
        db = self.root / 'connect/track-7/gateway.sqlite3'
        db.parent.mkdir(parents=True)
        with closing(sqlite3.connect(db)) as conn, conn:
            conn.execute('CREATE TABLE config (key TEXT PRIMARY KEY, value TEXT)')
            conn.execute("INSERT INTO config VALUES ('vehicle_id','other')")
        before = db.read_bytes()
        with self.assertRaisesRegex(ValueError, 'gateway.sqlite3.*other'):
            self.check()
        self.assertEqual(before, db.read_bytes())

    def test_empty_and_all_supported_schemas(self):
        for schema in range(1, 5):
            for tasks in ({}, {'latest': task('track-7'), 'old': task('track-7', 'big')}):
                journal = cbor(dict(schema=schema, tasks=tasks, latest_id='latest' if tasks else '',
                                    requests={'id': dict(response=b'hello', created_s=1)}))
                self.journal.write_bytes(journal)
                self.check()
                self.assertEqual(journal, self.journal.read_bytes())

    def test_foreign_task_in_overridden_journal(self):
        self.env['AETHER_TASK_STATE_FILE'] = '/data/other.cbor'
        self.core['volumes'].append(dict(type='bind', target='/data', source=str(self.root)))
        (self.root / 'other.cbor').write_bytes(cbor(dict(schema=4, latest_id='a',
            tasks={'a': task('track-7'), 'b': task('another')})))
        with self.assertRaisesRegex(ValueError, 'other.cbor.*another'):
            self.check()

    def test_invalid_or_truncated(self):
        data = cbor(dict(schema=4, tasks={'a': task('track-7')}, latest_id='a'))
        for raw in (b'', data[:-1], data+b'x', b'\xa1\x61x\x5b'+b'\xff'*8,
                    cbor(dict(schema=4, latest_id='a', tasks={'a': b'abc'})),
                    cbor(dict(schema=5, latest_id='', tasks={}))):
            self.journal.write_bytes(raw)
            with self.assertRaisesRegex(ValueError, 'state.cbor'):
                self.check()

    def test_unknown_mount_and_escape(self):
        for raw in ('/tmp/unmounted', 'relative', '/workspace/aether/../escape'):
            self.env['AETHER_TASK_STATE_FILE'] = raw
            with self.assertRaisesRegex(ValueError, 'AETHER_TASK_STATE_FILE'):
                self.check()
