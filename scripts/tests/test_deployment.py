"""Read-only host checks with fake Docker metadata and private installation trees."""
import copy
import os
import stat
import subprocess
from types import SimpleNamespace
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase, mock

from scripts import deployment as dep, vehicle_config, compute_backend, jetson_vic as vic


class DeploymentTests(TestCase):
    def test_previous_gateway_port(self):
        from scripts import preflight_deploy as pre
        env = dict(AETHER_GATEWAY_ADDRESSES='auto')
        with mock.patch.object(pre, 'errors', 0), mock.patch.object(pre, 'read_network', return_value=[]), \
                mock.patch.object(pre, 'command') as cmd:
            row = 'LISTEN 0 128 127.0.0.1:8443 0.0.0.0:* users:(("old",pid=10,fd=1))'
            cmd.side_effect = ['PID\n10', row, row]
            pre.gateway_listeners(env, 8443, ['current'], startup=True)
            self.assertEqual(pre.errors, 0)
            pre.gateway_listeners(env, 8443, [], startup=True)
            self.assertEqual(pre.errors, 1)

    def test_old_project_must_exit(self):
        # No calls to real systemd, Docker or host locks.
        guard = (Path(__file__).resolve().parents[2] / 'docker/deploy-compose.sh').read_text()
        with TemporaryDirectory() as tmp:
            script = guard.replace('/run/lock/', tmp + '/').replace('/etc/udev/rules.d/', tmp + '/') + '''
systemctl() {
    if [[ $1 == list-units ]]; then
        case "$CASE" in
            list-units) echo 'zkxs.service loaded active running';;
            units-error) return 1;;
        esac
    else
        [[ $1 == list-unit-files && "$*" != *zkxs* ]] || return 1
        echo 'other.service enabled enabled'
        echo 'zkxs-robot-core-usb.timer disabled enabled'
        case "$CASE" in
            list-unit-files) echo 'zkxs.service enabled enabled';;
            runtime) echo 'zkxs-discovery.service enabled-runtime disabled';;
            inventory-error) return 1;;
        esac
    fi
}
docker() {
    case "$CASE:$2" in
        project:--no-trunc) echo "abc zkxs /work";;
        device:--no-trunc) echo "abc custom /dev/zkxs-robot-core-dev";;
        mounted:-q) echo abc;;
        failed:*) return 1;;
    esac
}
guard_legacy
'''
            for case in ('clear', 'list-units', 'list-unit-files', 'runtime', 'units-error',
                         'inventory-error', 'project', 'device', 'mounted', 'failed'):
                result = subprocess.run(['bash', '-ec', script], env=dict(os.environ, CASE=case),
                                        text=True, capture_output=True)
                self.assertEqual(result.returncode == 0, case == 'clear', (case, result.stderr))
            self.assertEqual(list(Path(tmp).iterdir()), [])
            old_rule = Path(tmp) / '99-zkxs-usb.rules'
            old_rule.touch()
            result = subprocess.run(['bash', '-ec', script], env=dict(os.environ, CASE='clear'),
                                    text=True, capture_output=True)
            self.assertIn('99-zkxs-usb.rules', result.stderr)
            old_rule.unlink()
            import fcntl
            for lock in ('zkxs-deploy.lock', 'zkxs-activation.lock'):
                with (Path(tmp) / lock).open('w') as fd:
                    fcntl.flock(fd, fcntl.LOCK_EX)
                    result = subprocess.run(['bash', '-ec', script], env=dict(os.environ, CASE='clear'),
                                            text=True, capture_output=True)
                    self.assertIn('Legacy lock in use', result.stderr)

    def setUp(self):
        scratch = TemporaryDirectory()
        self.addCleanup(scratch.cleanup)
        self.root = Path(scratch.name)
        self.env = dict.fromkeys(dep.KEYS, "selected")
        self.env.update(AETHER_VEHICLE_TYPE="track", AETHER_VEHICLE_ID="test-1")
        self.model = {"name": "aether", "services": {
            role: {"environment": self.env.copy(), "image": role,
                   "volumes": [{"target": "/workspace/aether", "source": str(self.root)}]}
            for role in dep.ROLES}}
        self.core = self.model['services']['robot_core']
        self.core['device_cgroup_rules'] = list(vic.USB_RULES)
        self.spec = {'encoder': 'nvenc'}
        self.dev, self.sys = self.root / 'dev', self.root / 'sys'
        self.dev.mkdir()
        for patch in (mock.patch.multiple(vic, DEV=self.dev, SYS_CHAR=self.sys),
                      mock.patch.object(compute_backend, 'resolve', return_value=({'backend': self.spec}, vic)),
                      mock.patch.dict(sys.modules, vehicle_config=vehicle_config),
                      mock.patch.object(vehicle_config, 'role_package', return_value='track_launch'),
                      mock.patch.object(dep, 'image_id', side_effect=lambda service: service['image']),
                      mock.patch.object(dep, 'STATE', self.root / "deployment.json")):
            patch.start()
            self.addCleanup(patch.stop)

    def action(self, name, *args):
        with mock.patch.object(dep.json, 'load', return_value=self.model):
            dep.main(name, *args)

    def test_character_identity_and_projection(self):
        path = self.dev / 'host1x-fence'
        path.touch()
        with self.assertRaisesRegex(ValueError, 'character device'):
            vic.devices(self.spec)
        path.unlink()
        path.symlink_to('missing')
        with self.assertRaisesRegex(ValueError, 'symlink'):
            vic.devices(self.spec)
        path.unlink()
        path.touch()
        projection = self.root / 'projection'
        projection.mkdir()
        target = projection / path.name
        target.hardlink_to(path)
        event = self.sys / '489:0/uevent'
        event.parent.mkdir(parents=True)
        event.write_text('DEVNAME=host1x-fence')
        actual = path.stat()
        info = SimpleNamespace(st_mode=stat.S_IFCHR | 0o666, st_rdev=os.makedev(489, 0),
                               st_gid=0, st_uid=0, st_dev=actual.st_dev, st_ino=actual.st_ino)
        original = Path.lstat
        with mock.patch.object(Path, 'lstat', lambda p: info if p == path else original(p)):
            self.assertEqual(vic.devices(self.spec, projection)[path.name][0], 'c 489:0 rw')
            target.unlink()
            target.touch()
            with self.assertRaisesRegex(ValueError, 'projection'):
                vic.devices(self.spec, projection)
            event.write_text('DEVNAME=nvhost-ctrl-isp')
            with self.assertRaisesRegex(ValueError, 'identity'):
                vic.devices(self.spec)
            info.st_rdev = os.makedev(1, 3)
            event = self.sys / '1:3/uevent'
            event.parent.mkdir()
            event.write_text('DEVNAME=null')
            with self.assertRaisesRegex(ValueError, 'identity'):
                vic.devices(self.spec)
            path = path.rename(self.dev / 'v4l2-nvenc')
            self.assertEqual(vic.devices(self.spec)[path.name][1]['fixed'], '1:3')

    def test_boot_numbers_only(self):
        identity = dict(uid=0, gid=0, mode=0o666, fixed=None)
        nodes = {'host1x-fence': ('c 490:0 rw', identity)}
        rules = self.core['device_cgroup_rules']
        with mock.patch.object(vic, 'devices', return_value=nodes):
            rules.extend(vic.overlay(self.spec)['device_cgroup_rules'])
            before = dep.snapshot(self.model)
            nodes['host1x-fence'] = ('c 489:0 rw', identity)
            with self.assertRaisesRegex(ValueError, 'device rules'):
                dep.snapshot(self.model)  # overlay raced with device replacement
            rules[-1] = 'c 489:0 rw'
            self.assertEqual(dep.snapshot(self.model), before)
            self.assertEqual(rules[-1], 'c 489:0 rw')
            for invalid in ['c 489:* rw', 'c 489:0 rwm', 'b 489:0 rw', 'c 490:0 rw']:
                rules[-1] = invalid
                with self.assertRaisesRegex(ValueError, 'device rules'):
                    dep.snapshot(self.model)
            rules[-1] = 'c 489:0 rw'
            rules.append('c 490:0 rw')
            with self.assertRaises(ValueError):
                dep.snapshot(self.model)
            rules.pop()
            rules[0] = 'c 166:* rwm'
            with self.assertRaises(ValueError):
                dep.snapshot(self.model)
            rules[0] = vic.USB_RULES[0]
            for key in ('gid', 'uid', 'mode'):
                identity[key] += 1
                self.assertNotEqual(dep.snapshot(self.model), before)
                identity[key] -= 1
            nodes['nvmap'] = nodes.pop('host1x-fence')
            self.assertNotEqual(dep.snapshot(self.model), before)
            nodes.clear()
            rules.pop()
            self.assertNotEqual(dep.snapshot(self.model), before)
        with self.assertRaisesRegex(ValueError, 'Legacy'):
            dep.check({}, self.model)

    def test_launch_only_replaces_inactive_role(self):
        info = {'State': {'Status': 'running', 'Running': True, 'Restarting': False}}
        with mock.patch.object(dep, 'inspect_role', return_value=info), \
                mock.patch.object(dep, 'drift', return_value=[]) as drift:
            def plan():
                return dep.check_container(self.model, 'robot_core', 'launch')
            self.assertEqual(plan(), 'keep')
            drift.return_value = ['device rules']
            with self.assertRaisesRegex(ValueError, 'active container'):
                plan()
            info['State'].update(Status='exited', Running=False)
            self.assertEqual(plan(), 'replace')
            drift.return_value = []
            self.assertEqual(plan(), 'start')
            info['Config'] = {'Labels': {'com.docker.compose.config-hash': 'current'}}
            self.assertEqual(dep.check_container(self.model, 'robot_core', 'launch', ('current',)), 'reuse')
            self.assertEqual(dep.check_container(self.model, 'robot_core', 'launch', ('other',)), 'start')

    def test_only_expected_vic_change(self):
        before = dep.digest(dep.snapshot(self.model))
        path = '/usr/src/jetson_multimedia_api/include'
        mount = dict(type='bind', source=path, target=path, read_only=True)
        self.model['services']['robot_core']['volumes'].append(mount)
        after = dep.digest(dep.snapshot(self.model))
        self.assertNotEqual(before, after)
        self.assertEqual(dep.refreshed_digest(copy.deepcopy(self.model), before), after)
        mount['read_only'] = False
        with self.assertRaises(ValueError):
            dep.refreshed_digest(copy.deepcopy(self.model), before)
        mount['read_only'] = True
        self.model['services']['vision']['image'] = 'other'
        with self.assertRaises(ValueError):
            dep.refreshed_digest(copy.deepcopy(self.model), before)

    def test_mixed_selection_and_config_drift(self):
        before = dep.snapshot(self.model)
        self.model['services']['vision']['environment']['AETHER_IMU_MODEL'] = 'different'
        with self.assertRaises(ValueError):
            dep.snapshot(self.model)
        self.model['services']['vision']['environment'] = self.env.copy()
        self.model['services']['robot_core']['environment']['AETHER_LIDAR_HOST_INTERFACE'] = 'eth7'
        self.assertNotEqual(dep.snapshot(self.model), before)

    def test_batch_and_binding(self):
        self.action('begin', '', 'first', 'rev')
        self.assertIsNone(dep.read(dep.STATE)['vehicle_id'])
        self.action('build', 'first')
        for role in dep.ROLES:
            install = self.root / 'install' / role
            directory = install / 'track_launch/share/track_launch' / role
            directory.mkdir(parents=True)
            (directory / (role + '.launch.py')).touch()
            (install / 'setup.bash').touch()
            keys = dict(role=role, package='track_launch', selection=dep.selection(self.env))
            dep.save(dep.receipt(self.root, role), dict(keys, batch='old'))
            with self.assertRaises(ValueError):
                self.action('verified', 'first', role)
            dep.save(dep.receipt(self.root, role), dict(keys, batch='first'))
            self.action('verified', 'first', role)
        with self.assertRaises(ValueError):
            self.action('check')
        self.action('success', 'first')
        self.action('check')
        (install / 'setup.bash').unlink()
        with self.assertRaises(ValueError):
            self.action('check')
        self.action('begin', '', 'second', 'rev')
        self.action('stage', 'second', 'robot_core')
        self.action('fail', 'second', '130')
        state = dep.read(dep.STATE)
        self.assertEqual(state['vehicle_id'], 'test-1')
        self.assertEqual(state['roles']['robot_core'], 'FAILED')
        with self.assertRaises(ValueError):
            self.action('check')

    def test_single_role_restart(self):
        role = 'vision'
        info = {'Id': 'old', 'State': {'Status': 'running', 'StartedAt': 'new'}}
        with mock.patch.object(dep, 'inspect_role', return_value=info) as inspect, \
                mock.patch.object(dep, 'drift', return_value=[]):
            dep.check_container(self.model, role, 'after', ('old', 'previous'))
            inspect.assert_called_once_with('aether', role)
            for before in (('old', 'new'), ('another', 'previous')):
                with self.assertRaises(ValueError):
                    dep.check_container(self.model, role, 'after', before)
            info['State']['Status'] = 'exited'
            with self.assertRaises(ValueError):
                dep.check_container(self.model, role, 'after', ('old', 'previous'))
