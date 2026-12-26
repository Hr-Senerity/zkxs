"""Run from the checkout with python3 -B -m unittest scripts.tests.test_vehicle_selection."""
from pathlib import Path
from tempfile import TemporaryDirectory
import importlib.util
import os
import runpy
import shutil
import subprocess
import sys
import unittest
import xml.etree.ElementTree as ET
from unittest.mock import patch

import yaml

from scripts.vehicle_config import (
    business_parameters, camera_parameters, lidar_address, source_hardware, validate, vehicle_package,
)

ROOT = Path(__file__).resolve().parents[2]
ROLES = ('robot_core', 'vision')
CONFIG = 'robot_core/config/function/business.yaml'


class SelectionTest(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.services = {role: {
            'environment': {'AETHER_VEHICLE_TYPE': 'track', 'AETHER_VEHICLE_ID': 'sample',
                            'AETHER_LIDAR_HOST_INTERFACE': 'enP8p1s0'},
            'volumes': [{'source': str(self.root), 'target': '/workspace/aether'}],
        } for role in ROLES}
        for directory in ('model/vehicle/track_sensor_kit', 'model/launch', 'model/common/aether_device_launch', 'model/vision/aether_vision_control/config'):
            shutil.copytree(ROOT / directory, self.root / directory)
        for item in ['model/drivers/rslidar_sdk/package.xml', 'docker/vehicle-package.sh', 'docker/run-launch.sh', 'scripts/vehicle_config.py',
                     *(f'docker/{role}/colcon-defaults.yaml' for role in ROLES)]:
            path = self.root / item
            path.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / item, path)
        for name in ('track_sdk', 'orbbec_drive', 'rslidar_sdk'):
            path = f'model/drivers/{name}/launch'
            shutil.copytree(ROOT / path, self.root / path)
        launch = self.root / 'model/launch'
        self.track = launch / 'track_launch'
        self.mini = launch / 'ranger_mini_launch'
        for directory in ('model/vehicle/ranger_mini_sensor_kit', 'model/drivers/ranger_mini_sdk/launch'):
            shutil.copytree(ROOT / directory, self.root / directory)

    def test_mini(self):
        for role in self.services.values():
            role['environment']['AETHER_VEHICLE_TYPE'] = 'ranger_mini'
        core = self.services['robot_core']
        core['network_mode'] = 'host'
        mini = self.mini
        with patch('scripts.vehicle_config.check_can') as can:
            validate(self.services, check_host=True)
            can.assert_called_once_with('can1', False)
        hw = source_hardware(self.root, mini, core['environment'])
        self.assertEqual(hw['drive']['chassis_type'], '4WD')
        self.assertNotIn('model_code', hw['drive'])
        self.assertEqual(hw['identity']['vehicle_type'], 'ranger_mini')
        self.assertEqual(hw['drive']['package'], 'ranger_mini_sdk')
        self.assertEqual(hw['drive']['control_modes'], ['steering', 'pivot'])
        business = business_parameters(mini / CONFIG, hw)
        limits = business['velocity_arbiter']
        self.assertEqual(limits, {'command_timeout_ms': 200, 'max_future_ms': 25})
        original = (mini / CONFIG).read_text()
        for key in limits:
            (mini / CONFIG).write_text(original.replace(f'{key}: {limits[key]}', f'{key}: {limits[key]+1}'))
            with self.assertRaisesRegex(ValueError, '225 ms'):
                validate(self.services)
        (mini / CONFIG).write_text(original)
        gateway = business['vehicle_gateway']
        self.assertTrue(gateway['enable_cloud_preview'])
        self.assertFalse(gateway['enable_nv12_preview'] or gateway['enable_depth_preview'] or hw['vision_mount'])
        track = yaml.safe_load((self.track / CONFIG).read_text())
        profile = yaml.safe_load((mini / CONFIG).read_text())
        for section in ('shared', 'task_executor', 'vehicle_gateway'):
            self.assertEqual(profile[section], track[section])
            self.assertTrue(all(flag is True for flag in profile[section].values()))
        for vehicle in (mini, self.track):
            caps = yaml.safe_load((vehicle / 'vision/config/capabilities.yaml').read_text())
            self.assertEqual(caps['vision']['allowed_features'], [1, 2])
        self.assertFalse(hw['drive']['enable_tx'])
        self.assertFalse(hw['mounts']['camera_mount'])
        self.assertFalse(any(hw['media'][k] for k in ('color', 'depth', 'aligned', 'hevc')))
        devices = yaml.safe_load((mini / 'robot_core/config/startup.yaml').read_text())['devices']
        self.assertEqual(devices['orbbec']['startup'], 'disabled')
        camera = yaml.safe_load((mini / 'robot_core/config/devices/orbbec.yaml').read_text())
        for key in ('enable_color', 'enable_depth', 'publish_tf'):
            self.assertIs(camera['/camera/camera']['ros__parameters'][key], False)
        config = mini / 'robot_core/config'
        nav = yaml.safe_load((config / 'function/nav2.yaml').read_text())
        ctl = nav['controller_server']['ros__parameters']
        self.assertEqual(ctl['FollowPath']['plugin'], 'aether_dwb_hot::HotDwbLocalPlanner')
        for name in ('local_costmap', 'global_costmap'):
            cost = nav[name][name]['ros__parameters']
            for key in ('behavior_server', 'controller_server'):
                params = nav[key]['ros__parameters']
                self.assertEqual(params['guard_footprint'], cost['footprint'])
                self.assertEqual(params['guard_padding'], cost['footprint_padding'])
        path = config / 'devices/ranger_mini_sdk.yaml'
        profile = yaml.safe_load(path.read_text())
        current = profile['ranger_mini_sdk']['ros__parameters']
        for key, invalid in [('enable_tx', True), ('can_interface', 'wlan0'), ('replay_file', '/tmp/replay'),
                             ('chassis_type', 'diff_t'), ('control_modes', ['bad']), ('use_sim_time', True),
                             ('model_code', 0x5A4B0004)]:
            with self.subTest(key=key), self.assertRaises(ValueError):
                path.write_text(yaml.safe_dump({'ranger_mini_sdk': dict(
                    ros__parameters={**current, key: invalid})}))
                validate(self.services)
        # Deployment does not prescribe a per-model order or set of modes.
        for modes in (['pivot', 'steering'], ['steering']):
            path.write_text(yaml.safe_dump({'ranger_mini_sdk': dict(
                ros__parameters={**current, 'control_modes': modes})}))
            validate(self.services)
        path.write_text(yaml.safe_dump(profile))
        for flag in ('vehicle_verified', 'safety_verified', 'calibration_verified', 'enable_tx'):
            self.assertIs(current[flag], False)
        approved = dict(current, enable_tx=True, vehicle_verified=True, calibration_verified=True,
                        safety_verified=True)
        for flag in ('vehicle_verified', 'safety_verified', 'calibration_verified'):
            incomplete = dict(approved, **{flag: False})
            path.write_text(yaml.safe_dump({'ranger_mini_sdk': {'ros__parameters': incomplete}}))
            with self.subTest(missing=flag), self.assertRaises(ValueError):
                validate(self.services)
        path.write_text(yaml.safe_dump({'ranger_mini_sdk': {'ros__parameters': approved}}))
        with patch('scripts.vehicle_config.check_can') as can:
            validate(self.services, check_host=True)
            can.assert_called_once_with('can1', True)
        path.write_text(yaml.safe_dump(profile))
        startup = config / 'startup.yaml'
        original = startup.read_text()
        startup.write_text(original.replace('disabled', 'manual'))
        with self.assertRaises(ValueError):
            validate(self.services)
        startup.write_text(original)
        with self.assertRaises(ValueError):
            source_hardware(self.root, mini, {**core['environment'], 'AETHER_IMU_MODEL': 'livox_mid360s',
                                              'AETHER_LIDAR_MODEL': 'livox_mid360s'})

    def test_mini_diagnostic_config(self):
        from scripts.vehicle_config import check_mini_readonly
        path = self.mini / 'robot_core/config/devices/ranger_mini_sdk.yaml'
        profile = yaml.safe_load(path.read_text())
        params = profile['ranger_mini_sdk']['ros__parameters']
        with patch('scripts.vehicle_config.check_can') as can:
            check_mini_readonly(path)
            can.assert_called_once_with('can1', tx=False)
            can.reset_mock()
            for change in (
                    dict(enable_tx=True, vehicle_verified=True, safety_verified=True, calibration_verified=True),
                    dict(body_estop_only=False), dict(can_interface='wlan0'), dict(control_modes=['pivot', 'pivot']),
                    dict(chassis_type='diff_t'), dict(model_code=0x5A4B0004), dict(replay_file='/tmp/trace')):
                path.write_text(yaml.safe_dump({'ranger_mini_sdk': {'ros__parameters': {**params, **change}}}))
                with self.subTest(change=change), self.assertRaises(ValueError):
                    check_mini_readonly(path)
            path.write_text(yaml.safe_dump({**profile, '/**': {'ros__parameters': {'enable_tx': True}}}))
            with self.assertRaises(ValueError):
                check_mini_readonly(path)
            can.assert_not_called()

    @unittest.skipUnless(os.getenv('ROS_DISTRO') == 'jazzy', 'needs Jazzy launch_ros')
    def test_mini_diagnostic_launch(self):
        from launch import LaunchContext
        from launch_ros.utilities import evaluate_parameters
        launch = self.mini / 'robot_core/launch'
        devices = self.mini / 'robot_core/config/devices'
        cfg = devices / 'ranger_mini_sdk.yaml'
        shutil.copyfile(self.root / 'scripts/vehicle_config.py', self.mini / 'vehicle_config.py')
        with patch.object(sys, 'path', [str(ROOT / 'model/common/aether_device_launch'), *sys.path]):
            debug = runpy.run_path(str(launch / 'ranger_mini_debug.launch.py'))['validate_source']
            pair = runpy.run_path(str(launch / 'ranger_mini_paired_readonly.launch.py'))['pair']
        ctx = LaunchContext()
        ctx.launch_configurations.update(source='listen', replay_file='', config=str(cfg))
        loader = runpy.run_path
        calls = []

        def with_can_probe(path):
            env = loader(path)
            env['check_mini_readonly'].__globals__['check_can'] = lambda name, tx: calls.append((name, tx))
            return env

        with patch.dict(debug.__globals__, get_package_share_path=lambda _: self.mini), \
                patch.dict(pair.__globals__, get_package_share_path=lambda _: self.mini, claim=lambda *_: []), \
                patch('subprocess.check_output', side_effect=AssertionError('unexpected CAN probe')), \
                patch('runpy.run_path', side_effect=with_can_probe):
            self.assertEqual(debug(ctx), [])
            arbiter, driver = pair(ctx)
            self.assertEqual(calls, [('can1', False), ('can1', False)])
            params = evaluate_parameters(ctx, driver._Node__parameters)
            self.assertEqual(Path(params[0]), cfg)
            self.assertIs(params[1]['enable_tx'], False)
            self.assertEqual(Path(evaluate_parameters(ctx, arbiter._Node__parameters)[0]),
                             devices / 'ranger_mini_arbiter.yaml')
            raw = yaml.safe_load(cfg.read_text())
            raw['ranger_mini_sdk']['ros__parameters'].update(
                enable_tx=True, vehicle_verified=True, safety_verified=True, calibration_verified=True)
            cfg.write_text(yaml.safe_dump(raw))
            for action in (debug, pair):
                with self.assertRaisesRegex(ValueError, 'read-only'):
                    action(ctx)
            self.assertEqual(len(calls), 2)

    def test_mini_can_read_only(self):
        from scripts.vehicle_config import check_can
        base = self.root / 'net'
        device = base / 'can1/device'
        device.mkdir(parents=True)
        (device / 'driver').symlink_to(self.root / 'gs_usb')
        (device.parent / 'idVendor').write_text('1d50')
        (device.parent / 'idProduct').write_text('606f')
        text = '3: can1: <NOARP,UP,LOWER_UP> mtu 16\n can <LISTEN-ONLY> state ERROR-ACTIVE bitrate 500000'
        with patch('subprocess.check_output', return_value=text) as inspect, patch('socket.socket') as sock:
            check_can('can1', root=base)
            probe = sock.return_value.__enter__.return_value
            probe.bind.assert_called_once_with(('can1',))
            probe.send.assert_not_called()
            probe.sendto.assert_not_called()
            with self.assertRaises(ValueError):
                check_can('can1', True, base)
            with self.assertRaises(ValueError):
                check_can('can0', root=base)
            for old, change in [('500000', '250000'), ('LISTEN-ONLY', 'LISTEN-ONLY,LOOPBACK'),
                                ('ERROR-ACTIVE', 'BUS-OFF'), ('UP,', '')]:
                inspect.return_value = text.replace(old, change)
                with self.assertRaises(ValueError):
                    check_can('can1', root=base)
            (device.parent / 'idProduct').write_text('0000')
            with self.assertRaises(ValueError):
                check_can('can1', root=base)

    def test_track_navigation_profile(self):
        folder = self.track / 'robot_core/config/function'
        raw = (folder / 'nav2.yaml').read_text()
        key = 'footprint_padding: &track_padding '
        prefix, rest = raw.split(key, 1)
        alternate = prefix + key + '0.042\n' + rest.split('\n', 1)[1]
        for config in (raw, alternate):
            # Exercise the same expansion as RewrittenYaml before passing params to ROS.
            params = yaml.safe_load(yaml.safe_dump(yaml.safe_load(config)))
            local = params['local_costmap']['local_costmap']['ros__parameters']
            global_map = params['global_costmap']['global_costmap']['ros__parameters']
            self.assertEqual(local['footprint'], global_map['footprint'])
            self.assertEqual(local['footprint_padding'], global_map['footprint_padding'])
            for name in ('controller_server', 'behavior_server'):
                self.assertEqual(params[name]['ros__parameters']['guard_footprint'], local['footprint'])
                self.assertEqual(params[name]['ros__parameters']['guard_padding'], local['footprint_padding'])
        self.assertEqual(local['footprint_padding'], 0.042)
        controller = params['controller_server']['ros__parameters']
        self.assertEqual(controller['FollowPath']['plugin'], 'aether_mppi_planner::TrackMppi')
        self.assertEqual(controller['FollowPath']['obstacle_resume_scan_topic'], '/lidar/points_filtered')
        self.assertEqual(local['obstacle_layer']['lidar']['topic'], '/lidar/points_filtered')
        self.assertEqual(controller['ArcRetreat']['vx_min'], -0.12)
        self.assertTrue(controller['ArcRetreat']['require_low_ray_coverage'])
        self.assertFalse(controller['ArcRetreat']['closed_site_recent_track'])

    def test_airy_requires_dedicated_interface(self):
        env = self.services['robot_core']['environment']
        del env['AETHER_LIDAR_HOST_INTERFACE']
        for legacy in (False, True):
            if legacy:
                env['AETHER_AIRY_HOST_INTERFACE'] = 'enP8p1s0'
            with self.subTest(legacy=legacy), self.assertRaisesRegex(ValueError, 'AETHER_LIDAR_HOST_INTERFACE'):
                validate(self.services)

    def test_lidar_pair_and_network(self):
        core = self.services['robot_core']
        env = core['environment']
        path = self.root / 'model/drivers/livox_sdk/package.xml'
        path.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(ROOT / 'model/drivers/livox_sdk/package.xml', path)
        self.assertEqual(yaml.safe_load((ROOT / 'model/drivers/livox_sdk/config/mid360s.yaml').read_text()),
                         yaml.safe_load((self.track / 'robot_core/config/devices/mid360s.yaml').read_text()))
        env['AETHER_LIDAR_MODEL'] = 'livox_mid360s'
        with self.assertRaisesRegex(ValueError, 'incompatible'):
            validate(self.services)
        for service in self.services.values():
            service['environment'].update(AETHER_LIDAR_MODEL='livox_mid360s', AETHER_IMU_MODEL='livox_mid360s')
        env['AETHER_LIDAR_HOST_INTERFACE'] = ''
        with self.assertRaisesRegex(ValueError, 'AETHER_LIDAR_HOST_INTERFACE'):
            validate(self.services)
        env['AETHER_LIDAR_HOST_INTERFACE'] = 'enP8p1s0'
        validate(self.services)
        self.assertEqual(str(lidar_address(core)), '192.168.1.50/24')
        hw = source_hardware(self.root, self.track, env)
        self.assertEqual(hw['imu']['rotation_xyzw'], [0., 0., 0., 1.])
        self.assertEqual(hw['lidar']['diagnostic_id'], 'livox_mid360s')
        device = self.track / 'robot_core/config/devices/mid360s.yaml'
        original = device.read_text()
        for token in ('192.168.1.50/24', 'host_ip: 192.168.1.50', '56000', '56301', 'lidar_link'):
            device.write_text(original.replace(token, token + '1'))
            with self.assertRaises(ValueError):
                validate(self.services)
        device.write_text(original)
        for service in self.services.values():
            service['environment'].update(AETHER_LIDAR_MODEL='rs_airy', AETHER_IMU_MODEL='rs_airy')
        validate(self.services)
        self.assertEqual(str(lidar_address(core)), '192.168.1.102/24')

    def test_hardware_selection(self):
        legacy = source_hardware(self.root, self.track, {})
        explicit = {'AETHER_' + k.upper(): v for k, v in legacy['identity'].items()}
        self.assertEqual(legacy, source_hardware(self.root, self.track, explicit))
        self.assertEqual(str(lidar_address(self.services['robot_core'])), '192.168.1.102/24')
        for key in explicit:
            for bad in ('', '../unknown', 'not_registered'):
                with self.subTest(key=key, bad=bad), self.assertRaisesRegex(ValueError, key):
                    source_hardware(self.root, self.track, {key: bad})
        table = self.root / 'model/common/aether_device_launch/config/hardware.yaml'
        data = yaml.safe_load(table.read_text())
        platform = data['compute']['orin_nx']
        data['compute']['test_nx'] = dict(platform, allowed_features=[2])
        data['profiles']['track']['compatible']['compute'].append('test_nx')
        table.write_text(yaml.safe_dump(data))
        self.services['vision']['environment']['AETHER_COMPUTE_MODEL'] = 'test_nx'
        with self.assertRaisesRegex(ValueError, 'COMPUTE_MODEL mismatch'):
            validate(self.services)
        self.services['robot_core']['environment']['AETHER_COMPUTE_MODEL'] = 'test_nx'
        validate(self.services)
        for bad in (None, [True], [0], [2147483648]):
            platform['allowed_features'] = bad
            table.write_text(yaml.safe_dump(data))
            with self.assertRaisesRegex(ValueError, 'allowed_features'):
                source_hardware(self.root, self.track, {})
        platform.update(allowed_features=[], inputs=['raw'])
        table.write_text(yaml.safe_dump(data))
        with self.assertRaisesRegex(ValueError, 'inputs'):
            source_hardware(self.root, self.track, {})
        data['imu']['rs_airy']['integrated_in'] = 'other'
        table.write_text(yaml.safe_dump(data))
        with self.assertRaisesRegex(ValueError, 'IMU_MODEL'):
            source_hardware(self.root, self.track, {})

    def test_selected_sources(self):
        config = self.track / 'robot_core/config'
        for path, token in [
                (config / 'function/mola.yaml', '/lidar/imu'),
                (config / 'function/date_adapter.yaml', '/lidar/points_filtered'),
                (config / 'devices/airy.yaml', 'ts_first_point: true'),
                (self.root / 'model/vehicle/track_sensor_kit/urdf/track_sensor_kit.urdf.xacro', 'camera_link')]:
            old = path.read_text()
            path.write_text(old.replace(token, 'ts_first_point: false' if 'true' in token else 'other'))
            with self.subTest(token=token), self.assertRaises(ValueError):
                validate(self.services)
            path.write_text(old)

    def test_sensor_mount_selection(self):
        kit = self.root / 'model/vehicle/track_sensor_kit'
        path = kit / 'urdf/track_sensor_kit.urdf.xacro'
        source = path.read_text()
        for before, after in (
                ('lidar_rs_airy', 'lidar_missing'),
                ('lidar_livox_mid360s', 'lidar_rs_airy'),
                ('camera_orbbec_gemini_345lg', 'camera_missing'),
                ('lidar_$(arg lidar_model)', 'lidar_rs_airy'),
                ('<origin ', '<origin xyz="0 0 0" rpy="0 0 0"/><origin '),
                ('<origin ', '<missing '),
                ('xyz="', 'xyz="nan 0 0" old="'),
                ('rpy="', 'rpy="inf 0 0" old="')):
            with self.subTest(before=before, after=after):
                path.write_text(source.replace(before, after, 1))
                with self.assertRaises(ValueError):
                    validate(self.services)

        start = source.index('<xacro:macro name="camera_orbbec_gemini_345lg"')
        end = source.index('</xacro:macro>', start) + len('</xacro:macro>')
        late = source[:start] + source[end:]
        path.write_text(late.replace('</robot>', source[start:end] + '</robot>'))
        with self.assertRaisesRegex(ValueError, 'before its joint'):
            validate(self.services)

    @unittest.skipUnless(os.getenv('ROS_DISTRO') == 'jazzy' and importlib.util.find_spec('xacro'),
                         'needs Jazzy launch_ros and xacro')
    def test_sensor_mount_expansion(self):
        kit = self.root / 'model/vehicle/track_sensor_kit'
        path = kit / 'urdf/track_sensor_kit.urdf.xacro'
        with patch.object(sys, 'path', [str(self.root / 'model/common/aether_device_launch'), *sys.path]):
            render = runpy.run_path(str(kit / 'launch/track_sensor_kit.launch.py'))['render']
        frames = ['lidar_link', 'imu_link', 'camera_link']

        def mounts(lidar, camera='orbbec_gemini_345lg'):
            models = dict(lidar_model=lidar, camera_model=camera)
            robot = ET.fromstring(render(path, models, frames))
            return {j.find('child').get('link'): j.find('origin').attrib for j in robot.findall('joint')}

        airy = mounts('rs_airy')
        mid = mounts('livox_mid360s')
        self.assertEqual(set(airy), set(frames))
        self.assertEqual(mounts('rs_airy', 'orbbec_gemini_336l'), airy)
        self.assertEqual(mounts('livox_mid360s', 'orbbec_gemini_336l'), mid)
        # Change only one origin in the fixture. Do not constrain future field calibration.
        source = path.read_text()
        macro = '<xacro:macro name="lidar_livox_mid360s">'
        head, tail = source.split(macro)
        sample = '0.123 0.234 0.345'
        original_xyz = mid['lidar_link']['xyz']
        path.write_text(head + macro + tail.replace(original_xyz, sample, 1))
        self.assertEqual(mounts('rs_airy'), airy)
        mid['lidar_link']['xyz'] = sample
        self.assertEqual(mounts('livox_mid360s'), mid)
        for invalid in ('nan 0 0', '0 0', '0 0 0 0'):
            path.write_text(head + macro + tail.replace(original_xyz, invalid, 1))
            with self.assertRaises(ValueError):
                mounts('livox_mid360s')

    def test_camera_models(self):
        path = self.track / 'robot_core/config/devices/orbbec.yaml'
        debug = ROOT / 'model/drivers/orbbec_drive/config/orbbec.yaml'
        config = yaml.safe_load(path.read_text())
        models = config['camera_models']
        self.assertEqual(source_hardware(self.root, self.track, {})['identity']['camera_model'],
                         'orbbec_gemini_345lg')
        for model, pid, height in [('orbbec_gemini_345lg', 0x0813, 480),
                                   ('orbbec_gemini_336l', 0x0807, 360)]:
            with self.subTest(model=model):
                for svc in self.services.values():
                    svc['environment']['AETHER_CAMERA_MODEL'] = model
                validate(self.services)
                hw = source_hardware(self.root, self.track, {'AETHER_CAMERA_MODEL': model})
                camera = hw['camera']
                self.assertEqual(hw['identity']['camera_model'], model)
                self.assertTrue(hw['media']['aligned'] and hw['media']['hevc'] and hw['vision_mount'])
                for selected in (path, debug):
                    params = camera_parameters(selected, camera, model)
                    self.assertEqual((params['expected_device_pid'], params['depth_width'],
                                      params['depth_height']), (pid, 640, height))
                    self.assertNotIn('camera_models', params)
                    self.assertEqual(params['nv12_pool_slots'], 6)
                    self.assertEqual(params['camera_link_frame_id'], 'camera_link')
                with patch.dict(config['/camera/camera']['ros__parameters'], camera_link_frame_id='wrong_link'):
                    path.write_text(yaml.safe_dump(config))
                    with self.assertRaisesRegex(ValueError, 'mount override'):
                        validate(self.services)
                path.write_text(yaml.safe_dump(config))
                with patch.dict(camera, expected_device_pid=0), self.assertRaisesRegex(ValueError, 'pid'):
                    camera_parameters(path, camera, model)
                other_height = 360 if height == 480 else 480
                with patch.dict(models[model], depth_height=other_height):
                    path.write_text(yaml.safe_dump(config))
                    with self.assertRaisesRegex(ValueError, 'HW D2C'):
                        validate(self.services)
                with patch.dict(models, {}, clear=True):
                    path.write_text(yaml.safe_dump(config))
                    with self.assertRaisesRegex(ValueError, 'camera_models'):
                        validate(self.services)
                # The previous single-model debug file still works with its matching HW size.
                flat = dict(config['/camera/camera']['ros__parameters'], depth_width=640, depth_height=height)
                if model == 'orbbec_gemini_336l':
                    with patch.dict(config['/camera/camera']['ros__parameters'], enable_nv12_pool=False):
                        path.write_text(yaml.safe_dump(config))
                        with self.assertRaisesRegex(ValueError, 'requires NV12 grid validation'):
                            validate(self.services)
                    with patch.dict(flat, enable_nv12_pool=False):
                        path.write_text(yaml.safe_dump({'/camera/camera': {'ros__parameters': flat}}))
                        with self.assertRaisesRegex(ValueError, 'requires NV12 grid validation'):
                            camera_parameters(path, camera, model, require_models=False)
                        flat['align_mode'] = 'SW'
                        path.write_text(yaml.safe_dump({'/camera/camera': {'ros__parameters': flat}}))
                        self.assertFalse(camera_parameters(path, camera, model, require_models=False)['enable_nv12_pool'])
                for size in (height, other_height):
                    flat['depth_height'] = size
                    path.write_text(yaml.safe_dump({'/camera/camera': {'ros__parameters': flat}}))
                    if size == height:
                        resolved = camera_parameters(path, camera, model, require_models=False)
                        self.assertEqual(resolved, dict(flat, expected_device_pid=pid, camera_link_frame_id='camera_link'))
                    else:
                        with self.assertRaisesRegex(ValueError, 'HW D2C'):
                            camera_parameters(path, camera, model, require_models=False)
                path.write_text(yaml.safe_dump(config))
        with self.assertRaisesRegex(ValueError, 'Incompatible camera'):
            source_hardware(self.root, self.mini, dict(AETHER_VEHICLE_TYPE='ranger_mini',
                                                       AETHER_CAMERA_MODEL='orbbec_gemini_336l'))

    def test_media_selection(self):
        config = self.track / 'robot_core/config'
        startup = config / 'startup.yaml'
        data = yaml.safe_load(startup.read_text())
        for device, modes in [('orbbec', (False, False, True)), ('lidar', (True, True, False))]:
            data['devices'][device]['startup'] = 'disabled'
            startup.write_text(yaml.safe_dump(data))
            validate(self.services)
            gateway = business_parameters(self.track / CONFIG)['vehicle_gateway']
            self.assertEqual(tuple(gateway['enable_' + k + '_preview'] for k in ('nv12', 'depth', 'cloud')), modes)
            data['devices'][device]['startup'] = 'manual'
        startup.write_text(yaml.safe_dump(data))
        camera = config / 'devices/orbbec.yaml'
        values = yaml.safe_load(camera.read_text())
        opts = values['/camera/camera']['ros__parameters']
        opts.update(color_format='MJPG', enable_nv12_pool=False)
        camera.write_text(yaml.safe_dump(values))
        with self.assertRaisesRegex(ValueError, 'SW alignment'):
            validate(self.services)
        opts.update(align_mode='SW')
        camera.write_text(yaml.safe_dump(values))
        media = source_hardware(self.root, self.track, {})['media']
        self.assertEqual(media['inputs'], ['mjpg', 'raw'])
        self.assertEqual(media['default'], 'raw')
        self.assertTrue(media['aligned'])

    def test_shared_compute_backend(self):
        from scripts import compute_backend, jetson_vic
        table = self.root / 'model/common/aether_device_launch/config/hardware.yaml'
        data = yaml.safe_load(table.read_text())
        data['compute']['board_b'] = dict(data['compute']['orin_nx'], allowed_features=[2])
        data['profiles']['track']['compatible']['compute'].append('board_b')
        table.write_text(yaml.safe_dump(data))
        for role, service in self.services.items():
            service.update(runtime='runc' if role == 'robot_core' else 'nvidia',
                           platform='linux/arm64', image='example/custom:arm64')
            service['environment'].update(AETHER_COMPUTE_MODEL='board_b', AETHER_LIDAR_MODEL='rs_airy',
                                          AETHER_IMU_MODEL='rs_airy', AETHER_CAMERA_MODEL='orbbec_gemini_345lg')
        core, vision = (self.services[role] for role in ROLES)
        vision['environment'].update(NVIDIA_VISIBLE_DEVICES='all', NVIDIA_DRIVER_CAPABILITIES='compute,utility')
        hw, backend = compute_backend.resolve(self.services)
        self.assertIs(backend, jetson_vic)
        self.assertTrue(backend.required(core))
        self.assertTrue(hw['compute']['hevc'])
        self.assertEqual(hw['compute']['allowed_features'], [2])
        self.assertEqual(hw['backend']['conversion'], 'vic')
        self.assertEqual(hw['backend']['encoder'], 'nvenc')
        with patch.dict(vision['environment'], AETHER_COMPUTE_MODEL='orin_nx'):
            with self.assertRaisesRegex(ValueError, 'COMPUTE_MODEL mismatch'):
                compute_backend.resolve(self.services)
        for service, key, value in ((vision, 'runtime', 'runc'), (core, 'platform', 'linux/amd64'),
                                    (core, 'image', ''), (core, 'runtime', 'nvidia'),
                                    (core, 'privileged', True), (vision['environment'], 'NVIDIA_VISIBLE_DEVICES', 'none')):
            with patch.dict(service, {key: value}), self.assertRaises(ValueError):
                compute_backend.resolve(self.services)
        with patch.dict(core['environment'], AETHER_VEHICLE_TYPE='ranger_mini'):
            with self.assertRaisesRegex(ValueError, 'Incompatible compute'):
                backend.required(core)
        for service in self.services.values():
            service['environment'].update(AETHER_VEHICLE_TYPE='ranger_mini', AETHER_COMPUTE_MODEL='orin_nx')
        mini, backend = compute_backend.resolve(self.services)
        self.assertFalse(mini['media']['pool_enabled'])
        self.assertFalse(backend.required(core))

    def test_backend_build_requirements(self):
        from scripts import compute_backend as backend
        with patch.object(Path, 'cwd', return_value=self.root), patch.dict(os.environ, {}, clear=True):
            with self.assertRaisesRegex(ValueError, 'requirements differ'):
                backend.main('build', 'off')
            for name in ('aether_nv12_frame', 'orbbec_camera'):
                path = self.root / name / 'CMakeCache.txt'
                path.parent.mkdir()
                path.write_text('USE_NV_VIC:BOOL=ON')
            backend.main('verify', str(self.root))
            path.write_text('USE_NV_VIC:BOOL=OFF')
            with self.assertRaisesRegex(ValueError, 'orbbec_camera'):
                backend.main('verify', str(self.root))
            with patch.dict(os.environ, AETHER_VEHICLE_TYPE='ranger_mini'):
                with self.assertRaisesRegex(ValueError, 'requirements differ'):
                    backend.main('build', 'on')

    def test_compute_no_backend_override(self):
        table = self.root / 'model/common/aether_device_launch/config/hardware.yaml'
        data = yaml.safe_load(table.read_text())
        for scope, key, value in (
                ('board', 'backend', '../other'), ('board', 'hevc', False),
                ('board', 'inputs', ['raw', 'raw']), ('board', 'allowed_features', [1, 1]),
                ('backend', 'command', 'noop'), ('backend', 'platform', 'linux/amd64'),
                ('backend', 'conversion', 'unknown'), ('backend', 'encoder', True),
                ('backend', 'runtimes', {'robot_core': 'runc', 'vision': 'runc'})):
            target = data['compute']['orin_nx'] if scope == 'board' else data['backends']['jetson_r36']
            with self.subTest(key=key), patch.dict(target, {key: value}):
                table.write_text(yaml.safe_dump(data))
                with self.assertRaises(ValueError):
                    source_hardware(self.root, self.track, {})

    def test_nv12_profile_and_mounts(self):
        from scripts.jetson_vic import required
        for role, service in self.services.items():
            service['environment']['AETHER_COMPUTE_MODEL'] = 'orin_nx'
            service['user'] = '1000:1000'
            service['volumes'].append(dict(type='bind', source='/run/aether-camera',
                                           target='/run/aether-camera', read_only=role == 'vision'))
        core = self.services['robot_core']
        validate(self.services, check_host=True)
        self.assertTrue(required(core))
        with patch.dict(core['environment'], AETHER_COMPUTE_MODEL='unsupported_board'):
            with self.assertRaisesRegex(ValueError, 'COMPUTE_MODEL'):
                required(core)
        with patch.dict(core['environment'], AETHER_VEHICLE_TYPE='ranger_mini'):
            self.assertFalse(required(core))
        with patch.dict(self.services['vision']['volumes'][-1], source='/tmp/wrong'):
            with self.assertRaisesRegex(ValueError, 'nv12_socket'):
                validate(self.services, check_host=True)
        camera = self.track / 'robot_core/config/devices/orbbec.yaml'
        values = yaml.safe_load(camera.read_text())
        opts = values['/camera/camera']['ros__parameters']
        for key, value in [('align_mode', 'SW'), ('enable_color_decimation_filter', True),
                           ('nv12_pool_slots', 7), ('nv12_pool_slots', 6.0),
                           ('nv12_socket', '/tmp/camera.sock'), ('nv12_socket', '/run/aether-camera/../sock')]:
            with self.subTest(key=key, value=value), patch.dict(opts, {key: value}):
                camera.write_text(yaml.safe_dump(values))
                with self.assertRaisesRegex(ValueError, 'orbbec.yaml.*' + key):
                    validate(self.services, check_host=True)
        opts.update(nv12_pool_slots=8)
        camera.write_text(yaml.safe_dump(values))
        validate(self.services, check_host=True)
        opts.update(enable_nv12_pool=False, color_format='MJPG', align_mode='SW')
        camera.write_text(yaml.safe_dump(values))
        validate(self.services, check_host=True)
        self.assertFalse(required(core))

    def test_duplicate_mapping(self):
        path = self.root / 'model/launch/aether_vehicle_selection/package.xml'
        path.write_text(path.read_text().replace("== 'ranger_mini'", "== 'track'"))
        with self.assertRaisesRegex(ValueError, 'duplicate vehicle entry track'):
            validate(self.services)

    def test_chassis_registry(self):
        path = self.root / 'model/common/aether_device_launch/config/hardware.yaml'
        table = yaml.safe_load(path.read_text())
        self.assertNotIn('chassis_types', table)
        self.assertNotIn('model_code', table['profiles']['ranger_mini']['drive'])
        drive = source_hardware(self.root, self.track, {})['drive']
        self.assertEqual(drive['chassis_type'], 'diff_t')
        self.assertEqual(drive['model_code'], 0x5A4B0001)
        table['profiles']['track']['drive']['chassis_type'] = 'ACK'
        path.write_text(yaml.safe_dump(table))
        with self.assertRaisesRegex(ValueError, 'track_sdk requires diff_t'):
            validate(self.services)

    def test_serial_model_is_independent_of_kinematics(self):
        path = self.root / 'model/common/aether_device_launch/config/hardware.yaml'
        original = path.read_text()
        for code in (None, True, 0, 0x5A4B0006, 0x5A4B0003):
            table = yaml.safe_load(original)
            table['profiles']['track']['drive']['model_code'] = code
            path.write_text(yaml.safe_dump(table))
            with self.subTest(code=code), self.assertRaisesRegex(ValueError, 'model_code'):
                source_hardware(self.root, self.track, {})
        table = yaml.safe_load(original)
        table['chassis_types'] = {'diff_t': {'model_code': 0x5A4B0001}}
        path.write_text(yaml.safe_dump(table))
        with self.assertRaisesRegex(ValueError, 'model_code'):
            source_hardware(self.root, self.track, {})

    def test_independent_sdk_and_chassis_entry(self):
        path = self.root / 'model/common/aether_device_launch/config/hardware.yaml'
        original = path.read_text()
        for name, entry, other in [('track', 'track_drive', 'ranger_mini'),
                                   ('ranger_mini', 'ranger_mini', 'track_drive')]:
            core = self.root / 'model/launch' / (name + '_launch') / 'robot_core'
            startup = core / 'config/startup.yaml'
            expected = startup.read_text()
            env = {'AETHER_VEHICLE_TYPE': name}
            self.assertEqual(source_hardware(self.root, core.parent, env)['drive']['entry'], entry)
            self.assertEqual(yaml.safe_load(expected)['devices'][entry]['startup'], 'manual')
            self.assertTrue((core / 'launch/devices' / (entry + '.launch.py')).is_file())
            for wrong in (other, 'chassis_drive'):
                self.assertFalse((core / 'launch/devices' / (wrong + '.launch.py')).exists())
                startup.write_text(expected.replace(entry + ':', wrong + ':'))
                with self.assertRaisesRegex(ValueError, 'expected devices'):
                    source_hardware(self.root, core.parent, env)
            startup.write_text(expected)
        for key in ('package', 'launch', 'config'):
            table = yaml.safe_load(original)
            table['profiles']['track']['drive'][key] = table['profiles']['ranger_mini']['drive'][key]
            path.write_text(yaml.safe_dump(table))
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, 'track_sdk'):
                source_hardware(self.root, self.track, {})
        for reserved in ('diff2', 'diff4', 's4wd', 'ack', 'omni'):
            with self.subTest(reserved=reserved), self.assertRaises(ValueError):
                vehicle_package(self.root, reserved)

    def test_track_capabilities(self):
        path = self.track / 'robot_core/config/devices/track_sdk.yaml'
        data = yaml.safe_load(path.read_text())
        params = data['track_sdk']['ros__parameters']
        validate(self.services)
        self.assertEqual(params['model_code'], 0x5A4B0001)
        self.assertEqual(params['control_modes'], ['steering'])
        params['model_code'] = 0x5A4B0002
        path.write_text(yaml.safe_dump(data))
        with self.assertRaisesRegex(ValueError, 'model_code'):
            validate(self.services)
        params['model_code'] = 0x5A4B0001
        for kind, modes in [('diff_t', value) for value in (
                None, [], True, 'steering', ['unknown'], ['steering', 'bogus'],
                ['steering', 'steering'], ['steering', {}]
        )] + [(x, ['steering']) for x in ('diff_f', 'ACK', '4WD', 'omni', None)]:
            params.update(chassis_type=kind, control_modes=modes)
            path.write_text(yaml.safe_dump(data))
            with self.assertRaisesRegex(ValueError, 'control_modes' if kind == 'diff_t' else 'diff_t'):
                validate(self.services)
        # Synthetic configuration only. This does not grant the live driver a new mode.
        params.update(chassis_type='diff_t', control_modes=['steering', 'crab'])
        path.write_text(yaml.safe_dump(data))
        validate(self.services)

    def test_selection(self):
        validate(self.services)
        self.assertTrue((self.track / 'robot_core/config/function/nav2.yaml').is_file())
        self.assertEqual(vehicle_package(self.root, None), 'track_launch')
        for bad in ('', '../track', 'missing', 'ranger_mini_launch'):
            with self.assertRaises(ValueError):
                vehicle_package(self.root, bad)
        self.services['vision']['environment']['AETHER_VEHICLE_TYPE'] = 'ranger_mini'
        with self.assertRaisesRegex(ValueError, 'mismatch'):
            validate(self.services)
        self.services['robot_core']['environment']['AETHER_VEHICLE_TYPE'] = 'ranger_mini'
        validate(self.services)
        self.assertEqual(vehicle_package(self.root, 'ranger_mini'), self.mini.name)
        (self.mini / CONFIG).unlink()
        with self.assertRaisesRegex(FileNotFoundError, 'business.yaml'):
            validate(self.services)
        (self.mini / 'package.xml').unlink()
        with self.assertRaisesRegex(FileNotFoundError, 'ranger_mini_launch'):
            validate(self.services)

    def test_vehicle_id_must_match_package_and_profile(self):
        registry = self.root / 'model/launch/aether_vehicle_selection/package.xml'
        original = registry.read_text()
        for key in ('s4wd', '4WD'):
            with self.subTest(key=key), self.assertRaises(ValueError):
                vehicle_package(self.root, key)
        registry.write_text(original.replace("'ranger_mini'", "'s4wd'"))
        with self.assertRaisesRegex(ValueError, 'requires s4wd_launch'):
            vehicle_package(self.root, 's4wd')
        registry.write_text(original.replace("'ranger_mini'", "'s4wd'").replace('ranger_mini_launch', 's4wd_launch'))
        reserved = self.mini.with_name('s4wd_launch')
        shutil.copytree(self.mini, reserved)
        manifest = reserved / 'package.xml'
        manifest.write_text(manifest.read_text().replace('ranger_mini_launch', 's4wd_launch'))
        with self.assertRaisesRegex(ValueError, 'expected hardware profile s4wd'):
            source_hardware(self.root, reserved, {'AETHER_VEHICLE_TYPE': 's4wd'})
        registry.write_text(original)
        manifest = self.track / 'package.xml'
        manifest.write_text(manifest.read_text().replace('profile="track"', 'profile="ranger_mini"'))
        with self.assertRaisesRegex(ValueError, 'expected hardware profile track'):
            validate(self.services)

    def test_mounts_must_match_vehicle(self):
        path = self.root / 'model/common/aether_device_launch/config/hardware.yaml'
        original = path.read_text()
        for field in ('package', 'launch', 'urdf'):
            table = yaml.safe_load(original)
            table['profiles']['track']['mounts'][field] = table['profiles']['ranger_mini']['mounts'][field]
            path.write_text(yaml.safe_dump(table))
            with self.subTest(field=field), self.assertRaisesRegex(ValueError, 'track_sensor_kit'):
                validate(self.services)

    def test_matching_wrong_model_codes_rejected(self):
        path = self.root / 'model/common/aether_device_launch/config/hardware.yaml'
        cfg = self.track / 'robot_core/config/devices/track_sdk.yaml'
        table = yaml.safe_load(path.read_text())
        sdk = yaml.safe_load(cfg.read_text())
        for wrong in range(0x5A4B0002, 0x5A4B0007):
            table['profiles']['track']['drive']['model_code'] = wrong
            sdk['track_sdk']['ros__parameters']['model_code'] = wrong
            path.write_text(yaml.safe_dump(table))
            cfg.write_text(yaml.safe_dump(sdk))
            with self.subTest(wrong=wrong), self.assertRaisesRegex(ValueError, 'expected 0x5A4B0001'):
                validate(self.services)

    def test_behavior_tree(self):
        for service in self.services.values():
            service['environment']['AETHER_VEHICLE_TYPE'] = 'ranger_mini'
        nav = self.mini / 'robot_core/config/function/nav2.yaml'
        valid = nav.read_text()
        nav.write_text(valid.replace('ranger_mini_launch', 'track_launch'))
        with self.assertRaisesRegex(ValueError, 'default_nav_to_pose_bt_xml'):
            validate(self.services)
        nav.write_text(valid)
        (nav.parent / 'ranger_mini_navigate_to_pose.xml').unlink()
        with self.assertRaisesRegex(ValueError, 'ranger_mini_navigate_to_pose.xml'):
            validate(self.services)

    def test_overrides(self):
        path = self.track / CONFIG
        text = path.read_text()
        groups = business_parameters(path)
        self.assertEqual(groups['velocity_arbiter'], {})
        shared = dict(enable_map_management=True, enable_follow_path=True, enable_fleet_follow=True)
        self.assertEqual(groups['vehicle_gateway'], dict(
            **shared, enable_map_bundle_transfer=True, enable_media_preview=True,
            enable_depth_preview=True, enable_cloud_preview=True,
            enable_nv12_preview=True, nv12_socket='/run/aether-camera/nv12.sock'))
        self.assertEqual(groups['task_executor'], dict(
            **shared, enable_teleop=True, enable_localization_mode_control=True,
            enable_business_process_control=True))
        for replacement in ('', 'enable_media_preview: false'):
            path.write_text(text.replace('enable_media_preview: true', replacement))
            self.assertEqual(business_parameters(path)['vehicle_gateway'], dict(
                **shared, enable_map_bundle_transfer=True, enable_media_preview=False))
        path.write_text(text.replace('enable_media_preview: true', 'enable_media_preview: 1'))
        with self.assertRaisesRegex(ValueError, 'enable_media_preview'):
            business_parameters(path)
        path.write_text(text)
        camera = self.track / 'robot_core/config/devices/orbbec.yaml'
        original = camera.read_text()
        camera.write_text(original.replace('/run/aether-camera/nv12.sock', '/tmp/alt.sock')
                          .replace('enable_nv12_pool: true', 'enable_nv12_pool: false'))
        with patch.dict(os.environ, AETHER_VEHICLE_TYPE='track'):
            actual = business_parameters(path)['vehicle_gateway']
        self.assertEqual(actual, dict(
            **shared, enable_map_bundle_transfer=True, enable_media_preview=True,
            enable_depth_preview=True, enable_cloud_preview=True,
            enable_nv12_preview=False, nv12_socket='/tmp/alt.sock'))
        camera.write_text(original)
        path.write_text(text.replace('enable_follow_path: true', 'enable_follow_path: false')
                        .replace('enable_teleop: true', 'enable_teleop: false')
                        .replace('{}', '{stop_dwell_ms: 175}'))
        changed = business_parameters(path)
        for name in ('vehicle_gateway', 'task_executor'):
            self.assertFalse(changed[name]['enable_follow_path'])
        self.assertFalse(changed['task_executor']['enable_teleop'])
        self.assertNotIn('enable_teleop', changed['vehicle_gateway'])
        self.assertEqual(changed['velocity_arbiter'], {'stop_dwell_ms': 175})
        for source in ('max', 'vision', 'teleop'):
            for axis in ('forward_mps', 'reverse_mps', 'yaw_rad_s'):
                key = source + '_' + axis
                path.write_text(text.replace('{}', '{' + key + ': 0.5}'))
                with self.assertRaisesRegex(ValueError, key):
                    business_parameters(path)
        for bad in ('enable_teleop: 1', 'enable_teleop: "true"', 'enable_follow_path: false',
                    'vehicle_id: vehicle', '', 'enable_teleop: true\\n  enable_teleop: false'):
            path.write_text(text.replace('enable_teleop: true', bad))
            with self.assertRaisesRegex(ValueError, 'business.yaml'):
                validate(self.services)

    @unittest.skipUnless(shutil.which('colcon'), 'needs ROS Jazzy colcon')
    def test_role_build(self):
        self.check_role_build('ranger_mini', self.mini, self.track)

    @unittest.skipUnless(shutil.which('colcon'), 'needs ROS Jazzy colcon')
    def test_default_build(self):
        self.check_role_build('track', self.track, self.mini)

    def check_role_build(self, kind, selected, excluded):
        for role in ROLES:
            self.services[role]['environment']['AETHER_VEHICLE_TYPE'] = kind
            env = dict(os.environ, AETHER_VEHICLE_TYPE=kind,
                       COLCON_DEFAULTS_FILE=str(self.root / 'docker' / role / 'colcon-defaults.yaml'))
            # Use the role's real discovery paths so a missing shared launch dependency fails here.
            subprocess.run(['colcon', 'build',
                            '--packages-up-to', 'aether_vehicle_selection',
                            *([kind + '_sensor_kit'] if role == 'robot_core' else []),
                            '--cmake-args', '-DBUILD_TESTING=OFF'], cwd=self.root, env=env, check=True)
            prefix = self.root / 'install' / role
            self.assertTrue((prefix / 'aether_device_launch/share/aether_device_launch/package.xml').is_file())
            self.assertTrue((prefix / selected.name / 'share' / selected.name / CONFIG).is_file())
            self.assertFalse((prefix / excluded.name).exists())
            output = subprocess.check_output(['bash', '-ec',
                'source docker/vehicle-package.sh; echo "$vehicle_package"'], cwd=self.root, env=env)
            self.assertEqual(output.decode().strip(), selected.name)
        self.install_component_index()
        validate(self.services, installed=True)
        if selected == self.mini:
            core = self.root / 'install/robot_core' / selected.name / 'share' / selected.name / 'robot_core'
            for old in ('launch/rm3_paired_readonly.launch.py', 'config/devices/rm3_arbiter.yaml'):
                stale = core / old
                stale.symlink_to('removed')
                with self.assertRaisesRegex(ValueError, 'obsolete'):
                    validate(self.services, installed=True)
                stale.unlink()
            (core / 'config/devices/ranger_mini_arbiter.yaml').unlink()
            with self.assertRaisesRegex(ValueError, 'ranger_mini_arbiter.yaml'):
                validate(self.services, installed=True)

    @unittest.skipUnless(os.getenv('ROS_DISTRO') == 'jazzy', 'needs Jazzy launch_ros')
    def test_vision_launch(self):
        from launch import LaunchContext
        from launch_ros.utilities import evaluate_parameters, normalize_parameters
        root = self.root / 'model'
        common = root / 'common/aether_device_launch'
        table = common / 'config/hardware.yaml'
        data = yaml.safe_load(table.read_text())
        data['compute']['test_nx'] = dict(data['compute']['orin_nx'], allowed_features=[2])
        data['profiles']['track']['compatible']['compute'].append('test_nx')
        data['profiles']['ranger_mini']['compatible']['compute'].append('test_nx')
        table.write_text(yaml.safe_dump(data))
        for selected, kind, camera in ((self.track, 'track', 'orbbec_gemini_345lg'),
                                       (self.track, 'track', 'orbbec_gemini_336l'),
                                       (self.mini, 'ranger_mini', 'orbbec_gemini_345lg')):
            shutil.copyfile(self.root / 'scripts/vehicle_config.py', selected / 'vehicle_config.py')
            packages = {selected.name: selected, 'aether_vehicle_selection': root / 'launch/aether_vehicle_selection',
                        'aether_device_launch': common, 'aether_vision_control': root / 'vision/aether_vision_control'}
            with patch.object(sys, 'path', [str(common), *sys.path]):
                generate = runpy.run_path(str(selected / 'vision/vision.launch.py'))['generate_launch_description']
            results = []

            def capture(**kwargs):
                ctx = LaunchContext()
                ctx.launch_configurations['color_input'] = 'nv12'
                results.extend(evaluate_parameters(ctx, normalize_parameters(kwargs['parameters'])))
                return kwargs

            with patch.dict(generate.__globals__, Node=capture, get_package_share_directory=packages.__getitem__), \
                    patch('ament_index_python.packages.get_package_share_path', side_effect=packages.__getitem__), \
                    patch.dict(os.environ, AETHER_VEHICLE_TYPE=kind, AETHER_CAMERA_MODEL=camera):
                for platform, ids, expected in [('orin_nx', [1, 2], [1, 2]), ('test_nx', [1, 2], [2]),
                                                ('test_nx', [1], []), ('orin_nx', [1], [1])]:
                    os.environ['AETHER_COMPUTE_MODEL'] = platform
                    (selected / 'vision/config/capabilities.yaml').write_text(f'vision: {{allowed_features: {ids}}}')
                    generate()
                    self.assertEqual(list(results[-1].get('vision.allowed_features', [])),
                                     expected if selected == self.track else [])
                    self.assertIs(results[-1]['use_aligned_depth'], selected == self.track)

    @unittest.skipUnless(os.getenv('ROS_DISTRO') == 'jazzy', 'needs Jazzy launch_ros')
    def test_track_launch(self):
        self.check_launch(self.track)
        self.check_launch(self.track, 'livox_mid360s')
        self.check_launch(self.track, camera='orbbec_gemini_336l')
        self.check_launch(self.track, 'livox_mid360s', camera='orbbec_gemini_336l')
        self.check_launch(self.mini)

    @unittest.skipUnless(os.getenv('ROS_DISTRO') == 'jazzy', 'needs Jazzy launch_ros')
    def test_orbbec_launch(self):
        from types import SimpleNamespace
        from launch import LaunchContext
        from launch.event_handlers import OnProcessExit
        from launch_ros.actions import Node
        from launch_ros.utilities import evaluate_parameters, normalize_parameters
        driver = self.root / 'model/drivers/orbbec_drive'
        shutil.copytree(ROOT / 'model/drivers/orbbec_drive/config', driver / 'config')
        for package in (self.track, driver):
            shutil.copyfile(ROOT / 'scripts/vehicle_config.py', package / 'vehicle_config.py')
        common = self.root / 'model/common/aether_device_launch'
        packages = {'orbbec_drive': driver, 'track_launch': self.track, 'aether_device_launch': common,
                    'aether_vehicle_selection': self.root / 'model/launch/aether_vehicle_selection'}
        with patch.object(sys, 'path', [str(common), *sys.path]):
            formal = runpy.run_path(str(self.track / 'robot_core/launch/devices/orbbec.launch.py'))
            debug = runpy.run_path(str(driver / 'launch/orbbec_drive.launch.py'))
        include = formal['generate_launch_description']
        generate = debug['generate_launch_description']

        def capture(**kwargs):
            params.extend(evaluate_parameters(ctx, normalize_parameters(kwargs['parameters'])))
            return Node(**kwargs)

        def on_exit(**kwargs):
            callbacks.append(kwargs['on_exit'])
            return OnProcessExit(**kwargs)

        resolve = packages.__getitem__
        with patch.dict(include.__globals__, get_package_share_path=resolve), \
                patch.dict(generate.__globals__, get_package_share_path=resolve, Owner=lambda _: None,
                           Node=capture, OnProcessExit=on_exit), \
                patch('ament_index_python.packages.get_package_share_path', side_effect=resolve), \
                patch.dict(os.environ, AETHER_VEHICLE_TYPE='track'):
            for model, pid, height in [('orbbec_gemini_345lg', 0x0813, 480),
                                       ('orbbec_gemini_336l', 0x0807, 360)]:
                os.environ['AETHER_CAMERA_MODEL'] = model
                args = dict(include().entities[0].launch_arguments)
                self.assertEqual(args['camera_model'], model)
                self.assertEqual(Path(args['config']), self.track / 'robot_core/config/devices/orbbec.yaml')
                for settings in ({}, args):
                    params, callbacks, ctx = [], [], LaunchContext()
                    ctx.launch_configurations.update(settings)
                    for action in generate().entities:
                        action.execute(ctx)  # Resolve actions, never execute the returned driver process.
                    event = SimpleNamespace(pid=42, returncode=1)
                    for index in range(2):
                        callbacks[index](event, ctx)
                    with self.assertRaisesRegex(RuntimeError, 'both retries exhausted'):
                        callbacks[2](event, ctx)
                    self.assertEqual(len(params), 3)
                    for row in params:
                        self.assertNotIn('camera_models', row)
                        self.assertEqual(row['camera_link_frame_id'], 'camera_link')
                        self.assertEqual(row['serial_number'], '')
                        self.assertEqual((row['expected_device_pid'], row['depth_width'], row['depth_height']),
                                         (pid, 640, height))

    def test_lidar_box_selection(self):
        for package, model, limits in [
                (self.track, 'rs_airy', [-.29, .31, -.20, .20, -.34, .05]),
                (self.track, 'livox_mid360s', [-.31, .29, -.20, .20, -.34, .05]),
                (self.mini, 'rs_airy', [-.674, .048, -.264, .25, -.636, .007])]:
            env = {'AETHER_LIDAR_MODEL': model, 'AETHER_IMU_MODEL': model,
                   'AETHER_VEHICLE_TYPE': package.name.removesuffix('_launch'),
                   'AETHER_LIDAR_HOST_INTERFACE': 'enP8p1s0'}
            hw = source_hardware(self.root, package, env)
            self.assertEqual(list(hw['box'].values()), limits)
            self.assertEqual(hw['lidar']['frame'], 'lidar_link')
            cfg = package / 'robot_core/config/function'
            self.assertEqual(yaml.safe_load((cfg / 'mola.yaml').read_text())[
                'environment']['MOLA_TF_FOOTPRINT_LINK'], '')
            self.assertEqual(yaml.safe_load((cfg / 'date_adapter.yaml').read_text())[
                'pointcloud_filter']['ros__parameters']['voxel_filter']['leaf_size_m'], 0.05)

    def test_invalid_lidar_box(self):
        path = self.track / 'robot_core/config/function/date_adapter.yaml'
        original = path.read_text()
        for before, after in [('rs_airy:', 'other:'), ('min_x_m:', 'extra:'),
                              ('min_x_m: -0.29', 'min_x_m: 0.42'),
                              ('min_x_m: -0.29', 'min_x_m: .nan'),
                              ('min_x_m: -0.29', 'min_x_m: false'),
                              ('min_x_m: -0.29', 'min_x_m: -0.29\n          min_x_m: 0.0'),
                              ('max_z_m: 0.05', 'max_z_m: .inf')]:
            with self.subTest(after=after):
                path.write_text(original.replace(before, after, 1))
                with self.assertRaisesRegex(ValueError, 'box_filter|duplicate'):
                    source_hardware(self.root, self.track, {})
        path.write_text(original)

    @unittest.skipUnless(os.getenv('ROS_DISTRO') == 'jazzy', 'needs Jazzy launch_ros')
    def test_lidar_replay_and_mola_override(self):
        from launch import LaunchContext
        from launch.actions import SetEnvironmentVariable
        with patch.object(sys, 'path', [str(ROOT / 'model/common/aether_device_launch'), *sys.path]):
            generic = runpy.run_path(str(ROOT / 'model/utils/date_adapter/launch/date_adapter.launch.py'))
            resolve = generic['selected_parameters']
            self.assertEqual(resolve(ROOT / 'model/utils/date_adapter/config/date_adapter.yaml'), ({}, {}))
            for package, model in [(self.track, 'rs_airy'), (self.track, 'livox_mid360s'),
                                   (self.mini, 'rs_airy')]:
                env = {'AETHER_VEHICLE_TYPE': package.name.removesuffix('_launch'),
                       'AETHER_LIDAR_MODEL': model, 'AETHER_IMU_MODEL': model,
                       'AETHER_LIDAR_HOST_INTERFACE': 'enP8p1s0'}
                selected = source_hardware(self.root, package, env)
                shutil.copyfile(ROOT / 'scripts/vehicle_config.py', package / 'vehicle_config.py')
                cfg = package / 'robot_core/config/function'
                with patch.dict(os.environ, env), patch.dict(
                        resolve.__globals__, get_package_share_path=lambda _: package,
                        hardware=lambda _: selected):
                    box, imu = resolve(cfg / 'date_adapter.yaml')
                self.assertEqual(box, selected['box'])
                self.assertEqual(bool(imu), model == 'livox_mid360s')

                start = runpy.run_path(str(package / 'robot_core/launch/function/mola.launch.py'))['start_mola']
                custom = yaml.safe_load((cfg / 'mola.yaml').read_text())
                custom['environment']['MOLA_TF_FOOTPRINT_LINK'] = 'base_footprint'
                path = self.root / 'override.yaml'
                path.write_text(yaml.safe_dump(custom))
                ctx = LaunchContext()
                ctx.launch_configurations['config_file'] = str(path)
                with patch.dict(start.__globals__, get_package_share_path=lambda _: package,
                                hardware=lambda _: selected, fastdds_preload_environment=lambda _: []):
                    group, = start(ctx)
                with patch.dict(os.environ, {'MOLA_TF_FOOTPRINT_LINK': 'base_footprint'}):
                    for action in group.get_sub_entities():
                        if isinstance(action, SetEnvironmentVariable):
                            action.execute(ctx)
                    self.assertEqual(ctx.environment['MOLA_TF_FOOTPRINT_LINK'], '')
                    self.assertEqual(ctx.environment['MOLA_PUBLISH_MAP_TO_ODOM_TF'], 'True')

    @unittest.skipUnless(os.getenv('ROS_DISTRO') == 'jazzy', 'needs Jazzy launch_ros')
    def test_lidar_launch(self):
        from launch import LaunchContext
        from launch_ros.actions import Node
        from unittest.mock import MagicMock
        with patch.object(sys, 'path', [str(ROOT / 'model/common/aether_device_launch'), *sys.path]):
            generate = runpy.run_path(str(self.track / 'robot_core/launch/devices/lidar.launch.py'))[
                'generate_launch_description']
        for model in ('rs_airy', 'livox_mid360s'):
            selected = source_hardware(self.root, self.track, {
                'AETHER_LIDAR_MODEL': model, 'AETHER_IMU_MODEL': model, 'AETHER_LIDAR_HOST_INTERFACE': 'enP8p1s0'})
            ctx = LaunchContext()
            manager = MagicMock()
            owner = MagicMock(session='test')
            processes = []

            def capture(**kwargs):
                processes.append(kwargs)
                return Node(**kwargs)

            with patch.dict(generate.__globals__, get_package_share_path=lambda _: self.track,
                            hardware=lambda _: selected, Owner=lambda _: owner, get_ros_node=lambda _: manager,
                            enabled=MagicMock(), Node=capture):
                generate().entities[0].execute(ctx)
            self.assertEqual(len(processes), 1)
            proc = processes[0]
            self.assertEqual((proc['package'], proc['executable']), ('date_adapter', 'lidar_pipeline'))
            manager.create_client.assert_not_called()
            args = proc['arguments']
            self.assertEqual(Path(args[0]).name, 'date_adapter.yaml')
            self.assertEqual(args[1], '/lidar_pipeline/stest/a1/pointcloud_filter')
            self.assertEqual(args[2:5], [selected['lidar'][k] for k in ('package', 'plugin', 'node')])
            self.assertEqual(Path(args[5]).name, selected['lidar']['config'])
            self.assertEqual(args[6], '/lidar/points_raw')
            self.assertEqual(args[-6:], [f'{k}:={v}' for k, v in selected['box'].items()])
            self.assertEqual(args[7:-6], ['enP8p1s0', '/lidar/imu_raw'] if model == 'livox_mid360s' else [])

    def check_launch(self, selected, sensor='rs_airy', camera='orbbec_gemini_345lg'):
        from launch_ros.actions import Node
        from launch import LaunchContext
        from launch_ros.utilities import evaluate_parameters, normalize_parameters
        roles = {
            'aether_device_launch': 'model/common/aether_device_launch',
            'aether_vehicle_selection': 'model/launch/aether_vehicle_selection',
            'aether_vehicle_gateway': 'model/connect/aether_vehicle_gateway',
            'aether_task_executor': 'model/connect/aether_task_executor',
            'aether_velocity_arbiter': 'model/control/aether_velocity_arbiter',
        }
        identity = dict(AETHER_LIDAR_MODEL=sensor, AETHER_IMU_MODEL=sensor, AETHER_CAMERA_MODEL=camera,
                        AETHER_LIDAR_HOST_INTERFACE='enP8p1s0', AETHER_GATEWAY_IDENTITY='/tmp/sample', AETHER_VEHICLE_ID='test-42',
                        AETHER_GATEWAY_NAME='Robot', AETHER_GATEWAY_PORT='8443')
        shutil.copyfile(ROOT / 'scripts/vehicle_config.py', selected / 'vehicle_config.py')
        with patch.object(sys, 'path', [str(ROOT / 'model/common/aether_device_launch'), *sys.path]):
            launch = runpy.run_path(str(selected / 'robot_core/robot_core.launch.py'))
        params = {}

        def record(**kwargs):
            name = kwargs['package']
            values = kwargs['parameters']
            defaults = yaml.safe_load(Path(values[0]).read_text())[name]['ros__parameters']
            flags = evaluate_parameters(LaunchContext(), normalize_parameters(values[1:]))
            params[name] = dict(defaults)
            for group in flags:
                params[name].update(group)
            return Node(**kwargs)

        def resolve(name):
            return selected if name == selected.name else self.root / roles[name] if name in ('aether_vehicle_selection', 'aether_device_launch') else ROOT / roles[name]

        generate = launch['generate_launch_description']
        with patch.dict(generate.__globals__, Node=record, get_package_share_path=resolve), \
                patch('ament_index_python.packages.get_package_share_path', side_effect=resolve), \
                patch.dict(os.environ, identity, AETHER_VEHICLE_TYPE='ranger_mini' if selected == self.mini else 'track'):
            generate()  # Construct actions only. Never spawn a node.
            if selected == self.mini:
                devices = selected / 'robot_core/launch/devices'
                camera_launch = runpy.run_path(str(devices / 'orbbec.launch.py'))
                with self.assertRaisesRegex(RuntimeError, 'orbbec disabled'):
                    camera_launch['generate_launch_description']()
                nav = runpy.run_path(str(devices.parent / 'function/navigation.launch.py'))
                context = LaunchContext()
                context.launch_configurations['offline_replay'] = 'false'
                with self.assertRaisesRegex(RuntimeError, 'read-only CAN'):
                    nav['start_navigation'](context)
        gateway, task, arbiter = params.values()
        is_track = selected == self.track
        for data in (gateway, task):
            for key in ('enable_map_management', 'enable_follow_path', 'enable_fleet_follow'):
                self.assertIs(data[key], True)
            self.assertEqual(data['vehicle_id'], 'test-42')
        self.assertEqual(task['program_vehicle_package'], selected.name)
        self.assertNotIn('nav2_config_file', gateway)
        for key in ('enable_teleop', 'enable_localization_mode_control', 'enable_business_process_control'):
            self.assertIs(task[key], True)
        self.assertIs(gateway['enable_map_bundle_transfer'], True)
        self.assertEqual({k: v for k, v in gateway.items() if k.startswith('hardware.')}, {
            'hardware.vehicle_type': 'ranger_mini' if selected == self.mini else 'track',
            'hardware.camera_model': camera, 'hardware.compute_model': 'orin_nx',
            'hardware.lidar_model': sensor, 'hardware.imu_model': sensor})
        self.assertEqual(gateway['lidar_diagnostic_id'], 'airy_lidar' if sensor == 'rs_airy' else sensor)
        self.assertEqual(gateway['battery_diagnostic_name'], 'track_sdk/serial' if is_track else 'ranger_mini_sdk/can')
        self.assertEqual(gateway['battery_hardware_id'], 'STM32' if is_track else 'ranger_mini_v3')
        self.assertIs(gateway['enable_depth_preview'], is_track)
        self.assertTrue(gateway['enable_cloud_preview'])
        self.assertIs(gateway['enable_media_preview'], True)
        self.assertIs(gateway['enable_nv12_preview'], is_track)
        self.assertEqual(gateway['nv12_socket'], '/run/aether-camera/nv12.sock')
        self.assertNotIn('enable_map_management', arbiter)
        self.assertEqual(arbiter['stop_dwell_ms'], 150)
        for package, file, key in [('aether_vehicle_gateway', 'gateway', 'enable_map_bundle_transfer'),
                                   ('aether_task_executor', 'task_executor', 'enable_teleop')]:
            defaults = yaml.safe_load((resolve(package) / f'config/{file}.yaml').read_text())
            for field in (key, 'enable_follow_path', 'enable_fleet_follow'):
                self.assertIs(defaults[package]['ros__parameters'][field], False)

    def install_component_index(self):
        # Role-only builds intentionally skip the SDK. Stub just its component resource.
        index = self.root / 'install/robot_core/rslidar_sdk/share/ament_index/resource_index/rclcpp_components/rslidar_sdk'
        index.parent.mkdir(parents=True)
        index.write_text('robosense::lidar::RslidarSdkComponent;lib/librslidar_sdk_component.so')

    def test_installed(self):
        runtime = self.track / 'robot_core/config/function/nav2.yaml'
        for role in ROLES:
            share = self.root / 'install' / role / 'track_launch/share/track_launch'
            if role == 'robot_core':
                self.install_component_index()
                kit = 'track_sensor_kit'
                for folder in ('urdf', 'launch'):
                    shutil.copytree(self.root / 'model/vehicle' / kit / folder,
                                    self.root / 'install' / role / kit / 'share' / kit / folder)
            for pkg, asset, source in [('aether_device_launch', 'config/hardware.yaml', 'common'),
                                        ('aether_vehicle_selection', 'package.xml', 'launch')]:
                target = self.root / 'install' / role / pkg / 'share' / pkg / asset
                target.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(self.root / 'model' / source / pkg / asset, target)
            shutil.copytree(self.track, share)
            shutil.copyfile(ROOT / 'scripts/vehicle_config.py', share / 'vehicle_config.py')
        validate(self.services, installed=True)
        installed_kit = self.root / 'install/robot_core/track_sensor_kit/share/track_sensor_kit'
        for asset in ('urdf/track_sensor_kit.urdf.xacro', 'launch/track_sensor_kit.launch.py'):
            path = installed_kit / asset
            original = path.read_bytes()
            path.write_bytes(original + b'\n')
            with self.assertRaisesRegex(ValueError, 'installed sensor mounts'):
                validate(self.services, installed=True)
            path.write_bytes(original)
        copy = self.root / 'install/robot_core/track_launch/share/track_launch' / runtime.relative_to(self.track)
        copy.write_bytes(b'# inconsistent')
        with self.assertRaisesRegex(ValueError, 'installed Nav2'):
            validate(self.services, installed=True)
        copy.unlink()
        copy.symlink_to(runtime)
        validate(self.services, installed=True)
        installed = share / 'vision/config/capabilities.yaml'
        original = installed.read_text()
        installed.write_text('vision: {allowed_features: [true, 2]}')
        with self.assertRaisesRegex(ValueError, 'vision.allowed_features'):
            validate(self.services, installed=True)
        installed.write_text(original)
        path = self.root / 'install/robot_core/track_launch/share/track_launch' / CONFIG
        path.unlink()
        with self.assertRaisesRegex(ValueError, 'Missing installed'):
            validate(self.services, installed=True)
        path.write_text('shared: {}')
        with self.assertRaisesRegex(ValueError, 'business.yaml'):
            validate(self.services, installed=True)
