"""Run from the checkout with python3 -B -m unittest scripts.tests.test_vehicle_selection."""
from pathlib import Path
from tempfile import TemporaryDirectory
import os
import runpy
import shutil
import subprocess
import sys
import unittest
from unittest.mock import patch

import yaml

from scripts.vehicle_config import airy_address, business_parameters, source_hardware, validate, vehicle_package

ROOT = Path(__file__).resolve().parents[2]
ROLES = ('robot_core', 'vision')
CONFIG = 'robot_core/config/function/business.yaml'


class SelectionTest(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.services = {role: {
            'environment': {'ZKXS_VEHICLE_TYPE': 'track', 'ZKXS_VEHICLE_ID': 'sample'},
            'volumes': [{'source': str(self.root), 'target': '/workspace/zkxs'}],
        } for role in ROLES}
        for directory in ('model/vehicle/track_sensor_kit', 'model/launch', 'model/common/zkxs_device_launch', 'model/vision/zkxs_vision_control/config'):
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
        self.alt = launch / 'demo_bringup'
        shutil.copytree(self.track, self.alt)
        for path in self.alt.rglob('*'):
            if path.is_file() and path.suffix in ('.py', '.txt', '.xml'):
                path.write_text(path.read_text().replace('track_launch', self.alt.name))
        function = self.alt / 'robot_core/config/function'
        for tree in function.glob('track_navigate_*.xml'):
            tree.rename(function / tree.name.replace('track_navigate_', 'other_'))
        nav = function / 'nav2.yaml'
        nav.write_text(nav.read_text().replace('track_launch', self.alt.name)
                       .replace('track_navigate_', 'other_'))
        registry = launch / 'zkxs_vehicle_selection/package.xml'
        registry.write_text(registry.read_text().replace('</package>',
            """  <exec_depend condition="$ZKXS_VEHICLE_TYPE == 'demo'">demo_bringup</exec_depend>
</package>"""))

    def test_hardware_selection(self):
        legacy = source_hardware(self.root, self.track, {})
        explicit = {'ZKXS_' + k.upper(): v for k, v in legacy['identity'].items()}
        self.assertEqual(legacy, source_hardware(self.root, self.track, explicit))
        self.assertEqual(str(airy_address(self.services['robot_core'])), '192.168.1.102/24')
        for key in explicit:
            for bad in ('', '../unknown', 'not_registered'):
                with self.subTest(key=key, bad=bad), self.assertRaisesRegex(ValueError, key):
                    source_hardware(self.root, self.track, {key: bad})
        table = self.root / 'model/common/zkxs_device_launch/config/hardware.yaml'
        data = yaml.safe_load(table.read_text())
        platform = data['compute']['orin_nx']
        data['compute']['test_nx'] = dict(platform, allowed_features=[2])
        data['profiles']['track_d6']['compatible']['compute'].append('test_nx')
        table.write_text(yaml.safe_dump(data))
        self.services['vision']['environment']['ZKXS_COMPUTE_MODEL'] = 'test_nx'
        with self.assertRaisesRegex(ValueError, 'COMPUTE_MODEL mismatch'):
            validate(self.services)
        self.services['robot_core']['environment']['ZKXS_COMPUTE_MODEL'] = 'test_nx'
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
                (config / 'function/mola.yaml', '/rslidar_imu_data_corrected'),
                (config / 'function/date_adapter.yaml', '/rslidar_points_filtered'),
                (config / 'devices/airy.yaml', 'ts_first_point: true'),
                (self.root / 'model/vehicle/track_sensor_kit/urdf/track_sensor_kit.urdf', 'camera_link')]:
            old = path.read_text()
            path.write_text(old.replace(token, 'ts_first_point: false' if 'true' in token else 'other'))
            with self.subTest(token=token), self.assertRaises(ValueError):
                validate(self.services)
            path.write_text(old)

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

    def test_duplicate_mapping(self):
        path = self.root / 'model/launch/zkxs_vehicle_selection/package.xml'
        path.write_text(path.read_text().replace("== 'demo'", "== 'track'"))
        with self.assertRaisesRegex(ValueError, 'duplicate vehicle entry track'):
            validate(self.services)

    def test_d6_capabilities(self):
        path = self.track / 'robot_core/config/devices/track_sdk.yaml'
        data = yaml.safe_load(path.read_text())
        params = data['track_sdk']['ros__parameters']
        for modes in (['steering'], ['pivot'], ['pivot', 'steering']):
            params['control_modes'] = modes
            path.write_text(yaml.safe_dump(data))
            validate(self.services)
        for kind, modes in [('tracked', value) for value in (
                None, [], True, 'steering', ['crab'], ['pivot', 'pivot'], ['steering', {}]
        )] + [('ackermann', ['steering']), (None, ['steering'])]:
            params.update(chassis_type=kind, control_modes=modes)
            path.write_text(yaml.safe_dump(data))
            with self.assertRaisesRegex(ValueError, 'D6'):
                validate(self.services)

    def test_selection(self):
        validate(self.services)
        self.assertTrue((self.track / 'robot_core/config/function/nav2.yaml').is_file())
        self.assertEqual(vehicle_package(self.root, None), 'track_launch')
        for bad in ('', '../track', 'missing', 'demo_bringup'):
            with self.assertRaises(ValueError):
                vehicle_package(self.root, bad)
        self.services['vision']['environment']['ZKXS_VEHICLE_TYPE'] = 'demo'
        with self.assertRaisesRegex(ValueError, 'mismatch'):
            validate(self.services)
        self.services['robot_core']['environment']['ZKXS_VEHICLE_TYPE'] = 'demo'
        validate(self.services)
        self.assertEqual(vehicle_package(self.root, 'demo'), self.alt.name)
        (self.alt / CONFIG).unlink()
        with self.assertRaisesRegex(FileNotFoundError, 'business.yaml'):
            validate(self.services)
        (self.alt / 'package.xml').unlink()
        with self.assertRaisesRegex(FileNotFoundError, 'demo_bringup'):
            validate(self.services)

    def test_digit_prefixed_vehicle_key(self):
        registry = self.root / 'model/launch/zkxs_vehicle_selection/package.xml'
        with self.assertRaisesRegex(ValueError, 'unsupported ZKXS_VEHICLE_TYPE'):
            vehicle_package(self.root, '4wd')
        registered = registry.read_text().replace("'demo'", "'4wd'")
        registry.write_text(registered)
        self.assertEqual(vehicle_package(self.root, '4wd'), self.alt.name)
        registry.write_text(registered.replace(self.alt.name, '4wd_launch'))
        with self.assertRaisesRegex(ValueError, 'invalid vehicle dependency'):
            vehicle_package(self.root, '4wd')

    def test_behavior_tree(self):
        for service in self.services.values():
            service['environment']['ZKXS_VEHICLE_TYPE'] = 'demo'
        nav = self.alt / 'robot_core/config/function/nav2.yaml'
        valid = nav.read_text()
        nav.write_text(valid.replace('demo_bringup', 'track_launch'))
        with self.assertRaisesRegex(ValueError, 'default_nav_to_pose_bt_xml'):
            validate(self.services)
        nav.write_text(valid)
        (nav.parent / 'other_to_pose.xml').unlink()
        with self.assertRaisesRegex(ValueError, 'other_to_pose.xml'):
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
            enable_nv12_preview=True, nv12_socket='/run/zkxs-camera/nv12.sock'))
        self.assertEqual(groups['task_executor'], dict(
            **shared, enable_teleop=True, enable_localization_mode_control=True,
            enable_business_process_control=True))
        alt = self.alt / CONFIG
        for replacement in ('', 'enable_media_preview: false'):
            alt.write_text(text.replace('enable_media_preview: true', replacement))
            self.assertEqual(business_parameters(alt)['vehicle_gateway'], dict(
                **shared, enable_map_bundle_transfer=True, enable_media_preview=False))
        alt.write_text(text.replace('enable_media_preview: true', 'enable_media_preview: 1'))
        with self.assertRaisesRegex(ValueError, 'enable_media_preview'):
            business_parameters(alt)
        alt.write_text(text)
        camera = self.alt / 'robot_core/config/devices/orbbec.yaml'
        camera.write_text(camera.read_text().replace('/run/zkxs-camera/nv12.sock', '/tmp/alt.sock')
                          .replace('enable_nv12_pool: true', 'enable_nv12_pool: false'))
        with patch.dict(os.environ, ZKXS_VEHICLE_TYPE='demo'):
            actual = business_parameters(alt)['vehicle_gateway']
        self.assertEqual(actual, dict(
            **shared, enable_map_bundle_transfer=True, enable_media_preview=True,
            enable_depth_preview=True, enable_cloud_preview=True,
            enable_nv12_preview=False, nv12_socket='/tmp/alt.sock'))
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
        self.check_role_build('demo', self.alt, self.track)

    @unittest.skipUnless(shutil.which('colcon'), 'needs ROS Jazzy colcon')
    def test_default_build(self):
        self.check_role_build('track', self.track, self.alt)

    def check_role_build(self, kind, selected, excluded):
        for role in ROLES:
            self.services[role]['environment']['ZKXS_VEHICLE_TYPE'] = kind
            env = dict(os.environ, ZKXS_VEHICLE_TYPE=kind,
                       COLCON_DEFAULTS_FILE=str(self.root / 'docker' / role / 'colcon-defaults.yaml'))
            # Use the role's real discovery paths so a missing shared launch dependency fails here.
            subprocess.run(['colcon', 'build',
                            '--packages-up-to', 'zkxs_vehicle_selection',
                            *(['track_sensor_kit'] if role == 'robot_core' else []),
                            '--cmake-args', '-DBUILD_TESTING=OFF'], cwd=self.root, env=env, check=True)
            prefix = self.root / 'install' / role
            self.assertTrue((prefix / 'zkxs_device_launch/share/zkxs_device_launch/package.xml').is_file())
            self.assertTrue((prefix / selected.name / 'share' / selected.name / CONFIG).is_file())
            self.assertFalse((prefix / excluded.name).exists())
            output = subprocess.check_output(['bash', '-ec',
                'source docker/vehicle-package.sh; echo "$vehicle_package"'], cwd=self.root, env=env)
            self.assertEqual(output.decode().strip(), selected.name)
        validate(self.services, installed=True)

    @unittest.skipUnless(os.getenv('ROS_DISTRO') == 'jazzy', 'needs Jazzy launch_ros')
    def test_vision_launch(self):
        from launch import LaunchContext
        from launch_ros.utilities import evaluate_parameters, normalize_parameters
        root = self.root / 'model'
        common = root / 'common/zkxs_device_launch'
        table = common / 'config/hardware.yaml'
        data = yaml.safe_load(table.read_text())
        data['compute']['test_nx'] = dict(data['compute']['orin_nx'], allowed_features=[2])
        data['profiles']['track_d6']['compatible']['compute'].append('test_nx')
        table.write_text(yaml.safe_dump(data))
        for selected, kind in ((self.track, 'track'), (self.alt, 'demo')):
            shutil.copyfile(self.root / 'scripts/vehicle_config.py', selected / 'vehicle_config.py')
            packages = {selected.name: selected, 'zkxs_vehicle_selection': root / 'launch/zkxs_vehicle_selection',
                        'zkxs_device_launch': common, 'zkxs_vision_control': root / 'vision/zkxs_vision_control'}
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
                    patch.dict(os.environ, ZKXS_VEHICLE_TYPE=kind):
                for platform, ids, expected in [('orin_nx', [1, 2], [1, 2]), ('test_nx', [1, 2], [2]),
                                                ('test_nx', [1], []), ('orin_nx', [1], [1])]:
                    os.environ['ZKXS_COMPUTE_MODEL'] = platform
                    (selected / 'vision/config/capabilities.yaml').write_text(f'vision: {{allowed_features: {ids}}}')
                    generate()
                    self.assertEqual(list(results[-1].get('vision.allowed_features', [])), expected)
                    self.assertTrue(results[-1]['use_aligned_depth'])

    @unittest.skipUnless(os.getenv('ROS_DISTRO') == 'jazzy', 'needs Jazzy launch_ros')
    def test_track_launch(self):
        self.check_launch(self.track)
        self.check_launch(self.alt)

    def check_launch(self, selected):
        from launch_ros.actions import Node
        from launch import LaunchContext
        from launch_ros.utilities import evaluate_parameters, normalize_parameters
        roles = {
            'zkxs_device_launch': 'model/common/zkxs_device_launch',
            'zkxs_vehicle_selection': 'model/launch/zkxs_vehicle_selection',
            'zkxs_vehicle_gateway': 'model/connect/zkxs_vehicle_gateway',
            'zkxs_task_executor': 'model/connect/zkxs_task_executor',
            'zkxs_velocity_arbiter': 'model/control/zkxs_velocity_arbiter',
        }
        identity = dict(ZKXS_GATEWAY_IDENTITY='/tmp/sample', ZKXS_VEHICLE_ID='test-42',
                        ZKXS_GATEWAY_NAME='Robot', ZKXS_GATEWAY_PORT='8443')
        shutil.copyfile(ROOT / 'scripts/vehicle_config.py', selected / 'vehicle_config.py')
        with patch.object(sys, 'path', [str(ROOT / 'model/common/zkxs_device_launch'), *sys.path]):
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
            return selected if name == selected.name else self.root / roles[name] if name in ('zkxs_vehicle_selection', 'zkxs_device_launch') else ROOT / roles[name]

        generate = launch['generate_launch_description']
        with patch.dict(generate.__globals__, Node=record, get_package_share_path=resolve), \
                patch('ament_index_python.packages.get_package_share_path', side_effect=resolve), \
                patch.dict(os.environ, identity, ZKXS_VEHICLE_TYPE='demo' if selected == self.alt else 'track'):
            generate()  # Construct actions only. Never spawn a node.
        gateway, task, arbiter = params.values()
        for data in (gateway, task):
            for key in ('enable_map_management', 'enable_follow_path', 'enable_fleet_follow'):
                self.assertIs(data[key], True)
            self.assertEqual(data['vehicle_id'], 'test-42')
        self.assertEqual(task['program_vehicle_package'], selected.name)
        self.assertNotIn('nav2_config_file', gateway)
        self.assertTrue(task['enable_teleop'] and gateway['enable_map_bundle_transfer'])
        self.assertEqual({k: v for k, v in gateway.items() if k.startswith('hardware.')}, {
            'hardware.vehicle_type': 'demo' if selected == self.alt else 'track',
            'hardware.camera_model': 'orbbec_gemini_345lg', 'hardware.compute_model': 'orin_nx',
            'hardware.lidar_model': 'rs_airy', 'hardware.imu_model': 'rs_airy'})
        self.assertTrue(gateway['enable_depth_preview'] and gateway['enable_cloud_preview'])
        self.assertIs(gateway['enable_media_preview'], True)
        self.assertIs(gateway['enable_nv12_preview'], True)
        self.assertEqual(gateway['nv12_socket'], '/run/zkxs-camera/nv12.sock')
        self.assertNotIn('enable_map_management', arbiter)
        self.assertEqual(arbiter['stop_dwell_ms'], 150)
        for package, file, key in [('zkxs_vehicle_gateway', 'gateway', 'enable_map_bundle_transfer'),
                                   ('zkxs_task_executor', 'task_executor', 'enable_teleop')]:
            defaults = yaml.safe_load((resolve(package) / f'config/{file}.yaml').read_text())
            for field in (key, 'enable_follow_path', 'enable_fleet_follow'):
                self.assertIs(defaults[package]['ros__parameters'][field], False)

    def test_installed(self):
        runtime = self.track / 'robot_core/config/function/nav2.yaml'
        for role in ROLES:
            share = self.root / 'install' / role / 'track_launch/share/track_launch'
            if role == 'robot_core':
                kit = 'track_sensor_kit'
                shutil.copytree(self.root / 'model/vehicle' / kit / 'urdf',
                                self.root / 'install' / role / kit / 'share' / kit / 'urdf')
            for pkg, asset, source in [('zkxs_device_launch', 'config/hardware.yaml', 'common'),
                                        ('zkxs_vehicle_selection', 'package.xml', 'launch')]:
                target = self.root / 'install' / role / pkg / 'share' / pkg / asset
                target.parent.mkdir(parents=True, exist_ok=True)
                shutil.copyfile(self.root / 'model' / source / pkg / asset, target)
            shutil.copytree(self.track, share)
            shutil.copyfile(ROOT / 'scripts/vehicle_config.py', share / 'vehicle_config.py')
        validate(self.services, installed=True)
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
