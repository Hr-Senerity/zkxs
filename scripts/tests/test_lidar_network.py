"""LiDAR host-network regression tests. No real D-Bus, sockets or interface changes."""

import ipaddress
import json
import unittest
from copy import deepcopy
from importlib.util import find_spec
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from scripts import lidar_network as lidar

IFACE = 'enP8p1s0'
DEVICE = '/devices/1'
ADDRESS = ipaddress.IPv4Interface('192.168.1.102/24')
MID = ipaddress.IPv4Interface('192.168.1.50/24')


def config_for(model, iface=IFACE):
    env = dict(AETHER_VEHICLE_TYPE='track', AETHER_LIDAR_MODEL=model,
               AETHER_IMU_MODEL=model, AETHER_LIDAR_HOST_INTERFACE=iface)
    volumes = [dict(target='/workspace/aether', source=str(Path(__file__).resolve().parents[2]))]
    return {'services': {'robot_core': dict(environment=env, volumes=volumes)}}


class SelectionTest(unittest.TestCase):
    def test_missing_and_invalid_ports_block_before_network_access(self):
        with patch.object(lidar, 'snapshot') as snapshot, patch.object(lidar, 'network_manager') as nm:
            for model in ('rs_airy', 'livox_mid360s'):
                for value in ('', None, ' ', 'bad/port', 'a' * 16):
                    config = config_for(model, value)
                    config['services']['robot_core']['environment']['AETHER_AIRY_HOST_INTERFACE'] = IFACE
                    for mode in ('check', 'apply'):
                        with self.subTest(model=model, value=value, mode=mode), self.assertRaisesRegex(
                                ValueError, 'AETHER_LIDAR_HOST_INTERFACE'):
                            lidar.configure(mode, config)
            snapshot.assert_not_called()
            nm.assert_not_called()

    @unittest.skipUnless(find_spec('yaml'), 'requires host PyYAML for vehicle_config')
    def test_real_track_yaml_and_incompatible_imu(self):
        for model, address in (('rs_airy', ADDRESS), ('livox_mid360s', MID)):
            config = config_for(model)
            self.assertEqual(lidar.parse_config(config), (IFACE, address))
            env = config['services']['robot_core']['environment']
            env['AETHER_IMU_MODEL'] = 'rs_airy' if model == 'livox_mid360s' else 'livox_mid360s'
            with self.assertRaises(ValueError):
                lidar.parse_config(config)


class LidarNetworkTest(unittest.TestCase):
    def setUp(self):
        self.links = [{'ifname': IFACE, 'addr_info': []},
                      {'ifname': 'wlP1p1s0', 'addr_info': [{'family': 'inet', 'local': '192.168.1.4'}]}]
        self.routes = [{'dst': 'default', 'dev': 'wlP1p1s0', 'gateway': '192.168.1.1', 'metric': 600},
                       {'dst': '192.168.1.0/24', 'dev': 'wlP1p1s0', 'metric': 600}]
        self.v6 = [{'dst': 'fe80::/64', 'dev': IFACE}, {'dst': 'ff00::/8', 'dev': IFACE}]
        self.meta = {'Filename': '', 'Flags': 3, 'Unsaved': True}
        self.dhcp = {'connection': {'id': 'Wired connection 1', 'uuid': 'other',
                                    'type': '802-3-ethernet', 'interface-name': IFACE,
                                    'autoconnect-priority': -999},
                     'ipv4': {'method': 'auto'}}
        self.project = {'connection': dict(self.dhcp['connection'], id=lidar.NAME, uuid=lidar.UUID),
                        'ipv4': {'method': 'manual', 'never-default': True, 'route-table': 254,
                                 'route-metric': 32760,
                                 'address-data': [{'address': str(ADDRESS.ip), 'prefix': 24}]},
                        'ipv6': {'method': 'disabled'}}
        self.project['connection']['autoconnect-priority'] = 999
        self.saved = {'Filename': '/etc/NetworkManager/system-connections/zkxs-airy.nmconnection',
                      'Flags': 0, 'Unsaved': False}
        self.profiles = {'dhcp': self.dhcp}
        self.active = 'dhcp'
        self.carrier = True
        self.manager = Mock()
        self.manager.GetDeviceByIpIface.return_value = DEVICE
        self.manager.CheckpointRollback.return_value = {DEVICE: 0}
        self.settings = Mock()
        self.settings.ListConnections.side_effect = lambda: list(self.profiles)
        self.settings.AddConnection.side_effect = self.add_connection
        self.owner = Mock()
        self.owner.GetSettings.return_value = self.project
        bus = SimpleNamespace(get_object=lambda nm, path: path)
        dbus = SimpleNamespace(SystemBus=lambda: bus, Interface=self.interface, PROPERTIES_IFACE='props',
                               Int32=int, UInt32=int, Int64=int, Array=lambda items, signature: items)
        self.enter(patch.dict('sys.modules', dbus=dbus))
        self.enter(patch.object(lidar.Path, 'exists', lambda path: path.name == 'device'))
        self.enter(patch.object(lidar.shutil, 'which', return_value='nmcli'))
        self.enter(patch.object(lidar, 'parse_config', return_value=(IFACE, ADDRESS)))
        self.sockets = ''
        self.enter(patch.object(lidar.subprocess, 'check_output', side_effect=self.query))
        self.run = self.enter(patch.object(lidar.subprocess, 'run', side_effect=self.nmcli))
        self.log = self.enter(patch('builtins.print'))

    def enter(self, context):
        self.addCleanup(context.stop)
        return context.start()

    def query(self, args, **kwargs):
        if args[0] == 'ss':
            return self.sockets
        self.assertEqual(args[0], 'ip')
        if 'address' in args:
            return json.dumps(self.links)
        return json.dumps(self.v6 if '-6' in args else self.routes)

    def interface(self, path, name):
        if name == lidar.NM:
            return self.manager
        if name.endswith('.Settings'):
            return self.settings
        if name.endswith('.Settings.Connection'):
            return self.owner if path == 'project' else SimpleNamespace(GetSettings=lambda: self.profiles[path])
        props = {DEVICE: {'DeviceType': 1, 'Real': True, 'Managed': True, 'Carrier': self.carrier,
                          'ActiveConnection': 'active' if self.active else '/', 'AvailableConnections': []},
                 'active': {'Connection': self.active}, 'dhcp': self.meta, 'project': self.saved}
        return SimpleNamespace(GetAll=lambda kind: props[path])

    def add_connection(self, profile):
        self.assertNotIn('project', self.profiles)
        self.assertEqual(profile['connection']['uuid'], lidar.UUID)
        self.assertEqual(profile['connection']['id'], lidar.NAME)
        self.assertEqual(profile['connection']['interface-name'], IFACE)
        self.assertEqual(profile['connection']['type'], '802-3-ethernet')
        self.assertTrue(profile['connection']['autoconnect'])
        self.assertTrue(lidar.same_settings(profile, ADDRESS))
        self.profiles['project'] = self.owner.GetSettings.return_value = profile
        return 'project'

    def nmcli(self, args, check):
        self.assertTrue(check)
        self.assertIn(lidar.UUID, args)
        self.assertNotIn('other', args)
        self.assertNotIn('wlP1p1s0', args)
        self.assertNotIn('add', args)
        self.assertNotIn('connection.uuid', args)
        if 'up' in args:
            self.active = 'project'
            self.links[0]['addr_info'] = [{'family': 'inet', 'local': str(ADDRESS.ip), 'prefixlen': 24}]
            self.routes.append({'dst': '192.168.1.0/24', 'dev': IFACE, 'metric': 32760})
        elif 'delete' in args:
            del self.profiles['project']

    def test_managed_receiver_switch(self):
        self.profiles = {'project': self.project}
        self.active = 'project'
        self.links[0]['addr_info'] = [{'family': 'inet', 'local': str(ADDRESS.ip), 'prefixlen': 24}]
        self.links[1]['addr_info'][0]['local'] = '10.0.0.2'
        self.routes = [{'dst': 'default', 'dev': 'wlP1p1s0', 'gateway': '10.0.0.1'},
                       {'dst': '192.168.1.0/24', 'dev': IFACE, 'metric': 32760}]

        def switch(args, check):
            self.assertIn(lidar.UUID, args)
            self.assertNotIn('wlP1p1s0', args)
            if 'modify' in args:
                new = ipaddress.IPv4Interface(args[args.index('ipv4.addresses') + 1])
                self.project['ipv4']['address-data'] = [{'address': str(new.ip), 'prefix': 24}]
            else:
                self.assertIn('up', args)
                self.links[0]['addr_info'][0]['local'] = self.project['ipv4']['address-data'][0]['address']

        self.run.side_effect = switch
        for model, address in [('livox_mid360s', ipaddress.IPv4Interface('192.168.1.50/24')),
                               ('rs_airy', ADDRESS)]:
            lidar.parse_config.return_value = (IFACE, address)
            config = {'services': {'robot_core': {'environment': {'AETHER_LIDAR_MODEL': model}}}}
            count = self.run.call_count
            self.sockets = '0 0 ' + self.links[0]['addr_info'][0]['local'] + ':22 192.168.1.2:50000'
            with self.assertRaisesRegex(ValueError, 'established TCP'):
                lidar.configure('apply', config)
            self.sockets = ''
            lidar.configure('check', config)
            self.assertEqual(count, self.run.call_count)
            lidar.configure('apply', config)
            self.assertTrue(lidar.live_address_matches(IFACE, address, self.links, self.routes))
            self.assertEqual(count + 2, self.run.call_count)
        self.links[0]['addr_info'].append({'family': 'inet', 'local': '10.1.1.1', 'prefixlen': 24})
        with self.assertRaisesRegex(ValueError, 'unmanaged'):
            lidar.configure('apply', config)
        self.settings.AddConnection.assert_not_called()

    def test_mid360s_isolation(self):
        address = ipaddress.IPv4Interface('192.168.1.50/24')
        for links, routes in ((self.links, []), ([], self.routes),
                              ([], [{'dst': '192.168.1.25/32', 'table': 99, 'dev': 'wifi'}]),
                              ([], [{'dst': 'default', 'nexthops': [{'dev': IFACE}]}])):
            with self.assertRaises(ValueError):
                lidar.check_routes(IFACE, address, links, routes, self.v6, isolated=True)
        lidar.check_routes(IFACE, address, self.links[:1], [
            {'dst': '192.168.1.0/24', 'dev': IFACE}, self.routes[0]], self.v6, isolated=True)
        self.run.assert_not_called()

    def test_generated_dhcp_read_only_check_then_apply_twice(self):
        lidar.configure('check', {})
        self.run.assert_not_called()
        self.settings.AddConnection.assert_not_called()
        self.manager.CheckpointCreate.assert_not_called()
        lidar.configure('apply', {})
        lidar.configure('apply', {})
        self.settings.AddConnection.assert_called_once()
        self.assertEqual(self.run.call_count, 1)
        self.manager.CheckpointCreate.assert_called_once_with([DEVICE], 90, 0)
        self.manager.CheckpointDestroy.assert_called_once()
        self.assertEqual(self.active, 'project')
        self.assertIn('dhcp', self.profiles)

    def test_both_models_block_before_writing(self):
        for model, address in (('rs_airy', ADDRESS), ('livox_mid360s', MID)):
            lidar.parse_config.return_value = (IFACE, address)
            for mode in ('check', 'apply'):
                with self.subTest(model=model, mode=mode):
                    self.links[1]['addr_info'][0]['local'] = str(address.ip)
                    with self.assertRaises(ValueError):
                        lidar.configure(mode, config_for(model))
                    self.links[1]['addr_info'][0]['local'] = '10.0.0.1'
                    self.routes = [{'dst': 'default', 'dev': IFACE}]
                    with self.assertRaisesRegex(ValueError, 'default route'):
                        lidar.configure(mode, config_for(model))
                    self.routes.clear()
                    with patch.object(lidar.Path, 'exists', return_value=True), self.assertRaisesRegex(
                            ValueError, 'physical wired'):
                        lidar.configure(mode, config_for(model))
        self.run.assert_not_called()
        self.settings.AddConnection.assert_not_called()
        self.manager.CheckpointCreate.assert_not_called()

    def test_ownership_and_extra_settings_conflicts(self):
        for changes in (dict(id=lidar.NAME, uuid='foreign'), dict(id='zkxs-airy', uuid='foreign'),
                        dict(id='zkxs-lidar', uuid='foreign'),
                        dict(id='user'), {'interface-name': 'eth1'}, dict(master='br0')):
            self.profiles = {'project': self.project}
            self.active = None
            with patch.dict(self.project['connection'], changes):
                self.block()
        for changes in ({'address-data': self.project['ipv4']['address-data'] * 2},
                        {'route-data': [{'dest': '10.0.0.0'}]}, {'gateway': '192.168.1.1'}):
            with patch.dict(self.project['ipv4'], changes):
                self.block()
        self.profiles['second'] = deepcopy(self.project)
        self.block()
        self.settings.AddConnection.assert_not_called()

    def test_unmanaged_live_address_without_active_profile(self):
        self.active = None
        self.profiles.clear()
        self.links[0]['addr_info'] = [{'family': 'inet', 'local': '10.0.0.3', 'prefixlen': 24}]
        self.block()

    def test_project_port_policy_route_or_master_blocks(self):
        self.profiles = {'project': self.project}
        self.active = 'project'
        self.routes.append({'dev': IFACE, 'dst': '10.0.0.0/8', 'table': 101})
        self.block()
        self.routes.pop()
        self.links[0]['master'] = 'br0'
        self.block()

    def legacy(self):
        self.profiles = {'project': self.project}
        self.project['connection']['id'] = 'zkxs-airy'
        self.active = 'project'
        self.links[0]['addr_info'] = [{'family': 'inet', 'local': str(ADDRESS.ip), 'prefixlen': 24}]
        self.links[1]['addr_info'][0]['local'] = '10.0.0.2'
        self.routes = [{'dst': 'default', 'dev': 'wifi', 'gateway': '10.0.0.1'},
                       {'dst': '192.168.1.0/24', 'dev': IFACE, 'metric': lidar.METRIC}]
        self.owner.GetSettings.side_effect = lambda: deepcopy(self.project)
        self.owner.Update.side_effect = lambda old: self.project.update(deepcopy(old))
        self.run.side_effect = self.migrate

    def migrate(self, args, check):
        self.assertTrue(check)
        self.assertEqual(args[args.index('uuid') + 1], lidar.UUID)
        if 'modify' in args:
            self.project['connection']['id'] = args[args.index('connection.id') + 1]
            address = ipaddress.IPv4Interface(args[args.index('ipv4.addresses') + 1])
            self.project['ipv4']['address-data'] = [{'address': str(address.ip), 'prefix': 24}]
        else:
            self.assertIn('up', args)
            self.active = 'project'
            self.links[0]['addr_info'] = [dict(family='inet', prefixlen=24,
                local=self.project['ipv4']['address-data'][0]['address'])]

    def test_previous_project_name(self):
        self.legacy()
        self.project['connection']['id'] = 'zkxs-lidar'
        lidar.parse_config.return_value = (IFACE, ADDRESS)
        lidar.configure('apply', config_for('rs_airy'))
        self.assertEqual(self.project['connection']['id'], lidar.NAME)
        self.assertEqual(self.project['connection']['uuid'], lidar.UUID)
        self.settings.AddConnection.assert_not_called()

    def test_legacy_rename_bidirectional_and_idempotent(self):
        self.legacy()
        for model, target in (('rs_airy', ADDRESS), ('livox_mid360s', MID), ('rs_airy', ADDRESS)):
            lidar.parse_config.return_value = (IFACE, target)
            before = deepcopy(self.project)
            count = self.run.call_count
            lidar.configure('check', config_for(model))
            self.assertEqual(self.project, before)
            self.assertEqual(self.run.call_count, count)
            log = self.log.call_args_list[-2].args[0]
            self.assertIn('saved=' + before['ipv4']['address-data'][0]['address'], log)
            self.assertIn(f'target={target}', log)
            self.assertIn('rename' if count == 0 else 'replace address', log)
            lidar.configure('apply', config_for(model))
            lidar.configure('apply', config_for(model))
            self.assertEqual(self.run.call_count, count + 2)
            self.assertEqual(self.project['connection']['id'], 'aether-lidar')
            self.assertTrue(lidar.same_settings(self.project, target))
            self.assertTrue(lidar.live_address_matches(IFACE, target, self.links, self.routes))
        self.assertEqual(self.project['connection']['uuid'], 'fbfb2c43-9bc8-4270-9eb2-5756d17fa084')
        self.settings.AddConnection.assert_not_called()

    def test_offline_legacy_switch_then_reconnect(self):
        self.legacy()
        self.active, self.carrier = None, False
        self.links[0]['addr_info'].clear()
        self.routes.pop()
        lidar.parse_config.return_value = (IFACE, MID)
        config = config_for('livox_mid360s')
        lidar.configure('apply', config)
        self.assertTrue(lidar.same_settings(self.project, MID))
        self.assertIn('waiting for carrier', self.log.call_args.args[0])
        self.assertEqual(self.run.call_count, 1)
        lidar.configure('apply', config)
        self.assertEqual(self.run.call_count, 1)
        self.carrier = True
        self.routes.append({'dst': '192.168.1.0/24', 'dev': IFACE, 'metric': lidar.METRIC})
        lidar.configure('apply', config)
        self.assertIn('up', self.run.call_args.args[0])
        self.assertTrue(lidar.live_address_matches(IFACE, MID, self.links, self.routes))

    def test_active_legacy_failure_restores_original_name_and_address(self):
        self.legacy()
        old = deepcopy(self.project)
        lidar.parse_config.return_value = (IFACE, MID)
        def fail(args, check):
            self.migrate(args, check)
            if 'modify' in args:
                raise RuntimeError('client disconnected')
        self.run.side_effect = fail
        with self.assertRaisesRegex(ValueError, 'client disconnected.*device rolled back'):
            lidar.configure('apply', config_for('livox_mid360s'))
        self.owner.Update.assert_called_once_with(old)
        self.assertEqual(self.project, old)
        self.manager.CheckpointRollback.assert_called_once()
        self.settings.AddConnection.assert_not_called()

    def test_failed_restore_detected_even_when_checkpoint_succeeds(self):
        self.legacy()
        self.owner.Update.side_effect = None  # NM accepted the call but did not persist it.
        def fail_activation(args, check):
            if 'up' in args:
                raise RuntimeError('activation failed')
            self.migrate(args, check)
        self.run.side_effect = fail_activation
        with self.assertRaisesRegex(ValueError, 'activation failed.*rollback incomplete.*connection settings'):
            lidar.configure('apply', config_for('rs_airy'))
        self.manager.CheckpointDestroy.assert_not_called()

    def test_cold_start_saved_profile_reused_without_writes(self):
        self.legacy()
        self.project['connection']['id'] = lidar.NAME
        self.routes.extend([
            dict(dev=IFACE, dst='192.168.1.102', table='local', type='local'),
            dict(dev=IFACE, dst='192.168.1.255', table=255, type='broadcast')])
        before = deepcopy((self.links, self.routes, self.profiles))
        for mode in ('check', 'apply'):
            lidar.configure(mode, config_for('rs_airy'))
        self.assertEqual(before, (self.links, self.routes, self.profiles))
        self.run.assert_not_called()
        self.manager.CheckpointCreate.assert_not_called()
        self.settings.AddConnection.assert_not_called()
        self.sockets = '0 0 192.168.1.102:22 192.168.1.3:34343'
        self.block()

    def test_connection_or_port_disappears_during_preflight(self):
        self.active = 'unknown'
        self.block()
        self.active = None
        self.links.pop(0)
        self.block()

    def test_carrier_change_rolls_back_and_requires_recheck(self):
        self.legacy()
        old = deepcopy(self.project)
        def unplug(args, check):
            self.migrate(args, check)
            if 'up' in args:
                self.carrier = False
        self.run.side_effect = unplug
        with self.assertRaisesRegex(ValueError, 'carrier changed.*device rolled back'):
            lidar.configure('apply', config_for('rs_airy'))
        self.assertEqual(self.project, old)
        self.manager.CheckpointRollback.assert_called_once()

    def test_external_matching_address_is_still_supported(self):
        self.meta['Flags'] = 8
        self.links[0]['addr_info'] = [{'family': 'inet', 'local': str(ADDRESS.ip), 'prefixlen': 24}]
        lidar.configure('check', {})
        self.links[0]['addr_info'][0]['local'] = '192.168.1.3'
        self.block()

    def test_localized_default_in_run(self):
        self.meta.update(Filename='/run/NetworkManager/system-connections/nm-temp', Flags=2)
        self.dhcp['connection']['id'] = 'Ethernet'
        lidar.configure('check', {})

    def test_dhcp_obtains_address_during_build(self):
        lidar.configure('check', {})
        self.links[0]['addr_info'] = [{'family': 'inet', 'local': '10.2.0.7', 'prefixlen': 24}]
        self.block()

    def block(self):
        with self.assertRaises(ValueError):
            lidar.configure('apply', {})
        self.run.assert_not_called()
        self.manager.CheckpointCreate.assert_not_called()

    def test_same_name_and_priority_are_not_authority(self):
        self.meta['Flags'] = 1
        self.block()
        self.meta.update(Flags=3, Filename='/etc/NetworkManager/system-connections/user')
        self.block()
        self.active = None
        self.block()

    def test_static_profile(self):
        self.dhcp['ipv4']['method'] = 'manual'
        self.block()

    def test_default_business_and_policy_routes(self):
        for dst in ('default', '10.3.0.0/16'):
            self.routes.append({'dev': IFACE, 'dst': dst, 'table': 101})
            self.block()
            self.routes.pop()
        self.v6.append({'dev': IFACE, 'dst': '2001:db8::/64'})
        self.block()

    def test_link_local_tcp(self):
        self.sockets = '0 0 [fe80::1%enP8p1s0]:22 [fe80::2%enP8p1s0]:50000'
        self.block()

    def test_carrier_down_saves_without_activation(self):
        self.carrier = False
        self.active = None
        lidar.configure('apply', {})
        self.settings.AddConnection.assert_called_once()
        self.run.assert_not_called()
        self.assertIn('project', self.profiles)

    def test_failed_create_rolls_back_without_deleting_another_profile(self):
        self.settings.AddConnection.side_effect = RuntimeError('UUID already in use')
        with self.assertRaisesRegex(ValueError, 'UUID already in use.*device rolled back'):
            lidar.configure('apply', {})
        self.run.assert_not_called()
        self.manager.CheckpointRollback.assert_called_once()
        self.manager.CheckpointDestroy.assert_not_called()

    def test_existing_profile_is_updated_without_replacing_uuid(self):
        self.profiles['project'] = self.project
        self.project['ipv4']['route-metric'] = 44
        def modify(args, check):
            self.nmcli(args, check)
            if 'modify' in args:
                self.assertEqual(args[3:5], ['uuid', lidar.UUID])
                self.project['ipv4']['route-metric'] = int(args[args.index('ipv4.route-metric') + 1])
        self.run.side_effect = modify
        lidar.configure('apply', {})
        self.settings.AddConnection.assert_not_called()
        self.assertEqual(self.active, 'project')
        self.manager.CheckpointDestroy.assert_called_once()

    def test_activation_failure_rolls_back_only_own_profile(self):
        def fail(args, check):
            if 'up' in args:
                raise lidar.subprocess.CalledProcessError(1, args)
            self.nmcli(args, check)
        self.run.side_effect = fail
        with self.assertRaisesRegex(ValueError, 'device rolled back'):
            lidar.configure('apply', {})
        self.assertEqual(list(self.profiles), ['dhcp'])
        self.manager.CheckpointRollback.assert_called_once()
        self.manager.CheckpointDestroy.assert_not_called()

    def test_wrong_live_route_rejects_and_reports_rollback_failure(self):
        def change(args, check):
            self.nmcli(args, check)
            if 'up' in args:
                self.routes[-1]['metric'] = 10
        self.run.side_effect = change
        self.manager.CheckpointRollback.return_value = {DEVICE: 3}
        with self.assertRaisesRegex(ValueError, 'expected address and route.*rollback incomplete'):
            lidar.configure('apply', {})
        self.assertEqual(list(self.profiles), ['dhcp'])

    def test_absent_profile_and_dhcp_are_both_supported(self):
        self.active = None
        self.profiles.clear()
        lidar.configure('apply', {})
        self.assertEqual(self.active, 'project')
        self.manager.CheckpointDestroy.assert_called_once()

    def test_default_route_change_rolls_back(self):
        def change(args, check):
            self.nmcli(args, check)
            if 'up' in args:
                self.routes.pop(0)
        self.run.side_effect = change
        with self.assertRaisesRegex(ValueError, 'Default routes changed'):
            lidar.configure('apply', {})
        self.manager.CheckpointRollback.assert_called_once()

    def test_inactive_existing_profile_is_restored_on_failure(self):
        self.profiles['project'] = self.project
        self.project['ipv4']['route-metric'] = 44
        with self.assertRaisesRegex(ValueError, 'did not persist'):
            lidar.configure('apply', {})
        self.owner.Update.assert_called_once_with(self.project)
        self.manager.CheckpointRollback.assert_called_once()
        self.assertIn('project', self.profiles)


if __name__ == '__main__':
    unittest.main()
