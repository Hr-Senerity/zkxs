"""Airy host-network regression tests. No real D-Bus, sockets or interface changes."""

import ipaddress
import json
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from scripts import airy_network as airy

IFACE = 'enP8p1s0'
DEVICE = '/devices/1'
ADDRESS = ipaddress.IPv4Interface('192.168.1.102/24')


class AiryNetworkTest(unittest.TestCase):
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
        self.project = {'connection': dict(self.dhcp['connection'], id=airy.NAME, uuid=airy.UUID),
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
        self.enter(patch.object(airy.Path, 'exists', lambda path: path.name == 'device'))
        self.enter(patch.object(airy.shutil, 'which', return_value='nmcli'))
        self.enter(patch.object(airy, 'parse_config', return_value=(IFACE, ADDRESS)))
        self.sockets = ''
        self.enter(patch.object(airy.subprocess, 'check_output', side_effect=self.query))
        self.run = self.enter(patch.object(airy.subprocess, 'run', side_effect=self.nmcli))
        self.enter(patch('builtins.print'))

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
        if name == airy.NM:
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
        self.assertEqual(profile['connection']['uuid'], airy.UUID)
        self.assertEqual(profile['connection']['id'], airy.NAME)
        self.assertEqual(profile['connection']['interface-name'], IFACE)
        self.assertEqual(profile['connection']['type'], '802-3-ethernet')
        self.assertTrue(profile['connection']['autoconnect'])
        self.assertTrue(airy.same_settings(profile, ADDRESS))
        self.profiles['project'] = self.owner.GetSettings.return_value = profile
        return 'project'

    def nmcli(self, args, check):
        self.assertTrue(check)
        self.assertIn(airy.UUID, args)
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

    def test_generated_dhcp_read_only_check_then_apply_twice(self):
        airy.configure('check', {})
        self.run.assert_not_called()
        self.settings.AddConnection.assert_not_called()
        self.manager.CheckpointCreate.assert_not_called()
        airy.configure('apply', {})
        airy.configure('apply', {})
        self.settings.AddConnection.assert_called_once()
        self.assertEqual(self.run.call_count, 1)
        self.manager.CheckpointCreate.assert_called_once_with([DEVICE], 90, 0)
        self.manager.CheckpointDestroy.assert_called_once()
        self.assertEqual(self.active, 'project')
        self.assertIn('dhcp', self.profiles)

    def test_no_interface_selected_skips_all_network_writes(self):
        airy.parse_config.return_value = None
        airy.configure('apply', {})
        self.run.assert_not_called()
        self.manager.GetDeviceByIpIface.assert_not_called()

    def test_external_matching_address_is_still_supported(self):
        self.meta['Flags'] = 8
        self.links[0]['addr_info'] = [{'family': 'inet', 'local': str(ADDRESS.ip), 'prefixlen': 24}]
        airy.configure('check', {})
        self.links[0]['addr_info'][0]['local'] = '192.168.1.3'
        self.block()

    def test_localized_default_in_run(self):
        self.meta.update(Filename='/run/NetworkManager/system-connections/nm-temp', Flags=2)
        self.dhcp['connection']['id'] = 'Ethernet'
        airy.configure('check', {})

    def test_dhcp_obtains_address_during_build(self):
        airy.configure('check', {})
        self.links[0]['addr_info'] = [{'family': 'inet', 'local': '10.2.0.7', 'prefixlen': 24}]
        self.block()

    def block(self):
        with self.assertRaises(ValueError):
            airy.configure('apply', {})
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
        airy.configure('apply', {})
        self.settings.AddConnection.assert_called_once()
        self.run.assert_not_called()
        self.assertIn('project', self.profiles)

    def test_failed_create_rolls_back_without_deleting_another_profile(self):
        self.settings.AddConnection.side_effect = RuntimeError('UUID already in use')
        with self.assertRaisesRegex(ValueError, 'UUID already in use.*device rolled back'):
            airy.configure('apply', {})
        self.run.assert_not_called()
        self.manager.CheckpointRollback.assert_called_once()
        self.manager.CheckpointDestroy.assert_not_called()

    def test_existing_profile_is_updated_without_replacing_uuid(self):
        self.profiles['project'] = self.project
        self.project['ipv4']['route-metric'] = 44
        def modify(args, check):
            self.nmcli(args, check)
            if 'modify' in args:
                self.assertEqual(args[3:5], ['uuid', airy.UUID])
                self.project['ipv4']['route-metric'] = int(args[args.index('ipv4.route-metric') + 1])
        self.run.side_effect = modify
        airy.configure('apply', {})
        self.settings.AddConnection.assert_not_called()
        self.assertEqual(self.active, 'project')
        self.manager.CheckpointDestroy.assert_called_once()

    def test_activation_failure_rolls_back_only_own_profile(self):
        def fail(args, check):
            if 'up' in args:
                raise airy.subprocess.CalledProcessError(1, args)
            self.nmcli(args, check)
        self.run.side_effect = fail
        with self.assertRaisesRegex(ValueError, 'device rolled back'):
            airy.configure('apply', {})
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
            airy.configure('apply', {})
        self.assertEqual(list(self.profiles), ['dhcp'])

    def test_absent_profile_and_dhcp_are_both_supported(self):
        self.active = None
        self.profiles.clear()
        airy.configure('apply', {})
        self.assertEqual(self.active, 'project')
        self.manager.CheckpointDestroy.assert_called_once()

    def test_default_route_change_rolls_back(self):
        def change(args, check):
            self.nmcli(args, check)
            if 'up' in args:
                self.routes.pop(0)
        self.run.side_effect = change
        with self.assertRaisesRegex(ValueError, 'Default routes changed'):
            airy.configure('apply', {})
        self.manager.CheckpointRollback.assert_called_once()

    def test_inactive_existing_profile_is_restored_on_failure(self):
        self.profiles['project'] = self.project
        self.project['ipv4']['route-metric'] = 44
        with self.assertRaisesRegex(ValueError, 'did not persist'):
            airy.configure('apply', {})
        self.owner.Update.assert_called_once_with(self.project)
        self.manager.CheckpointRollback.assert_called_once()
        self.assertIn('project', self.profiles)


if __name__ == '__main__':
    unittest.main()
