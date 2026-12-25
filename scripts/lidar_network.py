"""Check or apply the selected LiDAR's dedicated Jetson Ethernet profile."""

import ipaddress
import json
from pathlib import Path
import re
import shutil
import subprocess
import sys
from contextlib import contextmanager
from typing import NamedTuple


NAME = 'aether-lidar'
LEGACY_NAMES = ('zkxs-lidar', 'zkxs-airy')
UUID = 'fbfb2c43-9bc8-4270-9eb2-5756d17fa084'
METRIC = 32760
NM = 'org.freedesktop.NetworkManager'
NM_GENERATED = 0x02
EXTERNAL = 0x08


def parse_config(config):
    core = config['services']['robot_core']
    env = core['environment']
    iface = env.get('AETHER_LIDAR_HOST_INTERFACE')
    if not iface:
        raise ValueError('Airy and MID-360S require AETHER_LIDAR_HOST_INTERFACE (dedicated Ethernet port)')
    if not isinstance(iface, str) or not re.fullmatch(r'[A-Za-z0-9_][A-Za-z0-9_.-]{0,14}', iface):
        raise ValueError('Invalid AETHER_LIDAR_HOST_INTERFACE')
    if __package__:
        from .vehicle_config import lidar_address
    else:
        from vehicle_config import lidar_address
    return iface, lidar_address(core)


def check_routes(iface, address, links, routes, ipv6_routes, *, isolated=False):
    wanted = str(address.ip)
    for link in links:
        if link['ifname'] == iface and link.get('master'):
            raise ValueError(f'{iface} is attached to a controller')
        for item in link.get('addr_info', []):
            if (link['ifname'] == iface and item['family'] == 'inet6' and
                    not ipaddress.IPv6Address(item['local']).is_link_local):
                raise ValueError(f'{iface} carries an IPv6 address used outside the link.')
            if item['family'] != 'inet':
                continue
            if isolated and link['ifname'] != iface:
                other = ipaddress.IPv4Network((item['local'], item.get('prefixlen', 32)), strict=False)
                if address.network.overlaps(other):
                    raise ValueError(f'MID-360S subnet overlaps {link["ifname"]}: {other}')
            if link['ifname'] != iface and item['local'] == wanted:
                raise ValueError(f'{wanted} is already assigned to {link["ifname"]}.')
    for route in (*routes, *ipv6_routes):
        dst = route.get('dst', 'default')
        uses_iface = route.get('dev') == iface or any(
            hop.get('dev') == iface for hop in route.get('nexthops', []))
        if dst in ('default', '0.0.0.0/0', '::/0') and uses_iface:
            raise ValueError(f'{iface} currently carries a default route.')
        if uses_iface:
            net = ipaddress.ip_network(dst, strict=False)
            if net.version == 6 and (net.is_link_local or net.is_multicast):
                continue
            # NM installs one on-link route plus kernel local/broadcast entries.
            table = route.get('table', 'main')
            if not route.get('gateway') and not route.get('nexthops') and (
                    (table in ('main', 254) and net == address.network) or
                    (table in ('local', 255) and route.get('type') in ('local', 'broadcast')
                     and net.version == 4 and net.subnet_of(address.network))):
                continue
            raise ValueError(f'{iface} carries an unrelated route to {dst}')
    for route in routes:
        if isolated and route.get('dst', 'default') not in ('default', '0.0.0.0/0'):
            network = ipaddress.IPv4Network(route['dst'], strict=False)
            if address.network.overlaps(network) and (
                    route.get('dev') != iface or route.get('nexthops') or route.get('gateway')):
                raise ValueError(f'MID-360S subnet overlaps route {network} outside the dedicated link')
        if route.get('table', 'main') not in ('main', 254):
            continue
        dst = route.get('dst', 'default')
        if dst in ('default', '0.0.0.0/0'):
            continue
        if route.get('dev') == iface:
            continue
        existing = ipaddress.IPv4Network(dst, strict=False)
        if address.network.overlaps(existing) and (existing.prefixlen < address.network.prefixlen or
                existing.prefixlen == address.network.prefixlen and int(route.get('metric', 0)) >= METRIC):
            raise ValueError(f'LiDAR {address.network} would compete with the route {dst} '
                             f'via {route.get("dev", "multipath")} (metric {route.get("metric", 0)}).')


class Port(NamedTuple):
    profile: dict | None
    active: bool
    carrier: bool
    takeover: str | None
    manager: object
    settings: object
    device: str
    connection: object


def generated_dhcp(profile, meta):
    # A localized name and priority -999 are not evidence of ownership.
    con = profile['connection']
    ipv4 = profile.get('ipv4', {})
    flags = int(meta['Flags'])
    filename = str(meta['Filename'])
    return (bool(flags & NM_GENERATED) and not (flags & EXTERNAL) and
            (not filename or filename.startswith('/run/NetworkManager/')) and
            con['type'] == '802-3-ethernet' and not con.get('master') and
            not con.get('controller') and ipv4.get('method') == 'auto' and
            not any(ipv4.get(k) for k in ('addresses', 'address-data', 'gateway',
                                         'routes', 'route-data', 'routing-rules', 'dns', 'dns-data')))


def check_idle_dhcp(iface, links, routes, ipv6_routes):
    # check_routes already rejected global IPv6 addresses and default routes.
    for link in links:
        if link['ifname'] == iface and (link.get('master') or any(
                item['family'] == 'inet' for item in link.get('addr_info', []))):
            raise ValueError(f'{iface} is in use (IPv4 address or controller).')
    for route in (*routes, *ipv6_routes):
        if route.get('dev') != iface and not any(
                hop.get('dev') == iface for hop in route.get('nexthops', [])):
            continue
        dst = route.get('dst', 'default')
        if ':' in dst:
            network = ipaddress.IPv6Network(dst, strict=False)
            if network.is_link_local or network.is_multicast:
                continue
        raise ValueError(f'{iface} has an existing route to {dst}.')


def network_manager(iface, address, links, routes, ipv6_routes):
    import dbus

    if not any(link['ifname'] == iface for link in links):
        raise ValueError(f'{iface} is missing from the host interface snapshot')
    bus = dbus.SystemBus()
    def obj(path):
        return bus.get_object(NM, path)
    def props(path, kind):
        return dbus.Interface(obj(path), dbus.PROPERTIES_IFACE).GetAll(NM + kind)

    root = '/org/freedesktop/NetworkManager'
    manager = dbus.Interface(obj(root), NM)
    device = manager.GetDeviceByIpIface(iface)
    dev = props(device, '.Device')
    if dev['DeviceType'] != 1 or not dev['Real'] or not dev['Managed']:
        raise ValueError(f'{iface} must be a managed, physical Ethernet device.')
    sysnet = Path('/sys/class/net') / iface
    if not (sysnet / 'device').exists() or (sysnet / 'wireless').exists():
        raise ValueError(f'{iface} is not a physical wired port.')
    active = dev['ActiveConnection']
    current = props(active, '.Connection.Active')['Connection'] if active != '/' else None
    settings = dbus.Interface(obj(root + '/Settings'), NM + '.Settings')
    owned = owner = None
    active_owned = False
    takeover = None
    paths = settings.ListConnections()
    if current is not None and current not in paths:
        raise ValueError(f'{iface} active connection cannot be verified')
    for path in paths:
        connection = dbus.Interface(obj(path), NM + '.Settings.Connection')
        profile = connection.GetSettings()
        con = profile['connection']
        if con['uuid'] == UUID or con['id'] in (NAME, *LEGACY_NAMES):
            if (owned is not None or con['uuid'] != UUID or con['id'] not in (NAME, *LEGACY_NAMES)
                    or con['type'] != '802-3-ethernet' or con.get('master') or con.get('controller')
                    or con.get('interface-name') != iface):
                raise ValueError(f'{con["id"]} name/UUID is already used by another profile or interface.')
            owned, owner = profile, connection
            meta = props(path, '.Settings.Connection')
            if not str(meta['Filename']).startswith('/etc/NetworkManager/system-connections/') or meta['Unsaved']:
                raise ValueError(f'{NAME} is not a saved project profile in /etc/NetworkManager/system-connections/.')
            ipv4 = profile.get('ipv4', {})
            if (len(ipv4.get('address-data', [])) != 1 or ipv4.get('method') != 'manual'
                    or any(ipv4.get(k) for k in ('gateway', 'routes', 'route-data', 'dns', 'dns-data',
                                                 'routing-rules'))
                    or profile.get('ipv6', {}).get('method') != 'disabled'):
                raise ValueError(f'{iface} has additional or unmanaged profile settings')
            active_owned = current == path
            continue
        if current != path and not (con.get('interface-name') == iface or
                                    path in dev['AvailableConnections']):
            continue
        meta = props(path, '.Settings.Connection')
        filename = str(meta['Filename'])
        transient = not filename or filename.startswith('/run/NetworkManager/')
        if current == path:
            if generated_dhcp(profile, meta):
                check_idle_dhcp(iface, links, routes, ipv6_routes)
                takeover = con['id']
                continue
            # NM may expose a temporary kernel address as an external profile.
            if not (transient and meta['Flags'] & EXTERNAL):
                raise ValueError(f'{iface} already uses another active profile ({con["id"]}).')
            ips = [item for link in links if link['ifname'] == iface for item in link.get('addr_info', [])
                   if item['family'] == 'inet']
            if any(item['local'] != str(address.ip) or item['prefixlen'] != address.network.prefixlen
                   for item in ips):
                raise ValueError(f'{iface} carries a different external IPv4 configuration.')
        elif not transient:
            raise ValueError(f'{iface} is assigned to persistent profile {con["id"]}.')
    carrier = bool(props(device, '.Device.Wired')['Carrier'])
    # A model change replaces the one managed receiver address. Do not remove
    # a secondary address added to the running profile by another administrator.
    live = {(item['local'], item['prefixlen']) for link in links if link['ifname'] == iface
            for item in link.get('addr_info', []) if item['family'] == 'inet'}
    if active_owned:
        known = {(item['address'], item['prefix']) for item in owned['ipv4']['address-data']}
    elif current is not None and takeover is None:
        known = {(str(address.ip), address.network.prefixlen)}  # matching external address
    else:
        known = set()
    if live - known:
        raise ValueError(f'{iface} carries additional or unmanaged IPv4 addresses')
    # Include IPv6 link-local sessions even when no IPv4 address is assigned.
    sockets = subprocess.check_output(['ss', '-Htn', 'state', 'established'], text=True)
    if f'%{iface}]' in sockets or any(
            re.search(r'(?<![0-9.])' + re.escape(ip) + r'(?:%[^ ]+)?\]?:', sockets)
            for ip, _ in live):
        raise ValueError(f'{iface} has an established TCP connection')
    return Port(owned, active_owned, carrier, takeover, manager, settings, device, owner)


def same_settings(profile, address):
    if profile is None:
        return False
    con, ipv4, ipv6 = (profile.get(key, {}) for key in ('connection', 'ipv4', 'ipv6'))
    addresses = [(item.get('address'), item.get('prefix')) for item in ipv4.get('address-data', [])]
    return (con.get('id') == NAME and bool(con.get('autoconnect', True)) and con.get('autoconnect-priority') == 999 and
            ipv4.get('method') == 'manual' and ipv4.get('route-metric') == METRIC and
            ipv4.get('route-table') == 254 and ipv4.get('never-default') and not ipv4.get('gateway') and
            not ipv4.get('route-data') and not ipv4.get('dns') and
            addresses == [(str(address.ip), address.network.prefixlen)] and
            ipv6.get('method') == 'disabled')


def live_address_matches(iface, address, links, routes):
    addresses = [(item['local'], item['prefixlen']) for link in links if link['ifname'] == iface
                 for item in link.get('addr_info', []) if item['family'] == 'inet']
    prefix = address.network.prefixlen
    return addresses == [(str(address.ip), prefix)] and (prefix == 32 or any(
        route.get('table', 'main') in ('main', 254) and
        route.get('dev') == iface and route.get('dst') == str(address.network) and
        int(route.get('metric', 0)) == METRIC for route in routes))


def snapshot():
    links = json.loads(subprocess.check_output(['ip', '-j', 'address', 'show']))
    routes = json.loads(subprocess.check_output(['ip', '-j', '-4', 'route', 'show', 'table', 'all']))
    ipv6_routes = json.loads(subprocess.check_output(['ip', '-j', '-6', 'route', 'show', 'table', 'all']))
    return links, routes, ipv6_routes


def default_routes(routes, ipv6_routes):
    return sorted((family, str(r.get('table', 'main')), r.get('dev', ''), r.get('gateway', ''),
                   r.get('metric', 0), json.dumps(r.get('nexthops', []), sort_keys=True))
                  for family, entries in ((4, routes), (6, ipv6_routes)) for r in entries
                  if r.get('dst', 'default') in ('default', '0.0.0.0/0', '::/0'))


def new_profile(iface, address):
    # Jammy's nmcli rejects connection.uuid even on "connection add".
    # Supply the immutable UUID in the original, persistent D-Bus profile.
    import dbus

    return {
        'connection': {
            'id': NAME, 'uuid': UUID, 'type': '802-3-ethernet', 'interface-name': iface,
            'autoconnect': True, 'autoconnect-priority': dbus.Int32(999),
        },
        '802-3-ethernet': {},
        'ipv4': {
            'method': 'manual', 'never-default': True,
            'route-table': dbus.UInt32(254), 'route-metric': dbus.Int64(METRIC),
            'address-data': dbus.Array([{
                'address': str(address.ip), 'prefix': dbus.UInt32(address.network.prefixlen),
            }], signature='a{sv}'),
        },
        'ipv6': {'method': 'disabled'},
    }


@contextmanager
def apply_settings(port, iface, address, changed):
    # Checkpoint only the selected device. Never use global DELETE_NEW_CONNECTIONS.
    checkpoint = port.manager.CheckpointCreate([port.device], 90, 0)
    written = False
    try:
        if port.profile is None:
            port.settings.AddConnection(new_profile(iface, address))
            written = True
        elif changed:
            # A client-side failure can occur after NM has committed the update.
            written = True
            subprocess.run(['nmcli', 'connection', 'modify', 'uuid', UUID,
                            'connection.id', NAME,
                            'connection.autoconnect', 'yes', 'connection.autoconnect-priority', '999',
                            'ipv4.method', 'manual', 'ipv4.addresses', str(address), 'ipv4.never-default', 'yes',
                            'ipv4.route-table', '254', 'ipv4.route-metric', str(METRIC), 'ipv6.method', 'disabled',
                            'ipv4.gateway', '', 'ipv4.routes', '', 'ipv4.dns', ''], check=True)
        yield
        port.manager.CheckpointDestroy(checkpoint)
    except Exception as error:
        failures = []
        # Checkpoints alone do not cover newly created or previously inactive profiles.
        try:
            if written and port.profile is None:
                subprocess.run(['nmcli', 'connection', 'delete', 'uuid', UUID], check=True)
            elif written:
                port.connection.Update(port.profile)
        except Exception as cleanup:
            failures.append(str(cleanup))
        try:
            result = port.manager.CheckpointRollback(checkpoint)
            if result.get(port.device) != 0:
                failures.append(f'checkpoint result {result}')
        except Exception as rollback:
            failures.append(str(rollback))
        if written and port.profile is not None:
            try:
                restored = port.connection.GetSettings()
                for section, keys in (
                        ('connection', ('id', 'uuid', 'interface-name', 'autoconnect', 'autoconnect-priority')),
                        ('ipv4', ('method', 'address-data', 'route-table', 'route-metric', 'never-default')),
                        ('ipv6', ('method',))):
                    if any(restored[section].get(k) != port.profile[section].get(k) for k in keys):
                        failures.append(f'{section} settings differ after rollback')
            except Exception as verify:
                failures.append(f'cannot verify rollback: {verify}')
        outcome = 'rollback incomplete: ' + ', '.join(failures) if failures else 'device rolled back'
        raise ValueError(f'{iface}: {error}; {outcome}.') from error


def configure(mode, config):
    if mode not in ('check', 'apply'):
        raise ValueError('Expected check or apply.')
    iface, address = parse_config(config)
    if not shutil.which('nmcli'):
        raise ValueError('NetworkManager nmcli is required for a configured LiDAR port.')
    links, routes, ipv6_routes = snapshot()
    isolated = config.get('services', {}).get('robot_core', {}).get(
        'environment', {}).get('AETHER_LIDAR_MODEL') == 'livox_mid360s'
    check_routes(iface, address, links, routes, ipv6_routes, isolated=isolated)
    port = network_manager(iface, address, links, routes, ipv6_routes)
    if port.takeover is not None:
        print(f'[WARN] LiDAR {iface}: unused NetworkManager-generated DHCP profile '
              f'({port.takeover}); deployment will activate {NAME} ({address}) when connected.')
    changed = not same_settings(port.profile, address)
    activate = port.carrier and (not port.active or changed or not live_address_matches(iface, address, links, routes))
    current = 'none'
    actions = []
    if port.profile is None:
        actions.append('create')
    else:
        old = port.profile['ipv4']['address-data'][0]
        current = f'{old["address"]}/{old["prefix"]}'
        previous = port.profile['connection']['id']
        if previous in LEGACY_NAMES:
            actions.append(f'rename {previous} to {NAME} (same UUID)')
        if current != str(address):
            actions.append('replace address')
        elif changed and not actions:
            actions.append('update settings')
    if activate:
        actions.append('activate')
    live = [f'{item["local"]}/{item["prefixlen"]}' for link in links if link['ifname'] == iface
            for item in link.get('addr_info', []) if item['family'] == 'inet']
    print(f'[INFO] LiDAR {iface}: saved={current}, live={",".join(live) or "none"}, '
          f'target={address}, action={", ".join(actions) or "unchanged"}, '
          f'carrier={"up" if port.carrier else "down; waiting for carrier"}.')
    if mode == 'check':
        print(f'[PASS] LiDAR host port {iface}: {address}, Ethernet metric {METRIC}.')
        return
    if changed or activate:
        with apply_settings(port, iface, address, changed):
            if activate:
                subprocess.run(['nmcli', '--wait', '20', 'connection', 'up', 'uuid', UUID,
                                'ifname', iface], check=True)
            after = snapshot()
            check_routes(iface, address, *after, isolated=isolated)
            saved = network_manager(iface, address, *after)
            if not same_settings(saved.profile, address):
                raise ValueError(f'{NAME} did not persist the requested settings.')
            if saved.carrier != port.carrier:
                raise ValueError(f'{iface} carrier changed during configuration; retry.')
            if saved.carrier and not (saved.active and live_address_matches(iface, address, *after[:2])):
                raise ValueError(f'{iface} did not acquire the expected address and route.')
            if default_routes(*after[1:]) != default_routes(routes, ipv6_routes):
                raise ValueError('Default routes changed during LiDAR configuration.')
    status = 'active' if port.carrier else 'saved; waiting for carrier'
    print(f'[PASS] LiDAR {NAME} on {iface}: {address}, {status}.')


if __name__ == '__main__':
    try:
        mode, filename = sys.argv[1:]
        if mode not in ('check', 'apply'):
            raise ValueError('Expected check or apply.')
        with open(filename, encoding='utf-8') as stream:
            configure(mode, json.load(stream))
    except (ImportError, OSError, ValueError, KeyError, subprocess.CalledProcessError) as error:
        sys.exit(f'[BLOCK] LiDAR host network: {error}')
    except Exception as error:
        # Keep imports lazy so configuration validation does not require D-Bus.
        if not type(error).__module__.startswith('dbus'):
            raise
        sys.exit(f'[BLOCK] LiDAR NetworkManager: {error}')
