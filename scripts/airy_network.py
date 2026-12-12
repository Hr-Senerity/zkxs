"""Configure the optional, receive-side Airy Ethernet address on the Jetson host."""

import ipaddress
import json
from pathlib import Path
import re
import shutil
import subprocess
import sys


NAME = 'zkxs-airy'
UUID = 'fbfb2c43-9bc8-4270-9eb2-5756d17fa084'
METRIC = 32760
NM = 'org.freedesktop.NetworkManager'


def parse_config(config):
    settings = config['x-zkxs-airy']
    iface, cidr = settings['interface'], settings['cidr']
    if iface == '' and cidr == '':
        return None
    if not (re.fullmatch(r'[A-Za-z0-9_][A-Za-z0-9_.-]{0,14}', iface) and
            re.fullmatch(r'[0-9.]+/[0-9]{1,2}', cidr)):
        raise ValueError('Set both ZKXS_AIRY_HOST_INTERFACE and ZKXS_AIRY_HOST_CIDR (IPv4/prefix).')
    address = ipaddress.IPv4Interface(cidr)
    net, ip = address.network, address.ip
    if (net.prefixlen == 0 or ip.is_loopback or ip.is_multicast or ip.is_reserved or
            ip.is_link_local or int(ip) >> 24 == 0 or
            net.prefixlen < 31 and ip in (net.network_address, net.broadcast_address)):
        raise ValueError(f'Airy requires a usable unicast host address, got {cidr}.')
    return iface, address


def check_routes(iface, address, links, routes, ipv6_routes):
    wanted = str(address.ip)
    for link in links:
        for item in link.get('addr_info', []):
            if (link['ifname'] == iface and item['family'] == 'inet6' and
                    not ipaddress.IPv6Address(item['local']).is_link_local):
                raise ValueError(f'{iface} carries an IPv6 address used outside the link.')
            if item['family'] != 'inet':
                continue
            if link['ifname'] != iface and item['local'] == wanted:
                raise ValueError(f'{wanted} is already assigned to {link["ifname"]}.')
    for route in (*routes, *ipv6_routes):
        dst = route.get('dst', 'default')
        uses_iface = route.get('dev') == iface or any(
            hop.get('dev') == iface for hop in route.get('nexthops', []))
        if dst in ('default', '0.0.0.0/0', '::/0') and uses_iface:
            raise ValueError(f'{iface} currently carries a default route.')
    for route in routes:
        dst = route.get('dst', 'default')
        if dst in ('default', '0.0.0.0/0'):
            continue
        if route.get('dev') == iface:
            continue
        existing = ipaddress.IPv4Network(dst, strict=False)
        if address.network.overlaps(existing) and (existing.prefixlen < address.network.prefixlen or
                existing.prefixlen == address.network.prefixlen and int(route.get('metric', 0)) >= METRIC):
            raise ValueError(f'Airy {address.network} would compete with the route {dst} '
                             f'via {route.get("dev", "multipath")} (metric {route.get("metric", 0)}).')


def network_manager(iface, address, links):
    import dbus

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
    owned = None
    active_owned = False
    for path in settings.ListConnections():
        profile = dbus.Interface(obj(path), NM + '.Settings.Connection').GetSettings()
        con = profile['connection']
        if con['uuid'] == UUID or con['id'] == NAME:
            if (con['uuid'] != UUID or con['id'] != NAME or con['type'] != '802-3-ethernet'
                    or con.get('interface-name') != iface):
                raise ValueError(f'{NAME} name/UUID is already used by another profile or interface.')
            owned = profile
            meta = props(path, '.Settings.Connection')
            if not str(meta['Filename']).startswith('/etc/NetworkManager/system-connections/') or meta['Unsaved']:
                raise ValueError(f'{NAME} is not a saved project profile in /etc/NetworkManager/system-connections/.')
            active_owned = current == path
            continue
        if current != path and not (con.get('interface-name') == iface or
                                    path in dev['AvailableConnections']):
            continue
        meta = props(path, '.Settings.Connection')
        filename = str(meta['Filename'])
        transient = not filename or filename.startswith('/run/NetworkManager/')
        # NM may expose a temporary kernel address as an externally generated profile.
        if current == path:
            if not (transient and meta['Flags'] & 8):
                raise ValueError(f'{iface} already uses another active profile ({con["id"]}).')
            ips = [item for link in links if link['ifname'] == iface for item in link.get('addr_info', [])
                   if item['family'] == 'inet']
            if any(item['local'] != str(address.ip) or item['prefixlen'] != address.network.prefixlen
                   for item in ips):
                raise ValueError(f'{iface} carries a different external IPv4 configuration.')
        elif not transient:
            raise ValueError(f'{iface} is assigned to persistent profile {con["id"]}.')
    return owned, active_owned, bool(props(device, '.Device.Wired')['Carrier'])


def same_settings(profile, address):
    if profile is None:
        return False
    con, ipv4, ipv6 = (profile.get(key, {}) for key in ('connection', 'ipv4', 'ipv6'))
    addresses = [(item.get('address'), item.get('prefix')) for item in ipv4.get('address-data', [])]
    return (bool(con.get('autoconnect', True)) and con.get('autoconnect-priority') == 999 and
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
        route.get('dev') == iface and route.get('dst') == str(address.network) and
        int(route.get('metric', 0)) == METRIC for route in routes))


def configure(mode, config):
    pair = parse_config(config)
    if pair is None:
        return
    iface, address = pair
    if not shutil.which('nmcli'):
        raise ValueError('NetworkManager nmcli is required for a configured Airy port.')
    links = json.loads(subprocess.check_output(['ip', '-j', 'address', 'show']))
    routes = json.loads(subprocess.check_output(['ip', '-j', '-4', 'route', 'show', 'table', 'main']))
    ipv6_routes = json.loads(subprocess.check_output(['ip', '-j', '-6', 'route', 'show', 'table', 'all']))
    check_routes(iface, address, links, routes, ipv6_routes)
    owned, active, carrier = network_manager(iface, address, links)
    if mode == 'check':
        print(f'[PASS] Airy host port {iface}: {address}, Ethernet metric {METRIC}, '
              f'carrier {"up" if carrier else "down"}.')
        return
    changed = not same_settings(owned, address)
    settings = ['connection.autoconnect', 'yes', 'connection.autoconnect-priority', '999',
                'ipv4.method', 'manual', 'ipv4.addresses', str(address), 'ipv4.never-default', 'yes',
                'ipv4.route-table', '254', 'ipv4.route-metric', str(METRIC), 'ipv6.method', 'disabled']
    if owned is None:
        subprocess.run(['nmcli', 'connection', 'add', 'type', 'ethernet', 'ifname', iface,
                        'con-name', NAME, 'connection.uuid', UUID, *settings], check=True)
    elif changed:
        subprocess.run(['nmcli', 'connection', 'modify', 'uuid', UUID, *settings,
                        'ipv4.gateway', '', 'ipv4.routes', '', 'ipv4.dns', ''], check=True)
    if carrier and (not active or changed or not live_address_matches(iface, address, links, routes)):
        try:
            subprocess.run(['nmcli', '--wait', '20', 'connection', 'up', 'uuid', UUID,
                            'ifname', iface], check=True)
        except subprocess.CalledProcessError as error:
            raise ValueError(f'{NAME} is saved for autoconnect, but activation on {iface} failed. '
                             'Check cable and device status, then retry the full deployment.') from error
    status = 'active' if carrier else 'saved; waiting for carrier'
    print(f'[PASS] Airy {NAME} on {iface}: {address}, {status}.')


if __name__ == '__main__':
    try:
        mode, filename = sys.argv[1:]
        if mode not in ('check', 'apply'):
            raise ValueError('Expected check or apply.')
        with open(filename, encoding='utf-8') as stream:
            configure(mode, json.load(stream))
    except (ImportError, OSError, ValueError, KeyError, subprocess.CalledProcessError) as error:
        sys.exit(f'[BLOCK] Airy host network: {error}')
    except Exception as error:
        # dbus is optional for unconfigured deployments, including during import.
        if not type(error).__module__.startswith('dbus'):
            raise
        sys.exit(f'[BLOCK] Airy NetworkManager: {error}')
