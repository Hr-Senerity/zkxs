"""Publish only the successfully bound IPv4 addresses reported by the V1 gateway."""
import hashlib
import ipaddress
import json
from pathlib import Path
import signal
import socket
import sys
import time

import dbus


AVAHI = 'org.freedesktop.Avahi'
SERVER = AVAHI + '.Server'
ENTRY_GROUP = AVAHI + '.EntryGroup'
IPV4 = 0


def bound_addresses(path, port):
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as reader:
            reader.settimeout(.5)
            reader.connect(str(path))
            with reader.makefile('rb') as stream:
                line = stream.readline(65536)
        status = json.loads(line)
        if status['port'] != port:
            return set()
        return {(int(item['interface']), str(ipaddress.IPv4Address(item['address'])))
                for item in status['addresses'] if int(item['interface']) > 0}
    except (OSError, ValueError, TypeError, KeyError):
        return set()


def advertise(bus, server, interface, address, port, vehicle, name):
    suffix = hashlib.sha256(f'{vehicle}/{port}/{address}'.encode()).hexdigest()[:16]
    hostname = f'aether-{suffix}.local'
    group = dbus.Interface(bus.get_object(AVAHI, server.EntryGroupNew()), ENTRY_GROUP)
    try:
        # Publish a dedicated A record on this link. The host-wide Avahi hostname
        # may resolve to other addresses on the same interface.
        group.AddAddress(interface, IPV4, 16, hostname, address, signature='iiuss')
        txt = [dbus.ByteArray(field.encode()) for field in (f'id={vehicle}', 'api=1', f'name={name}')]
        group.AddService(interface, IPV4, 0, f'Aether {vehicle[:32]} {suffix}',
                         '_aether-robot._tcp', '', hostname, port, txt, signature='iiussssqaay')
        group.Commit()
    except dbus.DBusException:
        group.Free()
        raise
    return group


def run(path, port, vehicle, name):
    running = True

    def stop(*_):
        nonlocal running
        running = False

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    while running:
        groups = {}
        try:
            bus = dbus.SystemBus(private=True)
            try:
                server = dbus.Interface(bus.get_object(AVAHI, '/'), SERVER)
                while running:
                    server.GetState()
                    desired = bound_addresses(path, port)
                    for key in groups.keys() - desired:
                        groups.pop(key).Free()
                    for key, group in list(groups.items()):
                        if group.GetState() in (3, 4):
                            groups.pop(key).Free()
                    for key in desired - groups.keys():
                        try:
                            groups[key] = advertise(bus, server, *key, port, vehicle, name)
                        except dbus.DBusException as error:
                            print(f'Avahi could not advertise {key[1]}: {error}',
                                  file=sys.stderr, flush=True)
                    time.sleep(.75)
            finally:
                # Dropping the private connection frees only our registered records.
                bus.close()
        except dbus.DBusException as error:
            print(f'Gateway discovery waiting for Avahi: {error}', file=sys.stderr, flush=True)
            time.sleep(3)


if __name__ == '__main__':
    root, port, vehicle, name = sys.argv[1:]
    run(Path(root) / 'discovery.sock', int(port), vehicle, name)
