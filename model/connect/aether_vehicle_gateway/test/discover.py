"""Independent mDNS/DNS-SD test for a host on the vehicle's subnet."""

import argparse
import socket
import struct
import time


SERVICE = '_aether-robot._tcp.local'
MULTICAST = ('224.0.0.251', 5353)


def name(data, offset, depth=0):
    if depth == 16:
        raise ValueError('Compressed DNS name is too deep')
    labels = []
    while True:
        count = data[offset]
        if count == 0:
            return '.'.join(labels), offset + 1
        if (count & 0xc0) == 0xc0:
            target = ((count & 0x3f) << 8) | data[offset + 1]
            labels.append(name(data, target, depth + 1)[0])
            return '.'.join(labels), offset + 2
        if count > 63:
            raise ValueError('Invalid DNS label')
        labels.append(data[offset + 1:offset + count + 1].decode())
        offset += count + 1


def query(sock, target, kind):
    wire = b''.join(bytes([len(x.encode())]) + x.encode() for x in target.split('.')) + b'\0'
    hdr = struct.pack('!6H', 1, 0, 1, 0, 0, 0)
    sock.sendto(hdr + wire + struct.pack('!HH', kind, 1), MULTICAST)


def records(data):
    _, flags, questions, answers, authority, additional = struct.unpack_from('!6H', data)
    if not flags & 0x8000:
        return
    offset = 12
    for _ in range(questions):
        _, offset = name(data, offset)
        offset += 4
    for _ in range(answers + authority + additional):
        owner, offset = name(data, offset)
        kind, cls, ttl, count = struct.unpack_from('!HHIH', data, offset)
        start = offset + 10
        offset = start + count
        if offset > len(data) or not ttl or cls & 0x7fff != 1:
            continue
        if kind == 12:
            value = name(data, start)[0]
        elif kind == 33:
            value = (struct.unpack_from('!H', data, start + 4)[0],
                     name(data, start + 6)[0])
        elif kind == 16:
            value = {}
            at = start
            while at < offset:
                size = data[at]
                part = data[at + 1:at + 1 + size].decode()
                if '=' in part:
                    key, text = part.split('=', 1)
                    value[key] = text
                at += size + 1
        elif kind == 1 and count == 4:
            value = socket.inet_ntoa(data[start:offset])
        else:
            continue
        yield owner, kind, value, ttl


def discover(interface, vehicle):
    found = {}
    deadline = time.monotonic() + 12
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind((interface, 0))
        sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(interface))
        sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 255)
        sock.settimeout(.35)
        while time.monotonic() < deadline:
            query(sock, SERVICE, 12)
            try:
                data, sender = sock.recvfrom(9000)
                assert sender[1] == 5353
                for owner, kind, value, ttl in records(data):
                    found[owner.lower(), kind] = (value, ttl)
            except (socket.timeout, ValueError, UnicodeDecodeError, struct.error, IndexError):
                continue
            ptr = found.get((SERVICE, 12))
            if not ptr:
                continue
            instance = ptr[0]
            txt = found.get((instance.lower(), 16))
            srv = found.get((instance.lower(), 33))
            if not txt:
                query(sock, instance, 16)
            elif txt[0].get('id') != vehicle:
                continue
            if not srv:
                query(sock, instance, 33)
                continue
            port, host = srv[0]
            addr = found.get((host.lower(), 1))
            if not addr:
                query(sock, host, 1)
            elif txt:
                assert txt[0]['api'] == '1'
                return instance, host, addr[0], port, min(ptr[1], txt[1], srv[1], addr[1])
    raise AssertionError('No matching mDNS candidate on this subnet')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--interface-ip', required=True)
    parser.add_argument('--vehicle', required=True)
    parser.add_argument('--expect-address', required=True)
    parser.add_argument('--expect-port', required=True, type=int)
    args = parser.parse_args()
    instance, host, ip, port, ttl = discover(args.interface_ip, args.vehicle)
    assert (ip, port) == (args.expect_address, args.expect_port)
    with socket.create_connection((ip, port), timeout=3):
        pass
    print(f'PASS mDNS PTR/SRV/TXT/A {instance} {host} {ip}:{port} TTL={ttl}s')


if __name__ == '__main__':
    main()
