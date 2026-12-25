"""Exercise the real gateway and archive transfer in a local-only Jetson ROS domain."""

import argparse
import base64
import time
from contextlib import ExitStack, closing
import hashlib
import json
import os
from pathlib import Path
import struct
import subprocess

from client import Client, Connection
from live_gateway import clean_identity, fixture_session, setup_identity, stop, wait_https


def source_bundle(directory, marker=b'metric-map-fixture'):
    files = {
        'mola.mm': marker,
        'mola.simplemap': b'keyframe-map-fixture',
        'map.yaml': (b'image: map.pgm\nmode: trinary\nnegate: 0\noccupied_thresh: 0.65\n'
                     b'free_thresh: 0.196\nresolution: 0.1\norigin: [-0.1, -0.1, 0.0]\n'),
        'map.pgm': b'P5\n2 2\n255\n\x00\xfe\xfe\xcd',
    }
    manifest = {'schema': 1, 'map_id': 'test_map', 'version': 'v1', 'frame_id': 'map',
                'sha256': {name: hashlib.sha256(data).hexdigest() for name, data in files.items()}}
    files['manifest.json'] = json.dumps(manifest).encode()
    if directory:
        directory.mkdir(parents=True)
        for name, data in files.items():
            (directory / name).write_bytes(data)
    return b''.join(struct.pack('!Q', len(files[name])) + files[name] for name in
                    ('manifest.json', 'mola.mm', 'mola.simplemap', 'map.yaml', 'map.pgm'))


def early_disconnect(client, token, path, body):
    with closing(Connection(client.host, client.port, client.fingerprint)) as conn:
        conn.connect()
        conn.putrequest('PUT', '/api/v1' + path)
        conn.putheader('Authorization', 'Bearer ' + token)
        conn.putheader('Content-Type', 'application/octet-stream')
        conn.putheader('Content-Length', str(len(body)))
        conn.endheaders(body[:100])


def transfer(client, token, method, path, expected, body=None, code=None, length=None):
    headers = {'Content-Type': 'application/octet-stream'}
    if token:
        headers['Authorization'] = 'Bearer ' + token
    if length is not None:
        headers['Content-Length'] = str(length)
    with closing(Connection(client.host, client.port, client.fingerprint)) as conn:
        conn.request(method, '/api/v1' + path, body, headers)
        reply = conn.getresponse()
        assert reply.status == expected, (method, path, reply.status, expected)
        if reply.headers['Content-Type'] == 'application/octet-stream':
            data = reply.read()
            assert len(data) == int(reply.headers['Content-Length'])
            return data
        payload = json.load(reply)
        if code:
            assert payload['error']['code'] == code, payload['error']['code']
        return payload


def pair(client, identity, label, role):
    return fixture_session(identity, client, label, role)['access_token']


def gateway(cleanup, directory, letter, port):
    directory.mkdir(mode=0o700)
    identity = directory / 'identity'
    map_root = directory / 'maps'
    pin = setup_identity(identity, '127.0.0.1')
    cleanup.callback(clean_identity, identity)
    vehicle_id = 'aether-bundle-' + letter
    config = directory / 'gateway.yaml'
    config.write_text(json.dumps({'aether_vehicle_gateway': {'ros__parameters': {
        'vehicle_id': vehicle_id, 'identity_directory': str(identity), 'port': port,
        'bind_addresses': ['127.0.0.1'], 'map_root': str(map_root),
        'enable_map_bundle_transfer': True, 'enable_map_management': letter == 'b',
    }}}))
    log = cleanup.enter_context((directory / 'gateway.log').open('w'))
    process = subprocess.Popen(['ros2', 'launch', 'aether_vehicle_gateway', 'gateway.launch.py',
                                'params_file:=' + str(config)], stdout=log, stderr=subprocess.STDOUT,
                               env=dict(os.environ, AETHER_VEHICLE_ID=vehicle_id), start_new_session=True)
    cleanup.callback(stop, process)
    client = Client(port, pin)
    wait_https(client)
    observer = pair(client, identity, 'bundle-read-' + letter, 'observer')
    operator = pair(client, identity, 'bundle-write-' + letter, 'operator')
    return client, observer, operator, map_root


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory', required=True, type=Path)
    parser.add_argument('--port', type=int, default=18461)
    args = parser.parse_args()
    assert os.environ.get('ROS_DOMAIN_ID') in {'197', '198', '199'}
    assert os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST'
    assert args.directory.is_absolute()
    args.directory.mkdir(mode=0o700)
    with ExitStack() as cleanup:
        a, a_read, _, root_a = gateway(cleanup, args.directory / 'a', 'a', args.port)
        b, b_read, b_write, root_b = gateway(cleanup, args.directory / 'b', 'b', args.port + 1)
        c, c_read, c_write, root_c = gateway(cleanup, args.directory / 'c', 'c', args.port + 2)
        path = '/maps/test_map/v1/bundle'
        expected = source_bundle(root_a / 'test_map' / 'v1')
        body = transfer(a, a_read, 'GET', path, 200)
        assert body == expected
        assert a.request('GET', '/state', 200, token=a_read)['capabilities']['map_bundle_transfer']
        transfer(a, None, 'GET', path, 401, code='UNAUTHORIZED')
        transfer(a, a_read, 'GET', '/maps/test_map/v2/bundle', 404, code='MAP_VERSION_NOT_FOUND')
        transfer(b, b_read, 'PUT', path, 403, body, 'FORBIDDEN')
        transfer(b, b_write, 'PUT', path, 413, b'', 'MAP_BUNDLE_TOO_LARGE', length=32 * 1024**2 + 1)
        state_b = b.request('GET', '/state', 200, token=b_read)
        early_disconnect(c, c_write, path, body)
        assert transfer(b, b_write, 'PUT', path, 201, body)['status'] == 'IMPORTED'
        assert transfer(b, b_write, 'PUT', path, 200, body)['status'] == 'ALREADY_PRESENT'
        transfer(b, b_write, 'PUT', path, 409, source_bundle(None, b'other-map'), 'MAP_VERSION_CONFLICT')
        transfer(c, c_write, 'PUT', path, 422, body[:-1] + b'X', 'MAP_BUNDLE_INVALID')
        transfer(c, c_write, 'PUT', '/maps/test_map/v2/bundle', 422, body, 'MAP_BUNDLE_INVALID')
        assert transfer(b, b_read, 'GET', path, 200) == body
        preview = '/maps/test_map/v1/preview'
        transfer(b, None, 'GET', preview, 401, code='UNAUTHORIZED')
        transfer(a, a_read, 'GET', preview, 403, code='FORBIDDEN')
        archived = root_b / 'test_map' / 'v1'
        digest = hashlib.sha256((archived / 'manifest.json').read_bytes()).hexdigest()
        row = dict(map_id='test_map', version='v1', preview_digest=digest)
        assert b.request('GET', '/maps', 200, token=b_read)['maps'] == [row]
        result = b.request('GET', preview, 200, token=b_read)
        assert len(json.dumps(result)) <= 360000
        png = base64.b64decode(result.pop('png_base64'), validate=True)
        assert png.startswith(b'\x89PNG\r\n\x1a\n') and len(png) <= 256 * 1024
        assert result == dict(row, vehicle_id='aether-bundle-b', encoding='occupancy_png8',
                              width_px=2, height_px=2)
        transfer(b, b_read, 'GET', preview, 429, code='QUOTA_EXCEEDED')
        with closing(Connection(b.host, b.port, b.fingerprint)) as conn:
            conn.request('GET', '/api/v1/map/preview', headers={'Authorization': 'Bearer ' + b_read})
            assert conn.getresponse().status == 204  # independent live quota, no active grid
        transfer(b, b_write, 'GET', '/maps/../v1/preview', 422, code='INVALID_ARGUMENT')
        pgm = archived / 'map.pgm'
        original = pgm.read_bytes()
        pgm.write_bytes(original[:-1] + b'X')
        time.sleep(.27)
        transfer(b, b_read, 'GET', preview, 404, code='MAP_VERSION_NOT_FOUND')
        pgm.unlink()
        pgm.symlink_to(root_a / 'test_map' / 'v1' / 'map.pgm')
        time.sleep(.27)
        transfer(b, b_read, 'GET', preview, 404, code='MAP_VERSION_NOT_FOUND')
        assert b.request('GET', '/maps', 200, token=b_read)['maps'] == []
        pgm.unlink()
        pgm.write_bytes(original)
        manifest = archived / 'manifest.json'
        raw = manifest.read_bytes()
        manifest.write_bytes(b'{}')
        assert b.request('GET', '/maps', 200, token=b_read)['maps'] == [
            dict(map_id='test_map', version='v1')]
        time.sleep(.27)
        transfer(b, b_read, 'GET', preview, 404, code='MAP_VERSION_NOT_FOUND')
        large = b'P5\n2048 2048\n255\n' + bytes([0, 205, 254, 254] * (1024 * 1024))
        changed = json.loads(raw)
        changed['sha256']['map.pgm'] = hashlib.sha256(large).hexdigest()
        pgm.write_bytes(large)
        manifest.write_text(json.dumps(changed))
        time.sleep(.27)
        resized = b.request('GET', preview, 200, token=b_read)
        assert resized['preview_digest'] == hashlib.sha256(manifest.read_bytes()).hexdigest() != digest
        assert resized['width_px'] == resized['height_px'] == 1024
        assert len(base64.b64decode(resized['png_base64'], validate=True)) <= 256 * 1024
        manifest.write_bytes(raw)
        pgm.write_bytes(original)
        print('PASS archive preview: digest, permissions, bounds, independent quota, traversal, '
              'tampered image and symlink rejected', flush=True)
        assert c.request('GET', '/maps', 200, token=c_read)['maps'] == []
        assert not list(root_c.rglob('.saving-*')) and not list(root_b.rglob('.saving-*'))
        after = b.request('GET', '/state', 200, token=b_read)
        for field in ('localization', 'active_task', 'mode'):
            assert state_b[field] == after[field]
        assert transfer(c, c_write, 'PUT', path, 201, body)['status'] == 'IMPORTED'
        print('PASS map bundle: TLS read/write, missing, quota size, per-target partial success, '
              'interruption, bad SHA-256/identity, duplicate, conflict, no activation, target retry', flush=True)


if __name__ == '__main__':
    main()
