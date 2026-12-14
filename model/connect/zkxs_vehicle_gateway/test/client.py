"""TLS-pinned protocol client for the isolated V1 integration test."""

import base64
from contextlib import closing
import hashlib
import http.client
import json
import os
import ssl
import struct
import time


class Connection(http.client.HTTPSConnection):
    def __init__(self, host, port, fingerprint):
        # The test certificate is self-signed. Verify its leaf before sending data.
        super().__init__(host, port, timeout=4, context=ssl._create_unverified_context())
        self.fingerprint = fingerprint

    def connect(self):
        super().connect()
        if hashlib.sha256(self.sock.getpeercert(binary_form=True)).hexdigest() != self.fingerprint:
            self.close()
            raise ssl.SSLError('TLS leaf fingerprint mismatch')


class Client:
    def __init__(self, port, fingerprint, host='127.0.0.1'):
        self.port = port
        self.host = host
        self.fingerprint = fingerprint

    def request(self, method, path, expected, body=None, token=None):
        headers = {'Content-Type': 'application/json'}
        if token:
            headers['Authorization'] = 'Bearer ' + token
        with closing(Connection(self.host, self.port, self.fingerprint)) as conn:
            conn.request(method, '/api/v1' + path, json.dumps(body) if body is not None else None,
                         headers)
            reply = conn.getresponse()
            data = json.load(reply)
            assert reply.status in (expected if isinstance(expected, tuple) else (expected,)), (
                method, path, expected, reply.status, data.get('error', {}).get('code'))
            return data


class EventStream:
    def __init__(self, client, token, vehicle, cursor=None, first='ready', path='/events'):
        self.connection = Connection(client.host, client.port, client.fingerprint)
        self.connection.connect()
        self.socket = self.connection.sock
        self.reader = self.socket.makefile('rb')
        key = base64.b64encode(os.urandom(16)).decode()
        self.socket.sendall((
            f'GET /api/v1{path} HTTP/1.1\r\nHost: {client.host}:{client.port}\r\n'
            'Connection: Upgrade\r\nUpgrade: websocket\r\nSec-WebSocket-Version: 13\r\n'
            f'Sec-WebSocket-Key: {key}\r\n\r\n').encode())
        assert self.reader.readline().split()[1] == b'101'
        headers = {}
        while True:
            line = self.reader.readline()
            if line == b'\r\n':
                break
            name, value = line.split(b':', 1)
            headers[name.lower()] = value.strip()
        appended = key + '258EAFA5-E914-47DA-95CA-C5AB0DC85B11'
        assert headers[b'sec-websocket-accept'] == base64.b64encode(
            hashlib.sha1(appended.encode()).digest())
        auth = {'type': 'auth', 'vehicle_id': vehicle, 'access_token': token}
        if cursor is not None:
            auth['after'] = cursor
        self.send(auth)
        assert self.receive().get('type') == first

    def send(self, data):
        body = json.dumps(data).encode()
        mask = os.urandom(4)
        length = bytes([0x80 | len(body)]) if len(body) < 126 else (
            b'\xfe' + struct.pack('!H', len(body)))
        payload = bytes(byte ^ mask[index % 4] for index, byte in enumerate(body))
        self.socket.sendall(b'\x81' + length + mask + payload)

    def receive(self):
        payload = bytearray()
        opcode = 1
        while True:
            head = self.reader.read(2)
            if len(head) != 2 or head[0] == 0x88:
                raise EOFError()
            assert (head[0] & 0x7f) == opcode and not head[1] & 0x80
            length = head[1]
            if length >= 126:
                width = 2 if length == 126 else 8
                length = int.from_bytes(self.reader.read(width), 'big')
            assert len(payload) + length <= 1024 * 1024
            payload.extend(self.reader.read(length))
            if head[0] & 0x80:
                return json.loads(payload)
            opcode = 0

    def until(self, condition, timeout=6):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            msg = self.receive()
            if msg.get('type') == 'heartbeat':
                self.send({'type': 'pong'})
            if condition(msg):
                return msg
        raise AssertionError('Expected WSS message not received')

    def close(self):
        self.reader.close()
        self.connection.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
