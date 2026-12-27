import json
import socket
import threading
import time
import unittest
import urllib.error
import urllib.request
from unittest import mock

from app import make_server
from duplex import Board
from serialrelay import RelayError, check_lc, normalize_port, pump, valid_port


class FakeRelay:
    instances = []

    def __init__(self, port, bridge):
        self.port = port
        self.bridge = bridge
        self.connected = True
        self.error = ''
        self.active = True
        FakeRelay.instances.append(self)

    def status(self):
        return dict(port=self.port, connected=self.connected,
                    active=self.active, error=self.error)

    def close(self):
        self.active = False
        self.connected = False


class FakeSerial:
    def __init__(self, data=b''):
        self.incoming = bytearray(data)
        self.written = []
        self.lock = threading.Lock()

    @property
    def in_waiting(self):
        with self.lock:
            return len(self.incoming)

    def read(self, count):
        with self.lock:
            data = bytes(self.incoming[:count])
            del self.incoming[:count]
            return data

    def write(self, data):
        self.written.append(bytes(data))
        return len(data)


def call(url, data=None, headers=None):
    request = urllib.request.Request(url, data=data, headers=headers or {})
    with urllib.request.urlopen(request, timeout=5) as response:
        return response.status, json.load(response)


def serve(server):
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return 'http://127.0.0.1:%d' % server.server_port


class LinkTest(unittest.TestCase):
    def test_port_names(self):
        self.assertTrue(valid_port('com5'))
        self.assertTrue(valid_port('/dev/ttyUSB0'))
        self.assertFalse(valid_port(''))
        self.assertFalse(valid_port('COM'))
        self.assertEqual(normalize_port('com5'), 'COM5')

    def test_lc_validation(self):
        frame = bytes.fromhex('4c4301010000002ae200a5ce')
        check_lc(frame)
        for bad in (frame[:-1], b'XX' + frame[2:], frame[:2] + b'\x02' + frame[3:]):
            with self.assertRaises(RelayError):
                check_lc(bad)

    def test_pump_forwards_both_directions(self):
        app_side, relay_side = socket.socketpair()
        serial_port = FakeSerial(b'\x01\x02scan')
        stop = threading.Event()
        thread = threading.Thread(target=pump, args=(serial_port, relay_side, stop),
                                  daemon=True)
        thread.start()
        try:
            frame = bytes.fromhex('4c4301010000002ae200a5ce')
            app_side.sendall(frame)
            deadline = time.monotonic() + 2
            while not serial_port.written and time.monotonic() < deadline:
                time.sleep(.01)
            self.assertEqual(serial_port.written, [frame])
            data = b''
            deadline = time.monotonic() + 2
            while len(data) < 6 and time.monotonic() < deadline:
                data += app_side.recv(6 - len(data))
            self.assertEqual(data, b'\x01\x02scan')
        finally:
            stop.set()
            thread.join(1)
            app_side.close()
            relay_side.close()

    @mock.patch('app.SerialRelay', FakeRelay)
    def test_connect_creates_board(self):
        with make_server(0, config=None, bridge=0) as server:
            base = serve(server)
            try:
                status, info = call(base + '/api/connect')
                self.assertEqual(status, 200)
                self.assertFalse(info['board'])
                headers = {'X-Lidar-Plan': '1', 'Content-Type': 'application/json'}
                payload = json.dumps({'port': 'com9', 'mode': 'espnow'}).encode()
                status, info = call(base + '/api/connect', payload, headers)
                self.assertEqual(status, 200)
                self.assertTrue(info['board'])
                self.assertEqual(info['mode'], 'espnow')
                self.assertEqual(info['relay']['port'], 'COM9')
                self.assertEqual(info['bridge_port'], server.live.port)
                self.assertIsInstance(server.live, Board)
                _, info = call(base + '/api/connect')
                self.assertTrue(info['board'])
                _, info = call(base + '/api/disconnect', b'',
                               {'X-Lidar-Plan': '1'})
                self.assertFalse(info['board'])
                self.assertNotIsInstance(server.live, Board)
            finally:
                if isinstance(server.live, Board):
                    server.live.stop.set()
                    server.live.close()
                    server.live.thread.join(1)
                if server.relay:
                    server.relay.close()
                server.shutdown()

    def test_connect_validation(self):
        with make_server(0, config=None, bridge=0) as server:
            base = serve(server)
            try:
                with self.assertRaises(urllib.error.HTTPError) as err:
                    call(base + '/api/connect', b'{}',
                         {'Content-Type': 'application/json'})
                self.assertEqual(err.exception.code, 403)
                err.exception.close()
                headers = {'X-Lidar-Plan': '1', 'Content-Type': 'application/json'}
                for body in ({'port': '', 'mode': 'espnow'},
                             {'port': 'COM5', 'mode': 'bad'},
                             {'port': 'COM5', 'mode': 'bt', 'bt': 'nope'}):
                    with self.assertRaises(urllib.error.HTTPError) as err:
                        call(base + '/api/connect', json.dumps(body).encode(), headers)
                    self.assertEqual(err.exception.code, 400)
                    err.exception.close()
                self.assertFalse(isinstance(server.live, Board))
            finally:
                server.shutdown()
