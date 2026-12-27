import binascii
import io
import json
import struct
import threading
import time
import unittest
import urllib.error
import urllib.request

from app import JsonRecording, make_server
from import_sample import SAMPLE
from radar import Decoder, Recording, demo
from source import Live, events, normalize
from tests.mock_stream import FIXTURE, mock


def serve(server):
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return f'http://127.0.0.1:{server.server_port}'


class ProtocolTest(unittest.TestCase):
    def test_reference_frame(self):
        packet = bytes.fromhex('54 2c d8 09 00 00 95 09 a3 a9 09 8d af 09 a0 b1 09 98 c1 09 97 ea 09 92 ff 09 9e 01 0a 8d 46 0a 8f ec 0e 62 f0 0e 74 eb 0e 69 87 02 00 00 57')
        decoder = Decoder()
        self.assertEqual(list(decoder.feed(packet)), [packet])

    def test_fragment_noise_and_feedback(self):
        frame = demo(1)[:47]
        lc = struct.pack('<2sBIbbB', b'LC', 3, 25, -10, 4, 0)
        data = b'noise'+frame[:-1]+bytes([frame[-1]^1])+lc+struct.pack('<H', binascii.crc_hqx(lc, 65535))+frame
        decoder = Decoder()
        result = [p for b in data for p in decoder.feed(bytes([b]))]
        self.assertEqual(result, [frame])
        self.assertEqual((decoder.errors, decoder.replies, decoder.discarded), (1, 1, 52))

    def test_demo(self):
        rec = Recording(demo(4), 's')
        self.assertEqual(rec.meta['count'], 3)
        scan = rec.sweeps[0].as_dict()
        self.assertEqual(scan['samples'], 612)
        self.assertTrue(all(0 <= p[0] < 360 and p[1] > 0 for p in scan['points']))

    def test_denoise(self):
        from radar import denoise
        wall = [[round(i*.6, 3), 1000+(i % 3)*5, 80] for i in range(60)]
        noise = [[10, 3000, 10], [95, 4500, 5], [200, 120, 20], [210, 20, 10]]
        clean = denoise(wall+noise)
        self.assertEqual(len(clean), len(wall))
        self.assertTrue(all(p in wall for p in clean))

    @unittest.skipUnless(SAMPLE.exists(), 'Private sample not included')
    def test_local_sample(self):
        rec = Recording(SAMPLE.read_bytes(), 'live60')
        self.assertEqual(rec.meta['frames'], 21342)
        self.assertEqual(rec.meta['count'], 412)
        self.assertEqual(rec.meta['crc'], 3)


class StreamTest(unittest.TestCase):
    def test_event(self):
        data = b': ping\r\n\r\ndata: {"a":\r\ndata: 1}\r\n\r\n: ok\n\n'
        self.assertEqual([json.loads(m) for m in events(io.BytesIO(data))], [{'a': 1}])

    def test_snapshot(self):
        live = Live()
        msg = json.loads(FIXTURE.read_bytes())
        live.update(json.dumps(msg))
        msg['seq'] += 1
        live.update(json.dumps(msg))
        state = live.state(0)
        self.assertEqual(state['count'], 2)
        self.assertEqual(state['telemetry']['fps'], 356.4)
        self.assertEqual(state['scans'][1]['samples'], 624)
        self.assertEqual(state['scans'][1]['points'][0], [12.5,1200,80])
        self.assertEqual(len(state['scans'][1]['points']), 4)
        msg['status'] = 'paused'
        live.update(json.dumps(msg))
        self.assertFalse(live.state(0)['scans'])
        msg.update(seq=1, status='running')
        live.update(json.dumps(msg))
        self.assertEqual(live.state(2)['count'], 4)

    def test_recording(self):
        rec = JsonRecording(FIXTURE.read_bytes(), 's.json')
        self.assertEqual(rec.meta['count'], 2)
        lines = b'\n'.join(json.dumps(s).encode() for s in rec.sweeps)
        self.assertEqual(JsonRecording(lines, 's.jsonl').sweeps[0]['points'], rec.sweeps[0]['points'])
        self.assertEqual(normalize([[1.5,0,20]], dict(layout='xy',unit='m'))['points'], [[90,1500,20]])

    def test_loopback(self):
        with mock() as remote:
            url = serve(remote)+'/api/stream'
            with make_server(0, config={'mode':'sse', 'url':url}) as server:
                base = serve(server)
                try:
                    self.assertIsNone(server.live.thread)
                    deadline = time.monotonic()+4
                    while time.monotonic()<deadline:
                        with urllib.request.urlopen(base+'/api/live', timeout=2) as res:
                            data = json.load(res)
                        if data['count'] >= 4:
                            break
                        time.sleep(.08)
                    self.assertGreaterEqual(data['count'], 4)
                    self.assertEqual(data['scans'][3]['n'], 1003)
                    endpoint = base+'/api/import?name=test.json'
                    with self.assertRaises(urllib.error.HTTPError) as err:
                        urllib.request.urlopen(endpoint, data=b'{}')
                    self.assertEqual(err.exception.code, 403)
                    err.exception.close()
                    req = urllib.request.Request(endpoint, data=FIXTURE.read_bytes(), headers={'X-Lidar-Import':'1'})
                    with urllib.request.urlopen(req) as res:
                        key = json.load(res)['id']
                    with urllib.request.urlopen(base+'/api/scan?i=1&id='+key) as res:
                        self.assertEqual(json.load(res)[0]['rpm'], 419.8)
                finally:
                    server.live.stop.set()
                    server.shutdown()
                    remote.shutdown()
