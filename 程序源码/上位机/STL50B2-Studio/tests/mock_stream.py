"""Loopback-only test server with overlapping snapshots and partial updates."""
import json
import pathlib
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

FIXTURE = pathlib.Path(__file__).with_name('sanitized-state-event.json')


class MockStream(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path != '/api/stream':
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header('Content-Type', 'text/event-stream; charset=utf-8')
        self.end_headers()
        event = json.loads(FIXTURE.read_bytes())
        try:
            for i in range(120):
                event['seq'] += 1
                event['server_time'] += .07
                if i and i % 2 == 0:
                    last = event['history'][-1]
                    event['history'].append(dict(last, n=last['n']+1))
                    event['history'] = event['history'][-8:]
                self.wfile.write(b': keep-alive\n\ndata: '+json.dumps(event).encode()+b'\n\n')
                self.wfile.flush()
                time.sleep(.07)
        except ConnectionError:
            pass

    def log_message(self, fmt, *args):
        pass


def mock():
    return ThreadingHTTPServer(('127.0.0.1', 0), MockStream)
