"""Translate a configured read-only HTTP source into polar sweeps."""
import json
import math
import threading
import time
import urllib.request
from collections import deque
from urllib.parse import urlsplit


def field(obj, path):
    for key in path.split('.') if path else ():
        obj = obj[int(key)] if isinstance(obj, list) else obj[key]
    return obj


def number(value, lower, upper):
    value = float(value)
    if not lower <= value <= upper:
        raise ValueError('数据超出范围')
    return value


def normalize(message, config):
    root = field(message, config.get('path', ''))
    if isinstance(root, dict):
        for key in ('history', 'sweeps', 'latest', 'sweep', 'scan', 'data'):
            if 'points' in root or 'pts' in root:
                break
            if key in root:
                root = root[key][-1] if key in ('history', 'sweeps') else root[key]
                break
    meta = root if isinstance(root, dict) else {}
    rows = meta.get('pts', meta.get('points', root))
    if not isinstance(rows, list) or len(rows) > 8192:
        raise ValueError('找不到有效的 points 数组')
    layout = config.get('layout', 'polar')
    scale = 1000 if config.get('unit') == 'm' else 1
    points = []
    for row in rows:
        if isinstance(row, dict):
            if layout == 'xy':
                a, b = row['x'], row['y']
            else:
                a = row.get('angle_deg', row.get('angle'))
                b = row.get('distance_mm', row.get('distance'))
            c = row.get('confidence', row.get('intensity', 0))
        else:
            a, b = row[:2]
            c = row[2] if len(row) > 2 else 0
        if layout == 'xy':
            a, b = math.degrees(math.atan2(a, b)), math.hypot(a, b)
        angle = number(a, -360, 360) % 360
        mm = round(number(float(b)*scale, 0, 65535))
        if mm:
            points.append([round(angle, 3), mm, int(number(c, 0, 255))])
    parent = message if isinstance(message, dict) else {}
    stats = parent.get('stats', {})
    rpm = meta.get('rpm', parent.get('rpm', stats.get('rpm')))
    samples = int(meta['frames'])*12 if 'pts' in meta and 'frames' in meta else len(rows)
    return dict(points=points, rpm=None if rpm is None else round(number(rpm, 0, 65535), 2),
                samples=int(number(meta.get('samples', samples), len(points), 65535)))


def snapshot(message, previous=-1):
    """Unpack only new, completed sweeps. seq may change on partial frames."""
    history = message['history']
    if not isinstance(history, list) or len(history) > 64:
        raise ValueError('history')
    timestamp = number(message.get('server_time', time.time()), 0, 1e12)
    result = []
    for row in reversed(history):
        n = int(number(row['n'], 0, 2**53))
        if n <= previous:
            break
        scan = normalize(row, {})
        scan.update(n=n, timestamp=timestamp)
        result.append(scan)
        timestamp -= number(row.get('ms') or 143, 0, 60000) / 1000
    return result[::-1]


def events(stream, active=lambda: True):
    parts = []
    size = 0
    while active():
        line = stream.readline(1048577)
        if not line:
            return
        if len(line) > 1048576:
            raise ValueError('消息行过长')
        line = line.rstrip(b'\r\n')
        if not line:
            if parts:
                yield b'\n'.join(parts)
            parts, size = [], 0
        elif line.startswith(b'data:'):
            size += len(line)
            if size > 2097152:
                raise ValueError('消息过长')
            parts.append(line[5:].lstrip())


class Live:
    def __init__(self, config=None):
        self.config = config
        self.lock = threading.Lock()
        self.buffer = deque(maxlen=8)
        self.counter = 0
        self.n = -1
        self.seq = -1
        self.stats = {}
        self.status = '未配置远端数据源'
        self.last = 0
        self.stop = threading.Event()
        self.active_until = 0
        self.thread = None
        if config:
            if (urlsplit(config['url']).scheme not in ('http', 'https')
                    or config['mode'] not in ('sse', 'json')
                    or config.get('unit', 'mm') not in ('mm', 'm')
                    or config.get('layout', 'polar') not in ('polar', 'xy')):
                raise ValueError('请检查 source.json 的 url、mode、layout、unit')
            self.status = '正在连接点云服务'

    def update(self, payload):
        message = json.loads(payload)
        if isinstance(message, dict) and 'history' in message and 'seq' in message:
            seq = int(number(message['seq'], 0, 2**53))
            telemetry = message.get('telemetry', {})
            stats = {k: number(telemetry[k], 0, 2**53) for k in (
                'fps', 'frames', 'crc_errors', 'discarded_bytes', 'partial_frames',
                'last_frame_age_s', 'sweeps') if telemetry.get(k) is not None}
            status = message.get('status', 'running')
            with self.lock:
                if seq < self.seq:
                    self.n = -1
                    self.buffer.clear()
                self.seq, self.stats = seq, stats
                if status != 'running' or stats.get('last_frame_age_s', 0) > 2:
                    self.status = {'paused': '远端已暂停', 'ended': '远端已结束',
                                   'error': '远端服务异常'}.get(status, '等待远端有效数据')
                    self.buffer.clear()
                    return
                for scan in snapshot(message, self.n):
                    self.n = scan['n']
                    self.counter += 1
                    self.buffer.append(dict(scan, index=self.counter))
                    self.last = time.monotonic()
                self.status = '' if self.buffer else '等待完整扫描圈'
            return
        scan = normalize(message, self.config)
        key = self.config.get('id_path')
        if key:
            identifier = field(message, key)
            if identifier == getattr(self, '_previous', object()):
                return
            self._previous = identifier
        with self.lock:
            self.last = time.monotonic()
            self.counter += 1
            self.buffer.append(dict(scan, index=self.counter, timestamp=time.time()))
            self.status = ''

    def run(self):
        sse = self.config['mode'] == 'sse'
        req = urllib.request.Request(self.config['url'], headers={
            'Accept': 'text/event-stream' if sse else 'application/json'})
        def active():
            return not self.stop.is_set() and time.monotonic() < self.active_until

        while active():
            try:
                with urllib.request.urlopen(req, timeout=5) as response:
                    if sse:
                        for payload in events(response, active):
                            if not active():
                                return
                            self.update(payload)
                        if not active():
                            return
                        raise ConnectionError
                    self.update(response.read(2097153))
                self.stop.wait(.14)
            except (ValueError, KeyError, TypeError, IndexError, AttributeError, OverflowError):
                self.status = '消息格式不匹配，请核对字段配置'
                self.stop.wait(2)
            except TimeoutError:
                self.status = '连接超时，正在重试'
                self.stop.wait(2)
            except Exception as exc:
                reason = getattr(exc, 'reason', exc)
                self.status = ('连接超时，正在重试' if isinstance(reason, TimeoutError)
                               else '连接中断，正在重试')
                self.stop.wait(2)

    def state(self, after):
        with self.lock:
            self.active_until = time.monotonic() + 4
            if self.config and (not self.thread or not self.thread.is_alive()):
                self.status = '正在连接点云服务'
                self.buffer.clear()
                self.thread = threading.Thread(target=self.run, daemon=True)
                self.thread.start()
            error = self.status or ('等待新点云' if time.monotonic()-self.last > 2 else '')
            return dict(configured=bool(self.config), error=error, count=self.counter,
                        telemetry=self.stats, seq=self.seq,
                        scans=[] if error else [s for s in self.buffer if s['index'] > after])
