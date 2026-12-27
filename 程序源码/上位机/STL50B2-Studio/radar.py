"""STL-50B2 wire format and sweep indexing. Python 3.10+, standard library."""
import binascii
import math
import random
import struct
from dataclasses import dataclass
import numpy as np

HEADER = b'\x54\x2c'
SIZE = 47


def crc_step(value):
    for _ in range(8):
        value = ((value << 1) ^ (0x4D if value & 128 else 0)) & 255
    return value


TABLE = bytes(map(crc_step, range(256)))


def crc8(payload):
    value = 0
    for byte in payload:
        value = TABLE[value ^ byte]
    return value


class Decoder:
    def __init__(self,on_reply=None):
        self.buffer = bytearray()
        self.on_reply=on_reply
        self.frames = self.errors = self.discarded = self.replies = 0

    def feed(self, chunk):
        buf = self.buffer
        buf.extend(chunk)
        i = 0
        while i + 1 < len(buf):
            tag = buf[i:i+2]
            if tag == HEADER:
                if i + SIZE > len(buf):
                    break
                frame = bytes(buf[i:i+SIZE])
                if crc8(frame[:-1]) == frame[-1]:
                    self.frames += 1
                    i += SIZE
                    yield frame
                    continue
                self.errors += 1
            elif tag == b'LC':
                if i + 12 > len(buf):
                    break
                if buf[i+2] == 6:
                    # STM32 实测遥测（kind=6）：车速 0.1rpm / 偏航 0.1°/s / 俯仰 0.01° / flags
                    spd, yaw, pitch, flags, check = struct.unpack_from('<hhhBH', buf, i+3)
                    if binascii.crc_hqx(buf[i:i+10], 0xffff) == check:
                        self.replies += 1
                        if self.on_reply:
                            self.on_reply(6, spd, yaw, pitch, flags)
                        i += 12
                        continue
                else:
                    kind, seq, speed, turn, reserved, check = struct.unpack_from('<BIbbBH', buf, i+2)
                    if ((kind==5 or (kind in (2, 3, 4) and not reserved and max(abs(speed), abs(turn)) <= 100))
                            and binascii.crc_hqx(buf[i:i+10], 0xffff) == check):
                        self.replies += 1
                        if self.on_reply:
                            if kind==5:
                                self.on_reply(kind,seq,speed,turn,int.from_bytes(buf[i+9:i+10],'little',signed=True))
                            else:
                                self.on_reply(kind,seq,speed,turn)
                        i += 12
                        continue
            self.discarded += 1
            i += 1
        del buf[:i]

    def stats(self):
        return dict(frames=self.frames, crc=self.errors, discarded=self.discarded,
                    replies=self.replies)


def denoise(points):
    """剔除雷达噪点（只改点集，不改 samples/圈号）。

    三道过滤：
    1) 量程：丢弃 <40mm（近距盲区）或 >30m 的不合理回波；
    2) 角度尖刺：按角度排序后，与前后相邻点的距离都跳变超过 max(150mm, 12%) 的单点尖刺丢弃；
       真实物体边缘总有一侧相邻点同距，不会被误删；
    3) 空间孤立：平面邻域内没有任何其它点的点丢弃（邻域半径 max(15cm, 每米 5cm)）。
       真实连续表面相邻点间距约 0.6°×距离（1.3m 处约 1.4cm），总能在邻域内找到同伴；
       噪点/多径虚点通常孤零零地悬在空地或近距处，会在占据栅格里变成假障碍。
    """
    if not points:
        return []
    arr = np.asarray(points, dtype=np.float64)
    deg, mm = arr[:,0], arr[:,1]
    # 1) 量程
    keep = np.flatnonzero((mm >= 40) & (mm <= 30000))
    if keep.size < 3:
        return [points[i] for i in keep]
    # 2) 角度尖刺：按角度稳定排序后与前、后相邻点比较
    keep = keep[np.argsort(deg[keep], kind='stable')]
    d, m = deg[keep], mm[keep]
    gap_p = np.abs((np.roll(d, 1) - d + 180.) % 360. - 180.)
    gap_n = np.abs((np.roll(d, -1) - d + 180.) % 360. - 180.)
    limit = np.maximum(150., .12 * m)
    spike_p = (gap_p <= 2.0) & (np.abs(m - np.roll(m, 1)) > limit)
    spike_n = (gap_n <= 2.0) & (np.abs(m - np.roll(m, -1)) > limit)
    keep = keep[~(spike_p & spike_n)]
    if keep.size < 3:
        return [points[i] for i in keep]
    # 3) 平面最近邻：邻域半径随距离放宽（12cm 起，约每米 +3.5cm），
    #    仅在自身格与 8 邻格内寻找同距点，范围与原网格索引一致；
    #    先按格内排序相邻点快速判定，剩余少量孤立候选再做完整邻格检索
    d, m = deg[keep], mm[keep]
    a = np.radians(d)
    x = np.cos(a) * m / 1000
    y = -np.sin(a) * m / 1000
    reach = np.maximum(.15, .05 * m / 1000).astype(np.float32)
    ci = np.floor(x / .40).astype(np.int64)
    cj = np.floor(y / .40).astype(np.int64)
    key = ci * 100003 + cj          # 列坐标范围远小于 100003，组合后不碰撞
    order = np.argsort(key, kind='stable')
    sk = key[order]
    hit = np.zeros(len(x), dtype=bool)
    lo, hi = order[:-1], order[1:]
    same = sk[:-1] == sk[1:]
    dx = (x[lo] - x[hi]).astype(np.float32)
    dy = (y[lo] - y[hi]).astype(np.float32)
    d2 = dx*dx + dy*dy
    hit[lo[same & (d2 < reach[lo]*reach[lo])]] = True
    hit[hi[same & (d2 < reach[hi]*reach[hi])]] = True
    rem = np.flatnonzero(~hit)
    if rem.size:
        src = key[rem]
        ii_parts, jj_parts = [], []
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                nk = src + (di*100003 + dj)
                s = np.searchsorted(sk, nk, 'left')
                e = np.searchsorted(sk, nk, 'right')
                cnt = e - s
                total = int(cnt.sum())
                if not total:
                    continue
                starts = np.repeat(s - (np.cumsum(cnt) - cnt), cnt)
                ii_parts.append(np.repeat(rem, cnt))
                jj_parts.append(order[starts + np.arange(total)])
        if ii_parts:
            ii = np.concatenate(ii_parts)
            jj = np.concatenate(jj_parts)
            dx = (x[ii] - x[jj]).astype(np.float32)
            dy = (y[ii] - y[jj]).astype(np.float32)
            near = (ii != jj) & (dx*dx + dy*dy < reach[ii]*reach[ii])
            hit[ii[near]] = True
    keep = keep[hit]
    return [points[i] for i in keep]


@dataclass
class Sweep:
    raw: bytes
    rpm: float

    def as_dict(self):
        points = []
        for pos in range(0, len(self.raw), SIZE):
            start = struct.unpack_from('<H', self.raw, pos+4)[0]
            end = struct.unpack_from('<H', self.raw, pos+42)[0]
            step = (end - start) % 36000 / 11
            for j in range(12):
                mm, confidence = struct.unpack_from('<HB', self.raw, pos+6+j*3)
                if mm:
                    points.append([round((start+j*step) % 36000 / 100, 3), mm, confidence])
        return dict(points=denoise(points), rpm=round(self.rpm, 2), samples=len(self.raw)//SIZE*12)


class Assembler:
    def __init__(self):
        self.partial = []
        self.previous = None
        self.incomplete = 0

    def push(self, frame):
        speed, angle = struct.unpack_from('<HH', frame, 2)
        end = struct.unpack_from('<H', frame, 42)[0]
        result = None
        if self.previous is not None and self.previous - angle > 18000:
            parts = self.partial
            if len(parts) >= 20 and parts[-1][2] - parts[0][1] >= 34000:
                rpm = sum(part[3] for part in parts) / (6 * len(parts))
                result = Sweep(b''.join(p[0] for p in parts), rpm)
            else:
                self.incomplete += 1
            self.partial = []
        self.previous = angle
        if len(self.partial) >= 256:
            self.partial.clear()
            self.incomplete += 1
        self.partial.append((frame, angle, angle + (end-angle) % 36000, speed))
        return result


class Recording:
    def __init__(self, data, name):
        decoder, assembler = Decoder(), Assembler()
        self.sweeps = []
        for frame in decoder.feed(data):
            sweep = assembler.push(frame)
            if sweep:
                self.sweeps.append(sweep)
        if not self.sweeps:
            raise ValueError('没有可用的完整扫描圈，请选择 STL-50B2 原始 BIN。')
        rate = sum(s.rpm for s in self.sweeps) / len(self.sweeps) / 60
        self.meta = dict(name=name, count=len(self.sweeps), hz=rate if 0.1 <= rate <= 30 else 7,
                         incomplete=assembler.incomplete, **decoder.stats())


def demo(turns=211):
    """Ray cast an imaginary workshop. Generate genuine wire-format frames."""
    rng = random.Random(50)
    # Vertical and horizontal segments with openings, followed by round columns.
    vertical = [(-4.3, -3.2, 3.8), (4.6, -3.2, 1.5), (3.4, 1.5, 3.8),
                (-2.4, 1, 2.4), (2.1, -3.2, -1.6), (-3.4, -2.4, -1.4)]
    horizontal = [(3.8, -4.3, 3.4), (-3.2, -4.3, 4.6), (1.5, 3.4, 4.6),
                  (2.4, -2.4, -1.1), (-1.6, 2.1, 4.6), (-1.4, -4.3, -3.4)]
    rays = []
    for i in range(612):
        angle = math.tau*i/612
        x, y = math.sin(angle) or 1e-10, math.cos(angle) or 1e-10
        ds = [v/x for v, a, b in vertical if v/x > 0 and a <= v*y/x <= b]
        ds += [v/y for v, a, b in horizontal if v/y > 0 and a <= v*x/y <= b]
        rays.append((x, y, min(ds, default=7)))
    data = bytearray()
    for t in range(turns):
        objects = [(2, 1.9, .34), (-2.1, -1, .32), (1.2*math.sin(t/32), 2.7, .23)]
        for f in range(51):
            i = f*12
            packet = bytearray(struct.pack('<2sHH', HEADER, 2520+rng.randint(-15, 15),
                                           round(i*36000/612)))
            for x, y, distance in rays[i:i+12]:
                for a, b, r in objects:
                    dot = a*x + b*y
                    disc = r*r - (a*y-b*x)**2
                    if dot > 0 and disc >= 0:
                        distance = min(distance, dot-math.sqrt(disc))
                mm = round(distance*1000 + rng.gauss(0, 12)) if rng.random() > .045 else 0
                packet += struct.pack('<HB', mm, max(0, int(226-distance*31+rng.gauss(0, 9))))
            packet += struct.pack('<HH', round((i+11)*36000/612), round((t+f/51)*1000/7) % 65536)
            data.extend(packet)
            data.append(crc8(packet))
    return bytes(data)
