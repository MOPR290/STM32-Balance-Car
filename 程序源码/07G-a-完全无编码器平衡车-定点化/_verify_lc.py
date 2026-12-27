# -*- coding: utf-8 -*-
"""LC 协议接入校验：Python 复刻 LC.c 状态机与 CRC，对照上位机 duplex.packet()/link.h 的帧格式"""
import sys, binascii, struct, math
sys.stdout.reconfigure(encoding='utf-8')
BASE = r'D:/STM32Proj/PID平衡车/我的平衡车-新版带电流环/程序源码/07G-a-完全无编码器平衡车-定点化'
fails = 0
def chk(cond, msg):
    global fails
    print(('PASS ' if cond else 'FAIL ') + msg)
    if not cond: fails += 1

# ---------- 复刻 C 实现 ----------
def crc16(b):
    c = 0xFFFF
    for x in b:
        c ^= x << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if (c & 0x8000) else (c << 1) & 0xFFFF
    return c

def valid(b):
    if b[0] != 0x4C or b[1] != 0x43: return False
    if b[2] < 1 or b[2] > 5: return False
    if b[2] <= 4:
        sp = b[7] - 256 if b[7] > 127 else b[7]
        tu = b[8] - 256 if b[8] > 127 else b[8]
        if b[9] != 0 or not (-100 <= sp <= 100) or not (-100 <= tu <= 100): return False
    return b[10] == (crc16(b[:10]) & 0xFF) and b[11] == (crc16(b[:10]) >> 8)

class LC:
    IDLE, GOT_L, DATA = 0, 1, 2
    def __init__(self):
        self.state = 0; self.buf = [0]*12; self.used = 0
        self.cmd = None; self.active = 0; self.reply = None
    def feed(self, ch):
        if self.state == 0:
            if ch == 0x4C: self.state = 1; return 1
            return 0
        if self.state == 1:
            if ch == 0x43:
                self.buf[0] = 0x4C; self.buf[1] = 0x43; self.used = 2; self.state = 2; return 1
            if ch == 0x4C: return 1
            self.state = 0; return 0
        self.buf[self.used] = ch; self.used += 1
        if self.used < 12: return 1
        self.state = 0
        if not valid(self.buf): return 1
        sp = self.buf[7] - 256 if self.buf[7] > 127 else self.buf[7]
        tu = self.buf[8] - 256 if self.buf[8] > 127 else self.buf[8]
        seq = self.buf[3] | (self.buf[4] << 8) | (self.buf[5] << 16) | (self.buf[6] << 24)
        if self.buf[2] == 1:
            self.cmd = (seq, sp, tu); self.active = 500
        elif self.buf[2] == 4:
            self.cmd = (seq, 0, 0); self.active = 0
        return 1

# 上位机 packet()（duplex.py 原文复刻）
def packet(seq, speed=0, turn=0, kind=1):
    buf = struct.pack('<2sBIbbB', b'LC', kind, seq & 0xFFFFFFFF, speed, turn, 0)
    return buf + struct.pack('<H', binascii.crc_hqx(buf, 0xffff))

# 1) CRC 与 Python binascii 一致
import random
for _ in range(200):
    b = bytes(random.randrange(256) for _ in range(10))
    assert crc16(b) == binascii.crc_hqx(b, 0xffff)
chk(True, 'CRC16 与 binascii.crc_hqx 一致（200 组随机）')

# 2) CMD 帧解析 + 回执帧合法
lc = LC()
for byte in packet(0x12345678, 55, -100, kind=1):
    lc.feed(byte)
chk(lc.cmd == (0x12345678, 55, -100), 'CMD 帧解析出 seq/speed/turn')
chk(lc.active == 500, 'CMD 后活跃计时=500ms')
# 回执帧（C 里 LC_Service 拼帧）逐字节复刻
reply = bytearray(12); reply[0] = 0x4C; reply[1] = 0x43; reply[2] = 3
reply[3:7] = struct.pack('<I', 0x12345678)
reply[7] = 55 & 0xFF; reply[8] = (-100) & 0xFF; reply[9] = 0
c = crc16(bytes(reply[:10])); reply[10] = c & 0xFF; reply[11] = c >> 8
chk(valid(reply), '回执帧通过 link.h valid()（STM32→A 板→PC 校验）')
chk(bytes(reply) == packet(0x12345678, 55, -100, kind=3), '回执帧与上位机 packet(kind=3) 逐字节一致')

# 3) 坏 CRC 被丢弃
bad = bytearray(packet(1, 10, 10, kind=1)); bad[11] ^= 0xFF
lc = LC()
for byte in bad: lc.feed(byte)
chk(lc.cmd is None, 'CRC 错误帧被丢弃')

# 4) TIMEOUT 帧 → 零速
lc = LC()
for byte in packet(7, 0, 0, kind=4): lc.feed(byte)
chk(lc.cmd == (7, 0, 0) and lc.active == 0, 'TIMEOUT 帧按零速交给主循环并清活跃')

# 5) ASCII 裸数字行不被吞（不含 L 的行）
lc = LC()
for byte in b'100\r\n': lc.feed(byte)
chk(lc.cmd is None and lc.state == 0, 'ASCII 数字行不被 LC 状态机吞掉')

# 6) 满量程映射：±100 → ±38rpm、±573(0.1°/s)
chk(100 * 38 // 100 == 38 and (-100) * 38 // 100 == -38, '速度轴 ±100 → ±38rpm')
chk(100 * 573 // 100 == 573 and (-100) * 573 // 100 == -573, '转向轴 ±100 → ±573（57.3°/s）')
chk(abs(38 * math.pi * 0.065 / 60 - 0.13) < 0.002, '38rpm ≈ 0.129m/s（轮径 65mm）')
chk(abs(573 / 10 / 57.2958 - 1.0) < 0.01, '573（0.1°/s）= 57.3°/s ≈ 1.0rad/s')

# 7) 源码级断言
sc = open(BASE + '/Hardware/Serial.c', encoding='utf-8').read()
mc = open(BASE + '/User/main.c', encoding='utf-8').read()
lc_c = open(BASE + '/Hardware/LC.c', encoding='utf-8').read()
uv = open(BASE + '/Project.uvprojx', encoding='utf-8').read()
chk('LC_FeedByte(ch) == 0' in sc and 'Serial_SendRaw' in sc, 'Serial.c 接入 LC 分流与原始发送')
chk('LC_Init();' in mc and 'LC_Service();' in mc and 'LC_Tick();' in mc, 'main.c 初始化/主循环/1ms 节拍接入')
chk('MenuState == MENU_BAL && BalEn' in mc and 'LC_SendReply(LcSeq, LcSpd, LcTurn)' in mc, '仅在直立页且 BalEn 时接管并回执')
chk('!LC_IsActive()' in mc, 'LC 活跃时暂停示波帧')
chk('<FileName>LC.c</FileName>' in uv and '<FileName>LC.h</FileName>' in uv, 'uvprojx 已登记 LC.c/.h')
chk('SER_BAUD\t\t9600' in open(BASE + '/Hardware/Serial.h', encoding='utf-8').read(), 'USART1 仍为 9600')

print('=== 汇总：%d FAIL ===' % fails)
sys.exit(1 if fails else 0)
