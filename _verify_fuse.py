# -*- coding: utf-8 -*-
"""测速互补滤波（EMF 快通道 + 编码器绝对基准）的校验：
   A. 源码层：02C / 07C 都实现了“带余数积分 + 编码器判静止”的互补融合；
      02C 重新接上编码器，50ms 一拍，且旧的 EmfTick 已移除
   B. 数值层：按 C 的整数运算逐拍复刻 SpeedRPM_Update，喂合成转速
      · 稳态误差：新算法 vs 旧算法（无余数）vs 固定权重 α
      · EMF 慢漂时能否跟上
      · 收敛时间（τ=1.6s）
      · 静止时是否归零、1 个计数（2.94rpm）时是否会误归零
"""
import os, re, sys

sys.stdout.reconfigure(encoding='utf-8')
ROOT = os.path.dirname(os.path.abspath(__file__))

ok = bad = 0
def chk(c, msg):
    global ok, bad
    if c: ok += 1; print('PASS', msg)
    else: bad += 1; print('FAIL', msg)

def read(*parts):
    p = os.path.join(ROOT, *parts)
    return open(p, 'rb').read().decode('utf-8', 'replace').replace('\r\n', '\n')

# ---------------- A. 源码层 ----------------
for proj in ('02C-反电动势测速速度环', '07C-互补滤波测速'):
    sl = read(proj, 'Hardware', 'SpeedLoop.c')
    chk('SpdRemL &= (int32_t)((1 << SL_FUSE_TI_SHIFT) - 1);' in sl,
        '%s：积分器带余数（稳态误差不再被 2rpm 的整除死区卡住）' % proj)
    chk('if (EncQ4L == 0 && ActL > -SL_FUSE_DB && ActL < SL_FUSE_DB)' in sl,
        '%s：静止死区只在编码器 0 计数时生效' % proj)
    chk('ErrL = EncQ4L - FuseL;' in sl and 'ActL = (FuseL + ErrL / (int32_t)(1 << SL_FUSE_KP_SHIFT) + 8) >> 4;' in sl,
        '%s：e = n_enc − n̂，P 只进输出，Q4→rpm 四舍五入' % proj)
    chk('SL_PI_KP_SHIFT' not in sl and 'SL_EMF_DB' not in sl, '%s：旧宏名已清理' % proj)

sl02 = read('02C-反电动势测速速度环', 'Hardware', 'SpeedLoop.c')
chk('SpeedLoop_EmfTick' not in sl02 and 'EmfAccL' not in sl02, '02C：旧的 50ms 均值窗口已移除')
chk('SpdFiltL += (((int32_t)EmfSpdL << 4) - SpdFiltL) >> SL_FILT_SHIFT;' in sl02,
    '02C：EMF 快通道改为 1ms 估算值的 8ms 低通')
m02 = read('02C-反电动势测速速度环', 'User', 'main.c')
chk('EncL = Encoder_Get(1);' in m02 and 'SpeedLoop_Update(EncL, EncR);' in m02,
    '02C：main 重新读编码器并传给速度环（绝对基准）')
chk('if (EncDiv >= SL_TS_MS)' in m02, '02C：速度环/编码器窗口回到 50ms（原来是 10ms，与 50ms 的 PI 参数不符）')

# ---------------- B. 数值层 ----------------
def cdiv(a, b):
    """C 的整数除法：向 0 截断"""
    q = abs(a) // abs(b)
    return q if (a >= 0) == (b > 0) else -q

TI_SHIFT, KP_SHIFT, DB, BIAS_MAX = 5, 3, 3, 150
ENC_Q12 = 12042          # 编码器 50ms 增量 -> rpm，Q12
SUB = 50                 # 每拍 50ms 内的 1ms 子步数

class Plant:
    """电机 + 两种传感器的简化模型：真转速恒定，EMF 带慢偏置与噪声，编码器按 50ms 计数"""
    def __init__(self, rpm, bias, noise=0.0, seed=1):
        self.rpm, self.bias, self.noise, self.rng = rpm, bias, noise, seed
        self.filt = int(rpm * 16)          # SpdFilt，Q4
    def tick(self, drift=0.0):
        # 50 个 1ms 子步：SpdFilt 跟踪 (真值 + 偏置 + 噪声)
        x = self.rng
        for _ in range(SUB):
            x = (1103515245 * x + 12345) & 0x7FFFFFFF
            n = (x / 0x7FFFFFFF - 0.5) * 2 * self.noise
            emf = self.rpm + self.bias + n
            self.filt += (int(emf * 16) - self.filt) >> 3      # 1/8 一阶低通，τ=8ms
        self.bias += drift / 20.0                             # drift 单位 rpm/s
        self.rng = x
        enc = int(round(self.rpm * 50.0 / 1000.0 * 44.0 * 9.27666 / 60.0))   # 50ms 计数
        return self.filt, enc

def run(model, ticks, plant, drift=0.0, keep=None):
    """model: 'new' | 'old'(无余数) | 'alpha'(固定权重 1/8)"""
    bias = rem = 0
    hist = []
    for _ in range(ticks):
        filt, enc = plant.tick(drift)
        encq4 = (enc * ENC_Q12) >> 8
        if model == 'alpha':
            act = (7 * filt + 1 * encq4) >> 3                  # n̂ = 7/8·emf + 1/8·enc（Q4）
            act = (act + 8) >> 4
        else:
            fuse = filt + bias
            err = encq4 - fuse
            act = (fuse + cdiv(err, 1 << KP_SHIFT) + 8) >> 4   # +8：Q4转rpm四舍五入
            if encq4 == 0 and -DB < act < DB:
                act = 0
            if model == 'new':
                rem += err
                bias += rem >> TI_SHIFT
                rem &= (1 << TI_SHIFT) - 1
            else:
                bias += cdiv(err, 1 << TI_SHIFT)               # 旧写法：没有余数
            bias = max(-(BIAS_MAX << 4), min(BIAS_MAX << 4, bias))
        hist.append(act)
    return hist

def mean(v):
    return sum(v) / float(len(v)) if v else 0.0

def steady_bias(model, emf_bias, ticks=800):
    """无噪声稳态：EMF 固定偏高 emf_bias，返回最后 100 拍均值与编码器均值之差"""
    pl = Plant(200, emf_bias, 0.0)
    h = run(model, ticks, pl)
    enc_mean = ((200 * 50.0 / 1000.0 * 44.0 * 9.27666 / 60.0).__round__()) * 2.939946
    return mean(h[-100:]) - enc_mean

print('--- 稳态误差扫描（真转速 200rpm，EMF 偏置 −20…+20rpm，无噪声）---')
worst_new = max(abs(steady_bias('new', b)) for b in [x * 0.5 for x in range(-40, 41, 4)])
worst_old = max(abs(steady_bias('old', b)) for b in [x * 0.5 for x in range(-40, 41, 4)])
worst_alf = max(abs(steady_bias('alpha', b)) for b in [x * 0.5 for x in range(-40, 41, 4)])
print('  最坏稳态误差：新 %.2f rpm / 旧 %.2f rpm / 固定α %.2f rpm' % (worst_new, worst_old, worst_alf))
chk(worst_new < 0.6, '新算法全偏置区间内最坏稳态误差 %.2f rpm（只剩编码器量化 ±1.47rpm 的一半）' % worst_new)
chk(worst_old > worst_new + 0.5, '旧写法（无余数）最坏 %.2f rpm，比新算法差一个量级' % worst_old)
chk(worst_alf > 10, '固定权重 α=1/8 的写法最坏 %.2f rpm（≈7/8×偏置）' % worst_alf)

print('--- 噪声下（真转速 200rpm，EMF 偏置 +15rpm，噪声 ±5rpm，跑 60s）---')
h_new = run('new', 1200, Plant(200, 15, 5.0))
print('  末段均值 %.2f rpm（编码器 199.91 rpm）' % mean(h_new[-200:]))
chk(abs(mean(h_new[-200:]) - 199.91) < 0.5, '有噪声时均值误差 %.2f rpm' % (mean(h_new[-200:]) - 199.91))

print('--- EMF 慢漂跟踪（偏置 0 → +100rpm，2rpm/s）---')
h_drift = run('new', 1200, Plant(200, 0, 3.0), drift=2.0)
e_drift = mean(h_drift[-200:]) - 199.91
print('  稳态滞后 %+.2f rpm（理论 ≈ 漂移率×Ti = 2×1.6 = 3.2rpm）' % e_drift)
chk(1.0 < e_drift < 6.0, '漂移跟踪滞后 %.2f rpm，与 Ti=1.6s 吻合，不会越拖越远' % e_drift)

print('--- 收敛时间（EMF 突然偏 90rpm，看误差到 5% 需要多久）---')
pl = Plant(200, 90, 0.0)
h_step = run('new', 400, pl)
idx = None
for i, v in enumerate(h_step):
    if abs(v - 199.91) < 0.05 * 90:
        idx = i
        break
print('  首拍误差 %.1frpm，第 %s 拍（%s s）进入 ±5%%' % (h_step[0] - 199.91, idx, (idx or 0) * 0.05))
chk(idx is not None and 2.0 <= idx * 0.05 <= 8.0,
    '收敛时间 %s s，与 Ti=1.6s 的 3~4 倍一致' % ((idx or 0) * 0.05))

print('--- 静止与低速 ---')
h_still = run('new', 200, Plant(0, 10, 4.0))
chk(all(v == 0 for v in h_still[-100:]), '真静止（编码器 0 计数）时融合值始终为 0')
h_one = run('new', 600, Plant(2.9399, 0, 2.0))
chk(abs(mean(h_one[-100:]) - 2.94) < 1.0, '1 个计数（2.94rpm）时融合值 %.2f rpm，没有被死区吃掉'
    % mean(h_one[-100:]))

print('=== %d PASS / %d FAIL ===' % (ok, bad))
