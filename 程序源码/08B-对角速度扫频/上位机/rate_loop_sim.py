# -*- coding: utf-8 -*-
"""项目05“角度扫频 + 角度环 + 角速度环”的 1ms 离散仿真（离线验证 / --sim 模式用）

对象（04-系统建模，l=60mm）：
    Θ/I = -151.03 / (s² - 17.62²)   [rad per A]
    ⇒ ω̇ = 310.46·θ - 0.15103·i[mA]  （θ̈ = ...，ω = θ̇）
控制器（05-直立环与速度环，原样搬运）：
    角度环   1ms P ：  ωref = Kp·(θref - θ)          // KpQ=20000, ±BAL_RATE_MAX(±90°/s)
    角速度环 1ms PI：  MyPID_Compute(Ref=ωact, Act=ωref)（误差反着取，对象负增益）
        KpQ=339, KiQ=3, KdQ=0, OutMax=1200mA, QBits=12
    输出限幅 ±BAL_CUR_MAX = ±1200mA，两轮同电流
激励（与固件 Sweep.c 逐位一致）：
    NCO 生成目标俯仰角 θref（角度LSB，1°=65536/360=182.044LSB）：
    32 位相位累加器 PhaseInc = F_mHz × 2^32 // 1e6，每 1ms 一步；
    1024 点 1/4 波 Q15 表；AmpLSB = (Amp_x10×18204+500)//1000（Amp_x10 单位 0.1°，上限 100 → ±10.0°=1820 LSB）；
    θref = (sin_q15 × AmpLSB) >> 15；
    回传 REF = 角度环输出 ωref（陀螺LSB，角速度 PI 输入），
         ACT = RateLoop_Update 输出电流指令（mA，角速度 PI 输出）。
测量链路：
    陀螺 2kHz 读取 → 每轴一阶低通 α=51/256（Q6 整数状态，与 Attitude.c 一致）
    → 1kHz 采样供角速度环；1 LSB = 8.75 mdps = 1.527163e-4 rad/s
电流环：
    按一阶滞后 τ=1/(2π·250Hz) 近似（05 电流环穿越约 250Hz）
    采集窗内每 20 个 1ms 样本取均值 → 50Hz，按 6 字节二进制帧打包（9600 蓝牙预算）。

仿真用途（单频点角度/角速度环测量链；固件的转向环和点间连续载波不在此模型内）：
    · --sim 模式下替代真实串口设备，把同样的二进制帧交给上位机解析/鉴相；
    · 验证脚本里与理论开环（含滤波器/延迟）对照，核对数控鉴相器与反推公式。
"""

import math
import struct

import numpy as np
from scipy.linalg import expm

from dds_phase_detector import sin_from_phase

# ------------------------- 物理与固件常量 -------------------------
W2 = 17.62 ** 2                 # 310.46 rad²/s²，不稳定极点平方（04 模型）
KTH_MA = -151.03e-3             # rad/s² per mA（电流→角加速度，负号：正电流使车后仰）
GYRO_DPS_PER_LSB = 0.00875      # LSM6DS3 ±245dps：8.75 mdps/LSB
GYRO_RAD_PER_LSB = GYRO_DPS_PER_LSB * math.pi / 180.0
ANG_LSB_PER_DEG = 65536.0 / 360.0     # Att_Pitch16/BalTheta 角度刻度：1° = 182.044 LSB
AMP_MAX_X10 = 100                     # 角度幅值上限 10.0°（0.1° 单位）

# 05 固件参数（User/main.c 的 MyPID_Init(&PidRate, 339, 3, 0, 1200, 12)）
RATE_KPQ = 339
RATE_KIQ = 3
RATE_OUTMAX_MA = 1200
RATE_QBITS = 12

# 05 角度环参数（MyPID_Init(&PidAng, 20000, 0, 0, BAL_RATE_MAX=10286, 12)）
ANG_KPQ = 20000
ANG_KIQ = 0
ANG_KDQ = 0
ANG_OUTMAX = 10286
ANG_QBITS = 12

# 陀螺 2kHz 一阶低通（Attitude.h：ATT_LPF_ALPHA_NUM=51，DEN=256，STATE_SHIFT=6）
LPF_NUM = 51
LPF_SHIFT = 6

# 电流环一阶近似
CUR_TAU = 1.0 / (2.0 * math.pi * 250.0)

# 05 倒地保护：BAL_FALL_LSB=7282（角度 LSB，1 LSB = 360/65536°）→ 40°
BAL_FALL_LSB = 7282
FALL_RAD = BAL_FALL_LSB * (2.0 * math.pi / 65536.0)

DT = 0.0005                     # 仿真子步 0.5ms（2kHz）
A = np.array([[0.0, 1.0], [W2, 0.0]])
B = np.array([[0.0], [KTH_MA]])
_M = expm(np.block([[A, B], [np.zeros((1, 2)), np.zeros((1, 1))]]) * DT)
AD = _M[:2, :2]
BD = _M[:2, 2]                  # ω 初值 0，电流 mA
CUR_ALPHA = 1.0 - math.exp(-DT / CUR_TAU)


def amp_x10_to_angle_lsb(amp_x10):
    """0.1° → (Amp_x10×18204+500)//1000 角度LSB（与 Sweep.c 相同）；10.0°→100→1820 LSB"""
    return (int(amp_x10) * 18204 + 500) // 1000


def phase_inc_from_mhz(freq_mhz):
    """32 位相位增量：F_mHz × 2^32 / 1e6（每 1ms 一步）"""
    return (int(freq_mhz) << 32) // 1000000


def nco_ref_at(ms, freq_mhz, amp_x10):
    """第 ms 个 1ms 拍的目标俯仰角 θref（角度 LSB），与固件 Sweep_NextRef 逐位一致"""
    inc = phase_inc_from_mhz(freq_mhz)
    ph = (int(ms) * inc) & 0xFFFFFFFF
    s = int(sin_from_phase(np.array([ph], dtype=np.uint64))[0])
    return (s * amp_x10_to_angle_lsb(amp_x10)) >> 15


class PidAng05:
    """05 AngleLoop_Update 的逐位复刻（Kd=0，纯 P）"""

    def __init__(self):
        self.LastAct = 0
        self.FirstRun = True

    def reset(self):
        self.LastAct = 0
        self.FirstRun = True

    def update(self, ThetaRef, ThetaAct):
        u = ANG_KPQ * (int(ThetaRef) - int(ThetaAct))
        # FirstRun 首拍 D=0；KdQ=0 时 D 恒 0，仍保留 FirstRun 语义
        if self.FirstRun:
            self.FirstRun = False
        else:
            D = (int(ThetaAct) - self.LastAct) * ANG_KDQ
            u -= D
        self.LastAct = int(ThetaAct)
        u >>= ANG_QBITS                     # 与 C 有符号右移（算术移位）一致
        if u > ANG_OUTMAX:
            u = ANG_OUTMAX
        if u < -ANG_OUTMAX:
            u = -ANG_OUTMAX
        return int(u)


class PidRate05:
    """MyPID_Compute 的逐位复刻（只保留 05 角速度环用到的字段）"""

    def __init__(self):
        self.KpQ = RATE_KPQ
        self.KiQ = RATE_KIQ
        self.OutMaxQ = RATE_OUTMAX_MA << RATE_QBITS
        self.Integ = 0

    def reset(self):
        self.Integ = 0

    def compute(self, Ref, Act):
        E = int(Ref) - int(Act)
        P = E * self.KpQ
        I = self.Integ + E * self.KiQ
        D = 0
        U = P + I + D
        if U > self.OutMaxQ:
            U = self.OutMaxQ
            if E > 0:
                I = self.Integ
        elif U < -self.OutMaxQ:
            U = -self.OutMaxQ
            if E < 0:
                I = self.Integ
        if I > self.OutMaxQ:
            I = self.OutMaxQ
        elif I < -self.OutMaxQ:
            I = -self.OutMaxQ
        self.Integ = I
        return U >> RATE_QBITS


def _clamp_i16(v):
    if v > 32767:
        return 32767
    if v < -32768:
        return -32768
    return int(v)


# 每 20 个 1ms 拍合成 1 个 50Hz 样本（与 Sweep.c SWEEP_SAMPLE_CNT 一致）
FRAME_SAMPLE_CNT = 20
FRAME_LEN = 6
SEQ_MASK = 0x7F


def _div_trunc(v, d):
    """C 语言整数除法：向零截断"""
    v = int(v)
    return -((-v) // d) if v < 0 else v // d


def _encode_frame(seq, ref, act):
    """6 字节帧：80|seq7 refL refH actL actH chk（与 Sweep.c 逐位一致）"""
    h = 0x80 | (int(seq) & SEQ_MASK)
    r = int(ref) & 0xFFFF
    a = int(act) & 0xFFFF
    b = (h, r & 0xFF, (r >> 8) & 0xFF, a & 0xFF, (a >> 8) & 0xFF)
    chk = 0
    for x in b:
        chk ^= x
    return bytes(b + (chk,))


class RateLoopSim05:
    """05 角速度环 1ms 离散仿真（可注入扫频激励，输出与固件一致的二进制帧）"""

    def __init__(self, quantize=True, noise_lsb=0.0, seed=0):
        self.quantize = bool(quantize)
        self.noise_lsb = float(noise_lsb)
        self.rng = np.random.default_rng(seed)

    # ---- 整数路径（与固件逐位一致：量化 + 整数 PID/滤波/打包） ----
    def run_point(self, freq_mhz, amp_x10, settle_ms, cap_ms, pid=None):
        """跑一个频点，返回 dict(frames=bytes, ref=ωref[], cur=电流指令[], theta_ref[], theta_act[], ...)"""
        pid = pid or PidRate05()
        pid.reset()
        pid_ang = PidAng05()
        theta, omega = 0.0, 0.0
        i_act = 0.0
        gyro_state = 0                # Q6 整数状态，初值 0（已校零偏、静止）
        gyro_out = 0
        seq = 0
        sum_ref = sum_cur = 0
        scnt = 0
        frames = bytearray()
        refs, curs = [], []
        th_refs, th_acts = [], []
        abort = 0
        ms = 0

        for ms in range(settle_ms + cap_ms):
            # 与固件 TIM1 1ms 同一判定位置：先看倾角，超 40° 立即中止，
            # 本拍不再推进 NCO、不再跑角度环/角速度环、不再回传帧
            theta_lsb = int(round(theta * 65536.0 / (2.0 * math.pi)))
            if abs(theta_lsb) > BAL_FALL_LSB:
                abort = 1
                break
            theta_ref = nco_ref_at(ms, freq_mhz, amp_x10)       # 角度目标 θref，角度LSB（当前上限±10°内）
            rate_ref = pid_ang.update(theta_ref, theta_lsb)     # 05 角度环 P → ωref，陀螺LSB
            act = _clamp_i16(gyro_out)

            # RateLoop_Update：Ref/Act 对调交给 MyPID_Compute，误差 = act - rate_ref
            u = pid.compute(Ref=act, Act=rate_ref)
            if u > RATE_OUTMAX_MA:
                u = RATE_OUTMAX_MA
            elif u < -RATE_OUTMAX_MA:
                u = -RATE_OUTMAX_MA

            if ms >= settle_ms:
                # 与固件 Sweep_Tick1ms 一致：20 拍累加取均值（C 除法向零截断）
                sum_ref += rate_ref
                sum_cur += _clamp_i16(u)
                th_refs.append(theta_ref)
                th_acts.append(theta_lsb)
                scnt += 1
                if scnt >= FRAME_SAMPLE_CNT:
                    avg_ref = _div_trunc(sum_ref, FRAME_SAMPLE_CNT)
                    avg_cur = _div_trunc(sum_cur, FRAME_SAMPLE_CNT)
                    sum_ref = sum_cur = 0
                    scnt = 0
                    frames += _encode_frame(seq, avg_ref, avg_cur)
                    seq = (seq + 1) & SEQ_MASK
                    refs.append(avg_ref)
                    curs.append(avg_cur)

            # 两个 0.5ms 子步：车体对象 + 电流环一阶滞后 + 2kHz 陀螺采样低通
            for _ in range(2):
                x = AD @ np.array([theta, omega]) + BD * i_act
                theta, omega = float(x[0]), float(x[1])
                i_act += (u - i_act) * CUR_ALPHA
                raw = omega / GYRO_RAD_PER_LSB
                if self.noise_lsb > 0.0:
                    raw += float(self.rng.normal(0.0, self.noise_lsb))
                raw_i = int(round(raw))
                gyro_state += (((raw_i << LPF_SHIFT) - gyro_state) * LPF_NUM) >> 8
                gyro_out = gyro_state >> LPF_SHIFT

        return {"frames": bytes(frames), "ref": np.array(refs, dtype=np.int16),
                "cur": np.array(curs, dtype=np.int16), "seq": seq,
                "theta_ref": np.array(th_refs, dtype=np.int16),
                "theta_act": np.array(th_acts, dtype=np.int16),
                "abort": abort, "elapsed_ms": ms}
