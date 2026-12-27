# -*- coding: utf-8 -*-
"""数控鉴相器（DDS/NCO 正交解调）

原理
----
1. 数控振荡器（NCO）：32 位相位累加器，每个采样点加 phase_word = round(f/fs·2^32)；
   用 1024 点 1/4 波正弦表（Q15）折返拼出整周期，与固件 Sweep.c 同一张表、同一算法。
2. 正交混频：对输入序列 x[n]（已去直流均值）同时乘 NCO 的 cos、sin 两路本振：

       X = (2/Σw) · Σ w[n]·x[n]·(cosφ[n] + j·sinφ[n])

   若 x[n] = A·sin(2πf·n/fs + φ0)，相干采样（整数周期）时

       X = A·e^{jφ0}

   即一次得到幅值 A 与相对 NCO 起点的相位 φ0；直流与 2f 镜频分量在整数周期内
   积分严格为 0（矩形窗即理想低通）。
3. 非相干（采集窗不是整数周期）时自动换 Hann 窗压泄漏，并把窗增益除掉。
   本工程固件侧把采集窗选成整数周期，正常都走相干分支。

参考通道和实际通道用同一个 NCO 起点、同一个窗分别鉴相，再取比值：

       T(jω) = X_act / X_ref            （闭环传递函数，含测量链路延迟）
       L(jω) = T / (1 - T) = X_act / (X_ref - X_act)   （开环，推回用）
"""

import math

import numpy as np

QUARTER_BITS = 10                     # 每个象限 1024 点 → 整周期 4096 点
QUARTER_SIZE = 1 << QUARTER_BITS      # 1024


def _build_sine_q15():
    """与固件 Sweep.c 的 SweepSinQ15 完全一致：sin(2π·i/4096) × 32767，四舍五入"""
    return np.array(
        [int(round(32767 * math.sin(i * math.pi / (2 * QUARTER_SIZE)))) for i in range(QUARTER_SIZE)],
        dtype=np.int32,
    )


SIN_Q15 = _build_sine_q15()


def sin_from_phase(phase_u32):
    """输入 uint64 相位数组（低 32 位有效），返回 Q15 正弦值 int32 数组"""
    ph = np.asarray(phase_u32, dtype=np.uint64) & np.uint64(0xFFFFFFFF)
    quad = ((ph >> np.uint64(30)) & np.uint64(3)).astype(np.int64)
    idx = ((ph >> np.uint64(20)) & np.uint64(0x3FF)).astype(np.int64)
    tab = SIN_Q15.astype(np.int64)
    v = np.empty(ph.shape, dtype=np.int64)
    m0 = quad == 0
    m1 = quad == 1
    m2 = quad == 2
    m3 = quad == 3
    v[m0] = tab[idx[m0]]
    v[m1] = tab[1023 - idx[m1]]
    v[m2] = -tab[idx[m2]]
    v[m3] = -tab[1023 - idx[m3]]
    return v.astype(np.int32)


class NCO:
    """32 位相位累加数控振荡器（与固件 Sweep_NextRef 的相位字一致）"""

    def __init__(self, freq_hz, fs_hz):
        self.fs = float(fs_hz)
        self.freq = float(freq_hz)
        # 固件按“每 1ms 加一次”算相位增量：F_mHz × 2^32 / 1e6；
        # 这里采样率是 500Hz（2ms 一点），等价于 f/fs × 2^32
        self.phase_word = int(round(self.freq / self.fs * (1 << 32))) & 0xFFFFFFFF

    def phases(self, n):
        """返回从相位 0 开始的 n 个采样点相位（uint64，低 32 位）"""
        k = np.arange(n, dtype=np.uint64)
        return (k * np.uint64(self.phase_word)) & np.uint64(0xFFFFFFFF)

    def sin_cos(self, n):
        ph = self.phases(n)
        s = sin_from_phase(ph).astype(np.float64) / 32768.0
        c = sin_from_phase((ph + np.uint64(1 << 30)) & np.uint64(0xFFFFFFFF)).astype(np.float64) / 32768.0
        return s, c


class PhaseResult:
    """单通道鉴相结果"""

    __slots__ = ("x", "freq_hz", "amplitude", "phase_rad", "dc", "coherent",
                 "cycles", "residual_rms", "window")

    def __init__(self, **kw):
        for k, v in kw.items():
            setattr(self, k, v)

    @property
    def phase_deg(self):
        return math.degrees(self.phase_rad)

    def __repr__(self):
        return ("PhaseResult(f=%.3fHz, |X|=%.4g, φ=%.2f°, coh=%s, cyc=%.3f)"
                % (self.freq_hz, self.amplitude, self.phase_deg, self.coherent, self.cycles))


class DDSPhaseDetector:
    """数控鉴相器：NCO 正交混频 + 整周期积分（低通）"""

    def __init__(self, fs_hz=500.0, coherent_tol=1e-3):
        self.fs = float(fs_hz)
        self.coherent_tol = float(coherent_tol)

    def measure(self, x, freq_hz):
        """对序列 x（任意实数单位）在 freq_hz 处鉴相，返回 PhaseResult"""
        x = np.asarray(x, dtype=np.float64).ravel()
        n = x.size
        if n < 8:
            raise ValueError("采样点太少: %d" % n)
        raw_mean = float(np.mean(x))
        x = x - raw_mean                 # 去直流：避免直流分量经有限窗泄漏进基波
        nco = NCO(freq_hz, self.fs)
        s, c = nco.sin_cos(n)
        cycles = freq_hz * n / self.fs
        coherent = abs(cycles - round(cycles)) < self.coherent_tol
        if coherent:
            w = np.ones(n, dtype=np.float64)
            window = "boxcar"
        else:
            # 周期性 Hann 窗（DFT-even），主瓣宽但旁瓣衰减快；幅值用 Σw 归一
            w = 0.5 - 0.5 * np.cos(2.0 * np.pi * np.arange(n) / n)
            window = "hann"
        scale = 2.0 / float(np.sum(w))
        xw = w * x
        xs = scale * float(np.sum(xw * s))     # 正弦分量系数（与 sin 本振相关）
        xc = scale * float(np.sum(xw * c))     # 余弦分量系数（与 cos 本振相关）
        # 约定基波 = xs·sin(2πft) + xc·cos(2πft) = A·sin(2πft + φ)
        # ⇒ X = xs + j·xc = A·e^{jφ}；两通道用同一 NCO、同一窗，比值即真实相位差
        phasor = complex(xs, xc)
        # 用两路正交投影重构基波，算残差（衡量噪声/谐波/漂移占比）
        recon = xs * s + xc * c
        resid = x - recon
        resid_rms = float(np.sqrt(np.mean(resid ** 2))) if n else 0.0
        return PhaseResult(x=phasor, freq_hz=float(freq_hz),
                           amplitude=abs(phasor), phase_rad=math.atan2(phasor.imag, phasor.real),
                           dc=raw_mean, coherent=bool(coherent), cycles=cycles,
                           residual_rms=resid_rms, window=window)

    def loop_phasors(self, ref, act, freq_hz):
        """同一 NCO 起点分别对参考/实际鉴相，返回 (X_ref, X_act)"""
        return self.measure(ref, freq_hz), self.measure(act, freq_hz)


def closed_to_open(t_complex):
    """闭环 T = Act/Ref 反推开环：L = T/(1-T)（对应负反馈 Act/Ref = L/(1+L)）"""
    t_complex = complex(t_complex)
    if abs(1.0 - t_complex) < 1e-12:
        raise ZeroDivisionError("1 - T = 0，闭环增益为 1 无法反推开环")
    return t_complex / (1.0 - t_complex)
