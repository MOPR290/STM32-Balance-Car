# -*- coding: utf-8 -*-
"""08B 扫频结果分析：角速度环 PI 相位滞后（-ωref 与电流指令）

约定
----
f：电脑下发的频率（Hz），默认 range(1.0, 0.3, 5) → 1.0, 1.3, ..., 4.9 Hz（14 点）
激励为“角度扫频”：固件 NCO 给出目标俯仰角 θref（±10°内）→ 05 角度环 P → ωref；
回传的第一通道 REF 是角度环输出 ωref（角速度 PI 输入），
第二通道 ACT 是 RateLoop_Update 的电流指令（角速度 PI 输出，mA）。

相位滞后的定义
--------------
角速度 PI 的对象是负增益，代码里误差取 (实测-目标)，相对目标多一个负号。
因此对 **-ωref** 与 **电流指令** 做鉴相：

    H(jω) = X_i / (-X_ωref)
    phase_lag_deg = -∠H(jω)     （正数=电流滞后于 -ωref，负=超前）

重点观察 1.5~3 Hz 的相位滞后，越小越好。

说明：文件后半部分仍保留项目 08 的开环反推/相位裕度函数，供历史对照；
08B 当前流程只使用 analyze_pi_lag / save_pi_lag_plot。

开环反推
--------
05 角速度环的误差取 (实测 - 目标)，对象是负增益，把回路画成标准负反馈：

    T(jω) = ωact / ωref = L / (1 + L),   L = -P·C（即环内一圈的总增益）
    ⇒ L = T / (1 - T) = X_act / (X_ref - X_act)

相位裕度
--------
定义在开环增益 |L| = 1（0 dB）的穿越频率 fc 上：

    PM = 180° + ∠L(jfc)

若给定扫频段内 |L| 没有降到 0 dB（本轮 1.0~4.9 Hz 即如此，见 README），
带内直接读数不存在。此时用 05 角速度环的物理结构做最小二乘模型外推：

    L(jω) ≈ -G·(Ki + j·Kp·ω)/(ω² + ω0²)·e^{-jωτ}

    Kp、Ki 是固件 PidRate（Q12 339 / 3）换算到 SI 的已知值，不拟合；
    G、ω0、τ 由实测 L 拟合（G 吸收电机转矩/电流环增益，ω0 是倒立摆不稳定极点，
    τ 吸收陀螺低通 + 1ms 零阶保持 + 电流环的等效滞后）。
外推结果明确标记为 extrapolated，与带内直接测量区分。
"""

import math

import numpy as np
from scipy.optimize import least_squares

from dds_phase_detector import closed_to_open

# ------------------------- 默认扫频设置（与需求一致） -------------------------
# 回传采样率：USART1→HC-04BLE 固定 9600，6 字节帧 × 50Hz = 300B/s（占 31%）
SAMPLE_RATE_HZ = 50.0
SAMPLE_MS = 20                          # 50Hz → 20ms 一个采样点
FREQ_MIN_HZ = 1.0       # 硬下限：低于 1Hz 的长周期摆幅大，PC 参数校验也拒绝
FREQ_START_HZ = FREQ_MIN_HZ  # 从 1Hz 开始扫频（1.0, 1.3, ..., 4.9 Hz）
FREQ_STEP_HZ = 0.3
FREQ_STOP_HZ = 5.0
AMP_DEG = 10.0                          # 默认角度指令幅值 10°（NCO 目标俯仰角 θref，硬限幅 ≤10°）
AMP_MAX_DEG = 10.0                      # 固件允许的最大角度幅值（Sweep_ParamOk: AMP_x10≤100）
AMP_X10 = int(round(AMP_DEG * 10))      # 下发用：0.1°
FOCUS_LO_HZ = 1.5                       # 重点观察下限
FOCUS_HI_HZ = 3.0                       # 重点观察上限
GYRO_DPS_PER_LSB = 0.00875
GYRO_RAD_PER_LSB = GYRO_DPS_PER_LSB * math.pi / 180.0

# 05 角速度环固件参数 → SI（A per rad/s 等）
KP_LSB = 339.0 / 4096.0                 # mA per 陀螺LSB
KI_LSB = 3.0 / 4096.0 / 0.001           # mA per 陀螺LSB per s
KP_SI = KP_LSB * 1e-3 / GYRO_RAD_PER_LSB
KI_SI = KI_LSB * 1e-3 / GYRO_RAD_PER_LSB


def make_freq_list_mhz(fmax=FREQ_STOP_HZ, start=FREQ_START_HZ, step=FREQ_STEP_HZ):
    """等价于 range(start, step, stop)：start, start+step, ... 严格小于 stop（Hz→mHz 整数）"""
    out = []
    k = 0
    while True:
        f = start + k * step
        if f >= fmax - 1e-9:
            break
        out.append(int(round(f * 1000.0)))
        k += 1
    return out


def coherent_timing(freq_mhz):
    """求最短的整数周期采集块，且落在 50Hz 采样网格上（20ms 的整数倍）

    条件：T_ms 为整数毫秒、T_ms % 20 == 0（采样点数 N = T_ms/20 为整数），
          且 f·T 为整数（整周期相干，矩形窗严格无泄漏）。
    返回 (T_ms, cycles_in_block)。
    """
    f = int(freq_mhz)
    g = math.gcd(f, 1_000_000)
    step_cycles = f // g                        # 周期为整数毫秒所需的最小周期数
    block_ms = 1_000_000 // g
    cycles = step_cycles
    while block_ms % SAMPLE_MS:
        cycles += step_cycles
        block_ms = cycles * 1_000_000 // f
    return block_ms, cycles


def analyze_point(freq_hz, ref_lsb, act_lsb, detector):
    """单频点：鉴相 → T → L → 质量指标"""
    ref_lsb = np.asarray(ref_lsb, dtype=np.float64)
    act_lsb = np.asarray(act_lsb, dtype=np.float64)
    pr = detector.measure(ref_lsb, freq_hz)
    pa = detector.measure(act_lsb, freq_hz)
    t_c = pa.x / pr.x
    l_c = closed_to_open(t_c)
    return {
        "f_hz": float(freq_hz),
        "ref_amp_dps": pr.amplitude * GYRO_DPS_PER_LSB,
        "act_amp_dps": pa.amplitude * GYRO_DPS_PER_LSB,
        "ref_phase_deg": pr.phase_deg,
        "act_phase_deg": pa.phase_deg,
        "ref_coherent": pr.coherent,
        "ref_cycles": pr.cycles,
        "ref_resid_pct": 100.0 * pr.residual_rms / max(pr.amplitude, 1e-12),
        "act_resid_pct": 100.0 * pa.residual_rms / max(pa.amplitude, 1e-12),
        "T_re": t_c.real, "T_im": t_c.imag,
        "T_mag_db": 20.0 * math.log10(abs(t_c)),
        "T_phase_deg": math.degrees(math.atan2(t_c.imag, t_c.real)),
        "L_re": l_c.real, "L_im": l_c.imag,
        "L_mag_db": 20.0 * math.log10(abs(l_c)),
        "L_phase_deg": math.degrees(math.atan2(l_c.imag, l_c.real)),
        "L_mag": abs(l_c),
        "samples": len(ref_lsb),
    }


# ------------------------- 幅值可行性预估（线性模型） -------------------------
# ------------------------- 角度幅值限幅 -------------------------
def clamp_angle_amp_x10(amp_x10):
    """把角度幅值（0.1° 单位）钳到固件允许的 1..100（0.1..10.0°）"""
    return max(1, min(int(amp_x10), int(round(AMP_MAX_DEG * 10))))


# ------------------------- 带内直接读相位裕度 -------------------------
def find_direct_pm(freqs_hz, l_complex):
    """在实测频点里找 |L| 由 >0dB 降到 <0dB 的穿越点，返回 dict 或 None"""
    f = np.asarray(freqs_hz, dtype=np.float64)
    L = np.asarray(l_complex, dtype=np.complex128)
    if len(f) < 2:
        return None
    mag_db = 20.0 * np.log10(np.maximum(np.abs(L), 1e-30))
    ph = np.unwrap(np.angle(L))
    order = np.argsort(f)
    f, mag_db, ph, L = f[order], mag_db[order], ph[order], L[order]
    for i in range(len(f) - 1):
        if mag_db[i] >= 0.0 > mag_db[i + 1]:
            denom = mag_db[i] - mag_db[i + 1]
            frac = mag_db[i] / denom if denom > 1e-12 else 0.0
            fc = math.exp(math.log(f[i]) + frac * (math.log(f[i + 1]) - math.log(f[i])))
            phc = ph[i] + frac * (ph[i + 1] - ph[i])
            pm = 180.0 + math.degrees(phc)
            return {"fc_hz": fc, "phase_deg": math.degrees(phc), "pm_deg": pm,
                    "pm_deg_wrapped": ((pm + 180.0) % 360.0) - 180.0,
                    "between_hz": (float(f[i]), float(f[i + 1]))}
    return None


# ------------------------- 模型外推（带外穿越） -------------------------
def loop_model(freqs_hz, G, w0, tau):
    """L(jω) = -G·(Ki + j Kp ω)/(ω² + ω0²)·e^{-jωτ}"""
    w = 2.0 * np.pi * np.asarray(freqs_hz, dtype=np.float64)
    return -G * (KI_SI + 1j * KP_SI * w) / (w ** 2 + w0 ** 2) * np.exp(-1j * w * tau)


def fit_loop_model(freqs_hz, l_complex, fmax_grid=60.0):
    """对实测 L 拟合 (G, w0, τ)，并给出外推穿越频率与相位裕度"""
    f = np.asarray(freqs_hz, dtype=np.float64)
    Lm = np.asarray(l_complex, dtype=np.complex128)
    w = 2.0 * np.pi * f

    def resid(p):
        G, w0, tau = p
        Lf = loop_model(f, G, w0, tau)
        r_mag = np.log(np.maximum(np.abs(Lf), 1e-30)) - np.log(np.maximum(np.abs(Lm), 1e-30))
        r_ph = np.angle(Lf / Lm)
        return np.concatenate([r_mag, r_ph])

    # 初值：用最低频幅值粗估 G（|L|_low ≈ G·Ki/ω0²），w0 取 17.6，τ 取 2.5ms
    f0 = f[0]
    L0 = Lm[0]
    w0_init = 17.62
    G_init = float(abs(L0) * (w0_init ** 2 + (2 * math.pi * f0) ** 2) / KI_SI)
    G_init = min(max(G_init, 20.0), 1000.0)
    x0 = np.array([G_init, w0_init, 0.0025])
    res = least_squares(resid, x0, bounds=([10.0, 3.0, 0.0], [3000.0, 100.0, 0.02]),
                        xtol=1e-13, ftol=1e-13, gtol=1e-13, max_nfev=20000)
    G, w0, tau = [float(v) for v in res.x]
    r = res.fun
    n = len(f)
    rms_mag = float(np.sqrt(np.mean(r[:n] ** 2)))
    rms_ph_deg = float(np.degrees(np.sqrt(np.mean(r[n:] ** 2))))

    # 外推到稠密频率网格，找 0 dB 穿越
    fg = np.logspace(math.log10(0.05), math.log10(fmax_grid), 6000)
    Lg = loop_model(fg, G, w0, tau)
    mag_db = 20.0 * np.log10(np.maximum(np.abs(Lg), 1e-30))
    ph_unw = np.unwrap(np.angle(Lg))
    cross = None
    for i in range(len(fg) - 1):
        if mag_db[i] >= 0.0 > mag_db[i + 1]:
            frac = mag_db[i] / (mag_db[i] - mag_db[i + 1])
            fc = math.exp(math.log(fg[i]) + frac * (math.log(fg[i + 1]) - math.log(fg[i])))
            phc = ph_unw[i] + frac * (ph_unw[i + 1] - ph_unw[i])
            pm = 180.0 + math.degrees(phc)
            cross = {"fc_hz": fc, "phase_deg": math.degrees(phc), "pm_deg": pm,
                     "pm_deg_wrapped": ((pm + 180.0) % 360.0) - 180.0}
            break

    # 增益裕度：穿越后相位首次穿过 -180°
    gm = None
    if cross is not None:
        for i in range(1, len(fg)):
            if fg[i] < cross["fc_hz"]:
                continue
            a = ph_unw[i - 1] + math.pi
            b = ph_unw[i] + math.pi
            if a >= 0.0 > b:
                frac = a / (a - b) if abs(a - b) > 1e-15 else 0.0
                f180 = math.exp(math.log(fg[i - 1]) + frac * (math.log(fg[i]) - math.log(fg[i - 1])))
                m180 = mag_db[i - 1] + frac * (mag_db[i] - mag_db[i - 1])
                gm = {"f180_hz": f180, "gain_margin_db": -m180}
                break

    return {
        "G": G, "w0_rad_s": w0, "tau_ms": tau * 1000.0,
        "Kp_si": KP_SI, "Ki_si": KI_SI,
        "fit_rms_mag": rms_mag, "fit_rms_phase_deg": rms_ph_deg,
        "fit_max_mag": float(np.max(np.abs(r[:n]))),
        "fit_max_phase_deg": float(np.degrees(np.max(np.abs(r[n:])))),
        "crossing": cross, "gain_margin": gm,
        "grid_f_hz": fg, "grid_L": Lg,
    }


def summarize(rows, fmax=60.0):
    """对完整扫频结果做带内/外推判定"""
    rows = sorted(rows, key=lambda r: r["f_hz"])
    f = np.array([r["f_hz"] for r in rows])
    L = np.array([complex(r["L_re"], r["L_im"]) for r in rows])
    T = np.array([complex(r["T_re"], r["T_im"]) for r in rows])
    direct = find_direct_pm(f, L)
    out = {"rows": rows, "freqs_hz": f, "L": L, "T": T,
           "direct_pm": direct, "extrapolated": None}
    # 3 个待拟合参数（G、ω0、τ），少于 3 个频点的拟合没有意义，不外推
    if direct is None and len(f) >= 3:
        out["extrapolated"] = fit_loop_model(f, L, fmax_grid=fmax)
        out["extrapolated_pm"] = out["extrapolated"]["crossing"]
    return out


# ------------------------- 出图 -------------------------
def _setup_matplotlib():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    return plt


def save_bode_plot(summary, out_png, title="项目05 角速度环 扫频法开环频率特性"):
    """Bode 图：实测点 + （无带内穿越时）模型外推曲线，并标注相位裕度"""
    plt = _setup_matplotlib()
    f = summary["freqs_hz"]
    L = summary["L"]
    mag_db = 20.0 * np.log10(np.abs(L))
    ph_deg = np.degrees(np.unwrap(np.angle(L)))
    ext = summary.get("extrapolated")

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(9.2, 7.6), sharex=True,
                                   gridspec_kw={"height_ratios": [1, 1], "hspace": 0.12})

    if ext is not None:
        fg = ext["grid_f_hz"]
        Lg = ext["grid_L"]
        ax1.semilogx(fg, 20.0 * np.log10(np.abs(Lg)), "--", color="#888888", lw=1.3,
                     label="模型外推（带外，拟合 G/ω0/τ）")
        ax2.semilogx(fg, np.degrees(np.unwrap(np.angle(Lg))), "--", color="#888888", lw=1.3,
                     label="模型外推（带外）")

    ax1.semilogx(f, mag_db, "o-", color="#1f77b4", lw=1.6, ms=5.5, label="实测 |L|（反推）")
    ax2.semilogx(f, ph_deg, "o-", color="#1f77b4", lw=1.6, ms=5.5, label="实测 ∠L（反推）")

    ax1.axhline(0.0, color="#cc3333", lw=1.0, ls=":")
    ax2.axhline(-180.0, color="#cc3333", lw=1.0, ls=":")
    ax1.set_ylabel("幅值 (dB)")
    ax2.set_ylabel("相位 (°)")
    ax2.set_xlabel("频率 (Hz)")
    ax1.grid(True, which="both", ls=":", lw=0.6, alpha=0.6)
    ax2.grid(True, which="both", ls=":", lw=0.6, alpha=0.6)
    ax1.set_xlim(0.1, 60.0)

    cross = None
    tag = ""
    if summary.get("direct_pm") is not None:
        cross = summary["direct_pm"]
        tag = "带内实测"
    elif ext is not None and ext.get("crossing") is not None:
        cross = ext["crossing"]
        tag = "模型外推"
    if cross is not None:
        fc = cross["fc_hz"]
        ax1.axvline(fc, color="#2ca02c", ls="--", lw=1.1)
        ax2.axvline(fc, color="#2ca02c", ls="--", lw=1.1)
        ax1.axvline(fc, color="#2ca02c", ls="--", lw=1.1)
        ax1.plot([fc], [0.0], "o", color="#2ca02c", ms=7)
        ax2.plot([fc], [cross["phase_deg"]], "o", color="#2ca02c", ms=7)
        ax2.annotate("", xy=(fc, -180.0), xytext=(fc, cross["phase_deg"]),
                     arrowprops=dict(arrowstyle="<->", color="#2ca02c", lw=1.4))
        ax2.text(fc * 1.06, (cross["phase_deg"] - 180.0) / 2.0,
                 "PM = %.1f°\nfc = %.2f Hz\n(%s)" % (cross["pm_deg"], fc, tag),
                 color="#1a7a1a", fontsize=10, va="center")
    else:
        ax1.text(0.03, 0.08, "扫频段内 |L| 未穿越 0 dB，模型外推也未找到穿越",
                 transform=ax1.transAxes, color="#aa3333")

    ax1.legend(loc="upper right", fontsize=9)
    ax2.legend(loc="lower left", fontsize=9)
    ax1.set_title(title)
    fig.subplots_adjust(left=0.10, right=0.97, top=0.94, bottom=0.08, hspace=0.12)
    fig.savefig(out_png, dpi=150)
    plt.close(fig)
    return out_png


# ------------------------- 08B：角速度 PI 相位滞后 -------------------------
def analyze_pi_lag(freq_hz, omega_ref_lsb, current_ma, detector):
    """单频点：-ωref 与电流指令鉴相，返回相位滞后及原始幅值/质量指标。

    REF=ωref 是角速度 PI 的输入（陀螺 LSB，角度环输出），
    ACT=电流指令是角速度 PI 的输出（mA，RateLoop_Update 的 BalCurCmd）。
    phase_lag_deg>0 表示电流指令滞后于 -ωref。
    """
    omega_ref_lsb = np.asarray(omega_ref_lsb, dtype=np.float64)
    current_ma = np.asarray(current_ma, dtype=np.float64)
    po = detector.measure(omega_ref_lsb, freq_hz)
    pc = detector.measure(current_ma, freq_hz)
    x_neg = -po.x
    h = pc.x / x_neg if abs(x_neg) > 1e-30 else 0j
    h_phase = math.degrees(math.atan2(h.imag, h.real))
    lag = -h_phase
    lag_wrapped = ((lag + 180.0) % 360.0) - 180.0
    om_amp_dps = po.amplitude * GYRO_DPS_PER_LSB
    cur_amp_ma = pc.amplitude
    return {
        "f_hz": float(freq_hz),
        "omega_ref_amp_dps": om_amp_dps,
        "current_amp_ma": cur_amp_ma,
        "omega_ref_amp_lsb": po.amplitude,
        "current_amp_lsb": pc.amplitude,
        "omega_ref_phase_deg": po.phase_deg,
        "current_phase_deg": pc.phase_deg,
        "phase_lag_deg": lag_wrapped,
        "H_mag": abs(h),
        "gain_ma_per_dps": (cur_amp_ma / om_amp_dps) if om_amp_dps > 1e-12 else float("nan"),
        "omega_ref_coherent": po.coherent,
        "omega_ref_cycles": po.cycles,
        "omega_ref_resid_pct": 100.0 * po.residual_rms / max(po.amplitude, 1e-12),
        "current_resid_pct": 100.0 * pc.residual_rms / max(pc.amplitude, 1e-12),
        "samples": len(omega_ref_lsb),
    }


def focus_rows(rows, lo=FOCUS_LO_HZ, hi=FOCUS_HI_HZ):
    """返回 1.5~3 Hz 重点频点（含端点）。"""
    return [r for r in sorted(rows, key=lambda x: x["f_hz"])
            if lo - 1e-9 <= r["f_hz"] <= hi + 1e-9]


def save_pi_lag_plot(rows, out_png, title="08B 角速度环 PI 相位滞后"):
    """画 -ωref 与电流指令的相位滞后曲线，并高亮 1.5~3 Hz。"""
    plt = _setup_matplotlib()
    rows = sorted(rows, key=lambda x: x["f_hz"])
    f = np.array([r["f_hz"] for r in rows], dtype=float)
    lag = np.array([r["phase_lag_deg"] for r in rows], dtype=float)

    fig, ax = plt.subplots(figsize=(9.2, 5.2))
    ax.axvspan(FOCUS_LO_HZ, FOCUS_HI_HZ, color="#ffe7a8", alpha=0.45,
               label="重点区间 %.1f~%.1f Hz" % (FOCUS_LO_HZ, FOCUS_HI_HZ))
    ax.semilogx(f, lag, "o-", color="#1f77b4", lw=1.6, ms=6.0,
                label="相位滞后  -ωref → 电流指令")
    ax.axhline(0.0, color="#cc3333", lw=1.0, ls=":")
    ax.set_xlabel("频率 (Hz)")
    ax.set_ylabel("相位滞后 (°)")
    ax.set_title(title)
    ax.grid(True, which="both", ls=":", lw=0.6, alpha=0.6)
    fmin = max(0.8, float(np.min(f)) * 0.9) if len(f) else 0.8
    fmax = float(np.max(f)) * 1.1 if len(f) else 5.0
    ax.set_xlim(fmin, fmax)
    ax.legend(loc="best", fontsize=9)
    fig.tight_layout()
    fig.savefig(out_png, dpi=150)
    plt.close(fig)
    return out_png
