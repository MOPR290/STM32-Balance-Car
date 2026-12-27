#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""上位机/固件一致性自检（不需硬件）

运行：
    python self_test.py

检查项：
  1. NCO 查表正弦与 Q15 直接公式的误差（与 Sweep.c 同一张 1024 点 1/4 波表）
  2. 数控鉴相器：相干/加 Hann 窗两种情况下幅值、相位精度（含直流、噪声）
  3. -ωref → 电流指令相位滞后定义：已知滞后/符号的合成信号鉴相
  4. 6 字节二进制帧解析（50Hz/9600 蓝牙）：失步、校验错、序号跳变、文本夹杂
  5. 05 角度环+角速度环离散仿真：第二通道确实是电流指令，帧与数组一致
  6. 角度扫频 10° 限幅：幅值换算、角度环稳车不 abort、θref 峰值≤10°
"""

import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from dds_phase_detector import (                       # noqa: E402
    DDSPhaseDetector, NCO, SIN_Q15, sin_from_phase,
)
from rate_loop_sim import (                            # noqa: E402
    FALL_RAD, RateLoopSim05, _encode_frame, amp_x10_to_angle_lsb,
)
from sweep_analysis import (                           # noqa: E402
    analyze_pi_lag, clamp_angle_amp_x10, coherent_timing, make_freq_list_mhz,
)


def _print_result(name, ok, detail):
    print("[%s] %-38s %s" % ("PASS" if ok else "FAIL", name, detail))
    return ok


def test_sine_table():
    ph = (np.arange(4096, dtype=np.uint64) << np.uint64(20))
    v = sin_from_phase(ph).astype(np.float64) / 32768.0
    ref = np.sin(2.0 * np.pi * np.arange(4096) / 4096.0)
    err = float(np.max(np.abs(v - ref))) * 32767.0
    rms = float(np.sqrt(np.mean((v - ref) ** 2))) * 32767.0
    # 固件 1/4 波表为 1024 点，象限折返用 1023-idx（90° 处差一个表步长 = 0.088°），
    # 因此相对理想 sin 会有 max≈50 LSB、rms≈26 LSB 的固定相位折返误差；
    # 固件激励与上位机 NCO 用同一张表、同一折返，两通道比值里抵消。
    ok = err <= 60.0 and rms < 30.0
    return _print_result("NCO 波表正弦 vs 理想 sin", ok,
                         "max=%.1f LSB, rms=%.1f LSB (Q15=32767)" % (err, rms))


def test_phase_detector():
    det = DDSPhaseDetector(fs_hz=50.0)
    A = 30.0 / 0.00875              # 30°/s → 3429 LSB
    ok = True

    # --- 相干采样：2.4Hz，50Hz 采样块 2.5s = 125 点 = 6 个整周期 ---
    fm = 2400
    t_block, cyc = coherent_timing(fm)
    n = int(round(t_block * 50 / 1000))
    assert abs(cyc - 6.0) < 1e-9 and n == 125
    t = np.arange(n) / 50.0
    phi_true = math.radians(37.0)
    x = A * np.sin(2 * math.pi * 2.4 * t + phi_true) + 123.0
    r = det.measure(x, 2.4)
    amp_err = abs(r.amplitude - A)
    phi_err = abs((r.phase_deg - 37.0 + 180.0) % 360.0 - 180.0)
    # 相干本振也查同一张 1024 点表，对理想正弦幅值约有 0.05% 固定偏差（~1.8 LSB）
    ok &= (r.coherent and r.window == "boxcar" and amp_err < 4.0 and phi_err < 0.02)
    print("      相干 2.4Hz (6周期): |X|=%.3f (真 %.3f), φ=%.4f° (真 37°), coh=%s" %
          (r.amplitude, A, r.phase_deg, r.coherent))

    # --- 相干 + 高斯噪声 2LSB + 直流 123 ---
    rng = np.random.default_rng(1)
    xn = x + rng.normal(0.0, 2.0, n)
    rn = det.measure(xn, 2.4)
    amp_err_n = abs(rn.amplitude - A)
    phi_err_n = abs((rn.phase_deg - 37.0 + 180.0) % 360.0 - 180.0)
    ok &= (amp_err_n < 2.0 and phi_err_n < 0.05)
    print("      相干+2LSB 噪声:      |X|=%.3f (误差 %.3f LSB), φ误差 %.4f°" %
          (rn.amplitude, amp_err_n, phi_err_n))

    # --- 非相干：4s=200 点 @50Hz，2.4Hz×4s=9.6 周期 → Hann 窗 ---
    n2 = 200
    t2 = np.arange(n2) / 50.0
    x2 = A * np.sin(2 * math.pi * 2.4 * t2 + phi_true) + 123.0
    r2 = det.measure(x2, 2.4)
    amp_err2 = abs(r2.amplitude - A)
    phi_err2 = abs((r2.phase_deg - 37.0 + 180.0) % 360.0 - 180.0)
    # Hann 主瓣稍宽，查表本振的固定增益误差 (~0.09%) 会略大，阈值放到 4 LSB (0.12%)
    ok &= ((not r2.coherent) and r2.window == "hann" and amp_err2 < 4.0 and phi_err2 < 0.2)
    print("      非相干 Hann (9.6周期): |X|=%.3f (误差 %.3f LSB), φ误差 %.4f°, win=%s" %
          (r2.amplitude, amp_err2, phi_err2, r2.window))

    # --- NCO 相位字与固件公式一致（F_mHz = freq_hz×1000，每 1ms 步进） ---
    f_mhz = 4800
    inc_fw = (f_mhz << 32) // 1000000
    inc_py = NCO(4.8, 50.0).phase_word
    # 50Hz 每 20ms 一步：应等于 20×固件每 ms 增量（允许 20 LSB 取整差）
    ok &= (abs(inc_py - 20 * inc_fw) <= 20)
    print("      NCO 相位字: py=%d, 20×固件=%d (差 %d)" % (inc_py, 20 * inc_fw, inc_py - 20 * inc_fw))
    return _print_result("数控鉴相器幅值/相位精度", ok,
                         "相干误差 %.3f LSB/%.4f°, Hann %.3f LSB/%.4f°" %
                         (amp_err, phi_err, amp_err2, phi_err2))


def test_pi_lag_definition():
    """已知相位滞后的合成信号：验证 -ωref 与电流指令的符号/相位定义"""
    det = DDSPhaseDetector(50.0)
    f_hz = 2.0
    cap_ms = 3000                                # 2Hz → 6 个整周期
    n = cap_ms // 20
    t = np.arange(n) / 50.0
    amp_om = 3429.0                              # 30°/s
    amp_i = 500.0
    phi0 = math.radians(25.0)
    lag_true = 30.0
    omega = amp_om * np.sin(2 * math.pi * f_hz * t + phi0)
    # -ωref 滞后 lag_true 后的电流指令
    current = -amp_i * np.sin(2 * math.pi * f_hz * t + phi0 - math.radians(lag_true))
    row = analyze_pi_lag(f_hz, omega, current, det)
    err = abs((row["phase_lag_deg"] - lag_true + 180.0) % 360.0 - 180.0)
    ok = (err < 0.05) and (abs(row["omega_ref_amp_dps"] - amp_om * 0.00875) < 0.1)
    print("      已知滞后 %.1f° → 测得 %+.4f°；ωref=%.3f°/s, Icmd=%.2f mA" %
          (lag_true, row["phase_lag_deg"], row["omega_ref_amp_dps"], row["current_amp_ma"]))
    return _print_result("-ωref → 电流指令相位滞后定义", ok, "误差 %.4f°" % err)


def test_decoder():
    from sweep_phase_margin import FrameDecoder
    seq_frames = bytearray()
    seq_frames += b"[junk]"                      # 文本夹杂
    for i in range(5):
        seq_frames += _encode_frame(i, 1000 + i, -2000 - i)
    # 插入一个校验错帧：把正确帧 chk 改错（失步滑动字节会逐个计 bad_chk）
    bad = bytearray(_encode_frame(5, 7, 8))
    bad[5] ^= 0xFF
    seq_frames += bad
    # 再从 seq 6 开始（模拟丢了一帧 seq 5）
    for i in (6, 7):
        seq_frames += _encode_frame(i, 3000 + i, 4000 + i)
    # 以 AA 结尾的不完整帧
    seq_frames += _encode_frame(8, 500, 600)[:5]

    dec = FrameDecoder()
    data = bytes(seq_frames)
    for k in range(0, len(data), 7):
        dec.feed(data[k:k + 7])
    refs_ok = dec.refs == [1000, 1001, 1002, 1003, 1004, 3006, 3007]
    acts_ok = dec.acts == [-2000, -2001, -2002, -2003, -2004, 4006, 4007]
    # 文本 6 字节 + 坏帧 6 字节逐字节滑动：bad_chk 应 >= 12；坏帧 seq5 未计入 → 4 跳 6
    ok = refs_ok and acts_ok and dec.bad_chk >= 12 and dec.gaps == 1
    return _print_result("二进制帧解析（分片/坏帧/跳号/半帧）", ok,
                         "frames=%d bad_chk=%d gaps=%d refs=%s" %
                         (len(dec.refs), dec.bad_chk, dec.gaps, dec.refs))


def test_sim_current_channel():
    """角度环仿真：第二通道帧必须是电流指令，并与仿真数组一致"""
    det = DDSPhaseDetector(50.0)
    sim = RateLoopSim05()
    r = sim.run_point(1500, 100, 1000, 2000)     # 1.5Hz，±10°，2s 采集
    assert not r["abort"]
    data = r["frames"]
    n = len(data) // 6
    refs, curs = [], []
    for k in range(n):
        fr = data[k * 6:(k + 1) * 6]
        refs.append(int.from_bytes(fr[1:3], "little", signed=True))
        curs.append(int.from_bytes(fr[3:5], "little", signed=True))
    ok = (len(refs) == len(r["ref"]) == len(r["cur"]) == 100 and
          refs == [int(v) for v in r["ref"]] and curs == [int(v) for v in r["cur"]])
    row = analyze_pi_lag(1.5, refs, curs, det)
    ok &= math.isfinite(row["phase_lag_deg"]) and abs(row["phase_lag_deg"]) <= 180.0
    print("      1.5Hz/±10°: frames=%d, 第二通道=电流指令, 滞后=%+.3f°（Icmd %.1f mA）" %
          (len(refs), row["phase_lag_deg"], row["current_amp_ma"]))
    return _print_result("仿真第二通道为电流指令/帧一致", ok,
                         "frames=%d, -ωref→Icmd 滞后 %+.3f°" %
                         (len(refs), row["phase_lag_deg"]))


def test_angle_sweep_limit():
    """角度扫频：θref 硬限幅 10.0°、角度环闭环稳车、不触发倒地保护"""
    ok = True
    # 幅值换算（0.1° 单位）与主机端钳位
    ok &= (amp_x10_to_angle_lsb(100) == 1820 and amp_x10_to_angle_lsb(10) == 182)
    ok &= (clamp_angle_amp_x10(100) == 100 and clamp_angle_amp_x10(200) == 100 and clamp_angle_amp_x10(0) == 1)
    print("      幅值换算: 10.0°=%d LSB, 1.0°=%d LSB；越界钳到 %d" %
          (amp_x10_to_angle_lsb(100), amp_x10_to_angle_lsb(10), clamp_angle_amp_x10(200)))

    sim = RateLoopSim05()
    # 1.0Hz / 10.0°：角度环闭合后车体角被稳在 θref 附近，不 abort，帧数齐全
    r = sim.run_point(1000, 100, 1000, 3000)
    th_ref_max = int(np.max(np.abs(r["theta_ref"])))
    th_act_max = int(np.max(np.abs(r["theta_act"])))
    ok &= (r["abort"] == 0 and len(r["ref"]) == 150 and th_ref_max <= 1820 and th_act_max < FALL_RAD * 65536.0 / (2 * math.pi))
    print("      1.0Hz/10.0°: abort=%d frames=%d θref峰值=%d LSB(%.2f°) θ峰值=%.2f°" %
          (r["abort"], len(r["ref"]), th_ref_max, th_ref_max / 182.044,
           th_act_max / 182.044))
    # 4.9Hz / 10.0°：高频同样不 abort、θref ≤1820 LSB
    r2 = sim.run_point(4900, 100, 500, 10000)
    th_ref_max2 = int(np.max(np.abs(r2["theta_ref"])))
    ok &= (r2["abort"] == 0 and len(r2["ref"]) == 500 and th_ref_max2 <= 1820)
    print("      4.9Hz/10.0°: abort=%d frames=%d θref峰值=%d LSB" %
          (r2["abort"], len(r2["ref"]), th_ref_max2))
    return _print_result("角度扫频 10°限幅 + 角度环稳车", ok,
                         "Amp_x10 上限 100（10.0°=1820 LSB），θref 峰值≤1820，未 abort")


def test_freq_list_and_timing():
    ok = True
    freqs = make_freq_list_mhz()
    expect = [int(round((1.0 + 0.3 * k) * 1000)) for k in range(14)]
    ok &= (freqs == expect)
    total = 0
    for fm in freqs:
        t_ms, cyc = coherent_timing(fm)
        ok &= (t_ms % 20 == 0 and abs(cyc - fm * t_ms / 1e6) < 1e-9 and cyc >= 1)
        total += t_ms
    return _print_result("频点表 1.0..4.9Hz 与相干采样时序", ok,
                         "%d 点，整周期块合计 %.1fs，末点 %.1fHz" % (len(freqs), total / 1000.0, freqs[-1] / 1000.0))


def main():
    tests = [
        test_sine_table,
        test_phase_detector,
        test_pi_lag_definition,
        test_decoder,
        test_sim_current_channel,
        test_angle_sweep_limit,
        test_freq_list_and_timing,
    ]
    results = []
    for fn in tests:
        try:
            results.append(bool(fn()))
        except Exception as exc:
            print("[FAIL] %s 异常: %r" % (fn.__name__, exc))
            results.append(False)
    print("")
    print("总计: %d/%d 通过" % (sum(results), len(results)))
    return 0 if all(results) else 1


if __name__ == "__main__":
    sys.exit(main())
