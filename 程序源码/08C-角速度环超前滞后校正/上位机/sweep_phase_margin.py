#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""扫频法测角速度环相位裕度：上位机主程序

流程
----
1. 取频点 range(1.0, 0.3, 5) → 1.0, 1.3, ..., 4.9 Hz（14 点），起始频率最低 1.0 Hz
   （避免低频长周期导致车体摆幅/横移过大；固件 Sweep_ParamOk 同样拒绝 <1Hz），
   角度幅值默认 10°（硬限幅 ≤10°）。
2. 每个频点按相干采样选采集窗：50Hz 采样（20ms 网格）+ 整数周期（见 coherent_timing）。
3. 经蓝牙 ID 连接 HC-04BLE（BLE 透传 FFE1，默认 C4:26:04:07:04:D0），或串口发送
   [sweep,F_mHz,AMP_x10,SETTLE_ms,CAP_ms]（USART1, 9600；AMP_x10 单位 0.1°，限 1..100）；
   固件以“角度扫频”工作：NCO 生成目标俯仰角 θref（±10°内）→ 05 角度环 P → ωref →
   05 角速度环 PI → 电流；角度环把车稳在 θref 附近，不容易跑走/倒地。
   上电后先按车上 K1 使能直立控制（空闲时角度指令固定 0°）；未按 K1 时固件回
   [sweep,nok1] 拒绝启动。固件回 [sweep,start]，随后以 50Hz 回传 6 字节二进制帧
       80|seq7 refL refH actL actH chk     （每 10 帧 60B 突发；REF=ωref, ACT=ω）
   每点回 [sweep,done] / [sweep,abort]；done 后控制保持使能、NCO 相位保持，
   下一点直接换频，因此多个频点是连续扫频、角度指令不跳变。扫完由 stop 平滑回 0°。
   --sim 用 rate_loop_sim.py（与固件逐位一致的 05 角度环+角速度环 1ms 离散模型）产生同样的帧，
   走同一套解析/鉴相/反推流程，不需要硬件。
4. 数控鉴相器（dds_phase_detector.py）对参考/实际角速度在同一 NCO 起点、同一窗下鉴相：
       T = X_act / X_ref        （角速度环闭环，REF 是角度环输出 ωref）
       L = T / (1 - T)          （05 角速度环开环；误差取“实测-目标”，对象负增益）
5. 1.0~4.9 Hz 内 |L|≈+6.4~+8.6dB，不穿越 0dB，带内直接读不出相位裕度；
   此时用已知 Kp/Ki 的物理模型拟合 G、ω0、τ 外推带外穿越（明确标注 extrapolated）。

关于角度扫频（详见 README）
--------------------------
直接扫 ωref 时角度环断开，角速度参考的积分让车体倾角持续偏转，5°/s 下 0.3Hz 模型峰值
倾角约 9°，实车仍可能倒车/跑走。现改为扫目标角度 θref、闭合 05 角度环（KpQ=20000，P），
NCO 幅值硬限幅 ±10.0°；车被稳在 ±10° 内。测量通道仍是 ωref→ω，故 T/L 结果与测角速度环一致。

用法
----
    python sweep_phase_margin.py --sim                         # 离线仿真全流程
    python sweep_phase_margin.py --ble                         # 接实车：默认蓝牙 ID 的 HC-04BLE
    python sweep_phase_margin.py --ble AA:BB:CC:DD:EE:FF       # 接实车：指定蓝牙 ID
    python sweep_phase_margin.py --port COM3                   # 接实车：USB-TTL（9600 8N1）
    python sweep_phase_margin.py --amp 3                       # 改角度幅值（0.1~10.0°）
    python sweep_phase_margin.py --ble --stop                  # 紧急发送 [sweep,off]
"""

import argparse
import csv
import json
import math
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from ble_link import BleSerial, DEFAULT_ADDRESS as BLE_DEFAULT         # noqa: E402
from dds_phase_detector import DDSPhaseDetector                       # noqa: E402
from sweep_analysis import (                                           # noqa: E402
    AMP_DEG, AMP_MAX_DEG, FREQ_MIN_HZ, FREQ_START_HZ, FREQ_STEP_HZ, FREQ_STOP_HZ, SAMPLE_MS, SAMPLE_RATE_HZ,
    analyze_point, coherent_timing, make_freq_list_mhz,
    save_bode_plot, summarize,
)

BAUD_DEFAULT = 9600
SWEEP_FRAME_LEN = 6
SEQ_MASK = 0x7F


# --------------------------------------------------------------------------
# 二进制帧解析（串口与 --sim 共用）
# --------------------------------------------------------------------------
class FrameDecoder:
    """从字节流里切出 6 字节帧：80|seq7 refL refH actL actH chk

    帧头最高位恒为 1，低 7 位序号（0..127）；chk = 帧头^refL^refH^actL^actH。
    失步时逐字节滑动重找：帧头位不对或校验失败都 Del 首字节并计 bad_chk。
    序号跳变按 mod 128 累计到 gaps（整批丢帧时序号整段跳过）。
    """

    def __init__(self):
        self.buf = bytearray()
        self.refs = []
        self.acts = []
        self.seqs = []
        self.bad_chk = 0          # 帧头/校验失败次数（含失步滑动）
        self.gaps = 0             # 相邻帧序号跳变总数（整批丢帧）
        self._last_seq = None
        self._have_seq = False

    def feed(self, data):
        if not data:
            return
        self.buf.extend(data)
        while len(self.buf) >= SWEEP_FRAME_LEN:
            if not (self.buf[0] & 0x80):
                self.bad_chk += 1
                del self.buf[0]
                continue
            frame = self.buf[:SWEEP_FRAME_LEN]
            chk = frame[0] ^ frame[1] ^ frame[2] ^ frame[3] ^ frame[4]
            if chk != frame[5]:
                self.bad_chk += 1
                del self.buf[0]          # 滑动一位重新找帧头
                continue
            seq = frame[0] & SEQ_MASK
            ref = int.from_bytes(frame[1:3], "little", signed=True)
            act = int.from_bytes(frame[3:5], "little", signed=True)
            if self._have_seq:
                self.gaps += (seq - self._last_seq - 1) & SEQ_MASK
            self._have_seq = True
            self._last_seq = seq
            self.refs.append(ref)
            self.acts.append(act)
            self.seqs.append(seq)
            del self.buf[:SWEEP_FRAME_LEN]


# --------------------------------------------------------------------------
# 单个频点：串口 / 仿真
# --------------------------------------------------------------------------
def run_point_sim(sim, freq_mhz, amp_x10, settle_ms, cap_ms):
    """用 05 角速度环离散模型产生一整段二进制流，再走 FrameDecoder"""
    res = sim.run_point(freq_mhz, amp_x10, settle_ms, cap_ms)
    dec = FrameDecoder()
    dec.feed(res["frames"])
    status = "abort" if res.get("abort") else "done"
    return dec, status, ""


def _wait_start(ser, timeout=2.0):
    """等 [sweep,start]；返回 (是否启动, 启动后的残余字节, 文本尾巴)"""
    buf = bytearray()
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        n = ser.in_waiting
        chunk = ser.read(n if n > 0 else 1)
        if chunk:
            buf.extend(chunk)
            if b"[sweep,nok1]" in buf:
                return False, b"", bytes(buf)
            if b"[sweep,err]" in buf:
                return False, b"", bytes(buf)
            if b"[sweep,start]" in buf:
                pos = buf.find(b"[sweep,start]") + len(b"[sweep,start]")
                return True, bytes(buf[pos:]), bytes(buf)
    return False, b"", bytes(buf)


def run_point_serial(ser, freq_mhz, amp_x10, settle_ms, cap_ms, verbose=False):
    """发一条 [sweep,...]，收 50Hz 二进制帧直到 done/abort/超时"""
    run_done = False
    try:
        ser.reset_input_buffer()
    except Exception:
        pass
    cmd = ("[sweep,%d,%d,%d,%d]" % (freq_mhz, amp_x10, settle_ms, cap_ms)).encode("ascii")
    ser.write(cmd)

    started, leftover, pre_text = _wait_start(ser)
    if not started:
        if b"[sweep,err]" in pre_text:
            return FrameDecoder(), "err", pre_text.decode("latin-1", "ignore")
        if b"[sweep,nok1]" in pre_text:
            return FrameDecoder(), "nok1", pre_text.decode("latin-1", "ignore")
        return FrameDecoder(), "no_start", pre_text.decode("latin-1", "ignore")

    dec = FrameDecoder()
    dec.feed(leftover)
    text_tail = bytearray(leftover[-4096:])
    expected = cap_ms // SAMPLE_MS
    total_s = (settle_ms + cap_ms) / 1000.0
    deadline = time.monotonic() + total_s + 3.0
    last_rx = time.monotonic()
    abort_seen = False
    done_seen = False

    while time.monotonic() < deadline:
        n = ser.in_waiting
        chunk = ser.read(n if n > 0 else 1)
        now = time.monotonic()
        if chunk:
            last_rx = now
            dec.feed(chunk)
            text_tail.extend(chunk)
            if len(text_tail) > 8192:
                del text_tail[:-4096]
            tail = bytes(text_tail)
            if b"[sweep,abort]" in tail:
                abort_seen = True
            if b"[sweep,done]" in tail:
                done_seen = True
        else:
            # 串口无数据：见到 done/abort 后再等一小段收尾文本退出。
            # 不能仅凭“帧数够了”就提前退出，BLE 的 done 文本可能比最后一批帧晚到。
            if (done_seen or abort_seen) and (now - last_rx) > 0.25:
                break
            if now - last_rx > 1.5 and (done_seen or abort_seen):
                break

    if abort_seen:
        return dec, "abort", bytes(text_tail).decode("latin-1", "ignore")
    if done_seen or len(dec.refs) >= expected:
        # 若 done 标志还没到但帧数已齐，补等一小段
        if not done_seen:
            end = time.monotonic() + 0.4
            while time.monotonic() < end:
                n = ser.in_waiting
                if n <= 0:
                    break
                text_tail.extend(ser.read(n))
            if b"[sweep,abort]" in bytes(text_tail):
                return dec, "abort", bytes(text_tail).decode("latin-1", "ignore")
            if b"[sweep,done]" in bytes(text_tail):
                done_seen = True
        return dec, ("done" if done_seen else "partial"), bytes(text_tail).decode("latin-1", "ignore")
    return dec, "timeout", bytes(text_tail).decode("latin-1", "ignore")


# --------------------------------------------------------------------------
# 时序与辅助
# --------------------------------------------------------------------------
def settle_ms_for(freq_hz, settle_cycles, min_settle_ms=500.0, max_settle_ms=30000):
    ms = max(float(min_settle_ms), float(settle_cycles) * 1000.0 / float(freq_hz))
    ms = int(math.ceil(ms))
    return max(10, min(30000, max_settle_ms if ms > max_settle_ms else ms))


def capture_plan(freq_mhz, min_cycles=3.0):
    """返回 (cap_ms, cycles_in_window, coherent_block_ms)

    相干块 = coherent_timing 给的最短整周期偶数毫秒窗；取够 min_cycles 周期的块数。
    """
    block_ms, block_cycles = coherent_timing(freq_mhz)
    mult = max(1, int(math.ceil(min_cycles / float(block_cycles))))
    cap_ms = block_ms * mult
    if cap_ms & 1:
        cap_ms *= 2
    while cap_ms > 60000 and mult > 1:
        mult -= 1
        cap_ms = block_ms * mult
        if cap_ms & 1:
            cap_ms *= 2
    cyc = freq_mhz * cap_ms / 1_000_000.0
    return cap_ms, cyc, block_ms


# --------------------------------------------------------------------------
# JSON 辅助
# --------------------------------------------------------------------------
def _jsonable(obj):
    if isinstance(obj, dict):
        return {str(k): _jsonable(v) for k, v in obj.items() if not isinstance(v, np.ndarray)}
    if isinstance(obj, (list, tuple)):
        return [_jsonable(v) for v in obj]
    if isinstance(obj, np.ndarray):
        return [_jsonable(v) for v in obj.tolist()]
    if isinstance(obj, (np.floating, np.integer)):
        return obj.item()
    if isinstance(obj, complex):
        return [obj.real, obj.imag]
    return obj


def _fmt(v, nd=3):
    if v is None:
        return "None"
    return ("%." + str(nd) + "f") % float(v)


# --------------------------------------------------------------------------
# 主流程
# --------------------------------------------------------------------------
def main(argv=None):
    ap = argparse.ArgumentParser(
        description="扫频法测项目05角速度环相位裕度（固件激励 + 上位机数控鉴相/反推开环）")
    ap.add_argument("--port", default=None, help="串口，如 COM3（与 --ble/--sim 三选一）")
    ap.add_argument("--baud", type=int, default=BAUD_DEFAULT, help="串口波特率（默认 9600）")
    ap.add_argument("--ble", nargs="?", const=BLE_DEFAULT, default=None, metavar="ADDR",
                    help="按蓝牙 ID 连接 HC-04BLE（不写地址默认 %s）" % BLE_DEFAULT)
    ap.add_argument("--sim", action="store_true", help="离线仿真：用 05 角速度环离散模型产生帧")
    ap.add_argument("--noise-lsb", type=float, default=0.0, help="仿真陀螺噪声（LSB 高斯）")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--freq-start", type=float, default=FREQ_START_HZ,
                    help="起始频率 Hz，默认 1.0，最低 %.1f（避免低频大摆幅）" % FREQ_MIN_HZ)
    ap.add_argument("--freq-step", type=float, default=FREQ_STEP_HZ)
    ap.add_argument("--freq-stop", type=float, default=FREQ_STOP_HZ)
    ap.add_argument("--amp", type=float, default=AMP_DEG,
                    help="目标俯仰角正弦振幅（deg），默认 10，硬限幅 ≤%.1f°" % AMP_MAX_DEG)
    ap.add_argument("--settle-cycles", type=float, default=1.0,
                    help="建立时间（周期数，最少 500ms），默认 1 周期")
    ap.add_argument("--min-cycles", type=float, default=3.0,
                    help="采集窗至少包含的整周期数，默认 3")
    ap.add_argument("--out", default=str(HERE / "results"), help="输出目录")
    ap.add_argument("--fmax-fit", type=float, default=60.0, help="模型外推网格上限 Hz")
    ap.add_argument("--title", default=None, help="Bode 图标题")
    ap.add_argument("--stop", action="store_true", help="紧急停机：只发送 [sweep,off] 后退出（接实车）")
    args = ap.parse_args(argv)

    # 频点列表：等价 range(start, step, stop)，严格小于 stop
    freqs_mhz = make_freq_list_mhz(args.freq_stop, args.freq_start, args.freq_step)
    if not freqs_mhz:
        print("频点列表为空", file=sys.stderr)
        return 2
    amp_x10_req = int(round(args.amp * 10.0))
    if amp_x10_req < 1 or amp_x10_req > int(round(AMP_MAX_DEG * 10.0)):
        print("角度幅值超出固件范围 0.1..%.1f deg: %.2f" % (AMP_MAX_DEG, args.amp), file=sys.stderr)
        return 2
    if args.freq_start < FREQ_MIN_HZ:
        print("起始频率不能低于 %.1f Hz（避免低频大摆幅）: %.2f" % (FREQ_MIN_HZ, args.freq_start),
              file=sys.stderr)
        return 2

    if not args.sim and not args.port and not args.ble:
        print("请指定 --ble [蓝牙ID]、--port COMx 或 --sim", file=sys.stderr)
        return 2
    if args.port and args.ble:
        print("--port 与 --ble 只能二选一", file=sys.stderr)
        return 2

    def open_link(timeout=0.05):
        """按 --ble / --port 打开实车链路（返回 pyserial 风格对象）"""
        if args.ble:
            try:
                return BleSerial(args.ble, timeout=timeout, log=lambda s: print(s, flush=True))
            except ImportError:
                print("缺少 bleak，请安装：pip install bleak", file=sys.stderr)
                raise
        import serial
        return serial.Serial(args.port, args.baud, timeout=timeout, write_timeout=1.0)

    # --stop：紧急中止
    if args.stop:
        if args.sim:
            print("--stop 仅用于实车蓝牙/串口")
            return 0
        try:
            ser = open_link(timeout=0.1)
        except Exception as exc:
            print("打开链路失败：%s" % exc, file=sys.stderr)
            return 2
        ser.write(b"[sweep,off]")
        time.sleep(0.3)
        data = ser.read(ser.in_waiting or 0)
        ser.close()
        print(data.decode("latin-1", "ignore").strip() or "(无回执)")
        return 0

    out_dir = Path(args.out)
    if not out_dir.is_absolute():
        out_dir = (Path.cwd() / out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    lines = []

    def log(msg=""):
        print(msg)
        lines.append(msg)

    mode = "sim" if args.sim else (
        ("ble %s (HC-04BLE FFE1, UART 9600)" % args.ble) if args.ble
        else ("serial %s @%d" % (args.port, args.baud)))
    log("=== 扫频法测角速度环相位裕度 ===")
    log("时间: %s" % datetime.now().strftime("%Y-%m-%d %H:%M:%S"))
    log("模式: %s" % mode)
    log("频点: %d 个，%s" % (len(freqs_mhz), ", ".join("%.1f" % (f / 1000.0) for f in freqs_mhz)))
    log("角度幅值: %.1f deg（Amp_x10=%d，硬限幅 ≤%.1f°）" % (args.amp, amp_x10_req, AMP_MAX_DEG))
    log("激励: NCO 目标俯仰角 θref → 05 角度环 → ωref → 05 角速度环（回传 ωref/ω）")
    log("启动: 上电后先按 K1 使能控制；空闲 θref=0°；多点连续换频不重置相位")
    log("")

    sim = None
    ser = None
    if args.sim:
        from rate_loop_sim import RateLoopSim05
        sim = RateLoopSim05(noise_lsb=args.noise_lsb, seed=args.seed)
    else:
        try:
            ser = open_link(timeout=0.05)
        except ImportError as exc:
            print("缺少依赖：%s（--ble 用 bleak，--port 用 pyserial）" % exc, file=sys.stderr)
            return 2
        except Exception as exc:
            print("打开链路失败：%s" % exc, file=sys.stderr)
            return 2
        time.sleep(0.2)
        # 丢弃上电残留文本（BOOT 行等）
        ser.reset_input_buffer()

    detector = DDSPhaseDetector(fs_hz=SAMPLE_RATE_HZ)
    all_rows = []
    skipped = []

    log("%-8s %-8s %-7s %-11s %-11s %-9s %-8s %s" %
        ("f/Hz", "θ/°", "cap/ms", "|L|/dB", "∠L/°", "|T|/dB", "∠T/°", "状态"))
    log("-" * 78)

    try:
        for fm in freqs_mhz:
            f_hz = fm / 1000.0
            amp_x10 = amp_x10_req

            settle_ms = settle_ms_for(f_hz, args.settle_cycles)
            cap_ms, cyc, block_ms = capture_plan(fm, args.min_cycles)
            expected = cap_ms // SAMPLE_MS

            t0 = time.time()
            if args.sim:
                dec, status, tail = run_point_sim(sim, fm, amp_x10, settle_ms, cap_ms)
            else:
                dec, status, tail = run_point_serial(ser, fm, amp_x10, settle_ms, cap_ms)
            wall = time.time() - t0

            if status == "nok1":
                log("%-8.1f %-8.1f %-7d %-11s %-11s %-9s %-8s %s" %
                    (f_hz, amp_x10 / 10.0, cap_ms, "-", "-", "-", "-",
                     "跳过:请先按车上 K1 使能控制"))
                skipped.append((f_hz, "K1 未使能（先按 K1）"))
                break

            frames = len(dec.refs)
            base = {
                "f_hz": f_hz,
                "amp_deg_cmd": amp_x10_req / 10.0,
                "amp_deg_used": amp_x10 / 10.0,
                "settle_ms": settle_ms,
                "cap_ms": cap_ms,
                "cycles": cyc,
                "coherent_block_ms": block_ms,
                "expected_frames": expected,
                "frames": frames,
                "seq_gaps": dec.gaps,
                "bad_chk": dec.bad_chk,
                "status": status,
            }

            # 只有完整、无丢帧、无中止的点才进入反推
            ok = (status == "done") and (frames == expected) and (dec.gaps == 0)
            if not ok:
                reason = status
                if status == "abort":
                    reason = "abort(倾倒/超限) 仅收 %d/%d 帧" % (frames, expected)
                elif frames != expected:
                    reason = "%s 仅收 %d/%d 帧" % (status, frames, expected)
                elif dec.gaps:
                    reason = "丢帧 %d" % dec.gaps
                base["skip_reason"] = reason
                all_rows.append(base)
                skipped.append((f_hz, reason))
                log("%-8.1f %-8.1f %-7d %-11s %-11s %-9s %-8s %s" %
                    (f_hz, amp_x10 / 10.0, cap_ms, "-", "-", "-", "-", "跳过:" + reason))
                if status == "abort":
                    # 倾倒中止后固件已关控制，继续下发只会全部 nok1；本轮到此为止
                    break
                continue

            row = analyze_point(f_hz, dec.refs, dec.acts, detector)
            row.update(base)
            all_rows.append(row)
            log("%-8.1f %-8.1f %-7d %+11.2f %+11.1f %+9.2f %+8.1f %s" %
                (f_hz, amp_x10 / 10.0, cap_ms, row["L_mag_db"], row["L_phase_deg"],
                 row["T_mag_db"], row["T_phase_deg"], status + (" (%.1fs)" % wall if args.sim else "")))

        run_done = True
        log("")
        valid = [r for r in all_rows if "L_re" in r]
        summary = {"rows": valid, "direct_pm": None, "extrapolated": None}
        if valid:
            summary = summarize(valid, fmax=args.fmax_fit)

        # ---------- 结论 ----------
        log("=== 测量结论 ===")
        if valid:
            lmag = np.array([r["L_mag_db"] for r in valid])
            log("带内实测 %d 点：|L| 范围 %+.2f ~ %+.2f dB（0 dB 参考）" %
                (len(valid), lmag.min(), lmag.max()))
        if skipped:
            log("跳过 %d 点：%s" % (len(skipped), "; ".join("%.1fHz %s" % s for s in skipped)))

        direct = summary.get("direct_pm")
        ext = summary.get("extrapolated")
        if direct is not None:
            log("带内直接穿越 0 dB：fc = %.3f Hz，∠L = %.2f°，PM = %.2f°（带内实测，非外推）" %
                (direct["fc_hz"], direct["phase_deg"], direct["pm_deg"]))
            log("穿越区间：%.1f ~ %.1f Hz" % direct["between_hz"])
        elif len(valid) < 3:
            log("有效频点不足 3 个（%d 个），无法用 G/ω0/τ 三参数模型外推相位裕度" % len(valid))
        elif ext is not None and ext.get("crossing") is not None:
            c = ext["crossing"]
            log("带内 |L| 未穿越 0 dB，采用物理模型外推（extrapolated）：")
            log("  拟合参数：G = %.3f，ω0 = %.3f rad/s，τ = %.3f ms" %
                (ext["G"], ext["w0_rad_s"], ext["tau_ms"]))
            log("  拟合残差：幅值 RMS = %.4f（log比值），相位 RMS = %.3f°" %
                (ext["fit_rms_mag"], ext["fit_rms_phase_deg"]))
            log("  穿越频率 fc = %.3f Hz，∠L = %.2f°，相位裕度 PM = %.2f°" %
                (c["fc_hz"], c["phase_deg"], c["pm_deg"]))
            if ext.get("gain_margin"):
                gm = ext["gain_margin"]
                log("  增益裕度：%.1f dB @ %.2f Hz" % (gm["gain_margin_db"], gm["f180_hz"]))
            else:
                log("  增益裕度：在 %.0f Hz 网格内相位未再穿越 -180°（GM 视为足够大）" % args.fmax_fit)
            log("  注：PM 来自带外模型外推，不是带内实测；测量带宽仅到 %.1f Hz。" %
                (max(r["f_hz"] for r in valid)))
        else:
            log("未找到 0 dB 穿越（带内与外推都没有），请检查数据或放宽 --fmax-fit")

        # ---------- 写文件 ----------
        csv_path = out_dir / "sweep_results.csv"
        fields = ["f_hz", "amp_deg_cmd", "amp_deg_used", "settle_ms", "cap_ms", "cycles",
                  "coherent_block_ms", "expected_frames", "frames", "seq_gaps", "bad_chk",
                  "status", "skip_reason", "ref_amp_dps", "act_amp_dps", "T_mag_db", "T_phase_deg",
                  "L_mag_db", "L_phase_deg", "L_mag", "L_re", "L_im", "ref_phase_deg",
                  "act_phase_deg", "ref_coherent", "ref_cycles", "ref_resid_pct",
                  "act_resid_pct", "samples"]
        with csv_path.open("w", newline="", encoding="utf-8-sig") as fp:
            w = csv.DictWriter(fp, fieldnames=fields, extrasaction="ignore")
            w.writeheader()
            for r in sorted(all_rows, key=lambda x: x["f_hz"]):
                w.writerow(r)

        json_path = out_dir / "sweep_results.json"
        if summary.get("extrapolated") is not None:
            ext_out = dict(summary["extrapolated"])
            ext_out.pop("grid_f_hz", None)
            ext_out.pop("grid_L", None)
        else:
            ext_out = None
        payload = {
            "meta": {
                "time": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
                "mode": mode,
                "freqs_mhz": freqs_mhz,
                "sweep_mode": "angle",
                "amp_deg_cmd": amp_x10_req / 10.0,
                "amp_x10_cmd": amp_x10_req,
                "amp_max_deg": AMP_MAX_DEG,
                "settle_cycles": args.settle_cycles,
                "min_cycles": args.min_cycles,
                "skip": [{"f_hz": f, "reason": r} for f, r in skipped],
            },
            "rows": all_rows,
            "summary": {
                "direct_pm": summary.get("direct_pm"),
                "extrapolated": ext_out,
            },
        }
        with json_path.open("w", encoding="utf-8") as fp:
            json.dump(_jsonable(payload), fp, ensure_ascii=False, indent=2)

        png_path = out_dir / "bode_phase_margin.png"
        if summary.get("rows"):
            if args.title:
                title = args.title
            else:
                title = "项目05 角速度环 角度扫频开环频率特性（θref ±%.1f°%s）" % (
                    args.amp, "，仿真" if args.sim else "")
            save_bode_plot(summary, str(png_path), title=title)
            log("")
            log("已保存：%s" % csv_path)
            log("        %s" % json_path)
            log("        %s" % png_path)
        else:
            log("没有可分析的有效频点，未生成 Bode 图")

        log_path = out_dir / "sweep_report.txt"
        log_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
        print("报告：%s" % log_path)
    finally:
        if ser is not None:
            # 正常结束发 stop：结束扫频并平滑回空闲 0°，控制保持使能；
            # 脚本异常中断发 off 直接停机；手动紧急停机用 --stop 或按车上 K1
            try:
                ser.write(b"[sweep,stop]" if run_done else b"[sweep,off]")
                time.sleep(0.05)
            except Exception:
                pass
            ser.close()

    # 只要有有效点就算成功
    return 0 if any("L_re" in r for r in all_rows) else 1


if __name__ == "__main__":
    sys.exit(main())
