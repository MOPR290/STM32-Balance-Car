# -*- coding: utf-8 -*-
"""HC-04BLE 链路探测：等模块广播 → 按蓝牙 ID 连接 → 验证 FFE1 收发。

固件 08（9600）空闲时串口不发周期数据；这里连接后向 FFE1 写一条刻意非法的
[sweep,0,0,0,0] 指令，固件应回 [sweep,err]，用来同时确认：
  1) 按蓝牙 ID 能找到并连上 HC-04BLE（FFE0/FFE1 透传）；
  2) 模块 UART 波特率与 08 固件（SER_BAUD=9600）一致（不匹配只会收到乱码/无回执）。
不改变车状态（IDLE 下非法 sweep 参数只回错误文本，不启动激励）。

用法：
    python ble_check.py                 # 默认目标 ID，最多等 90s 广播
    python ble_check.py --wait 30       # 只等 30s
    python ble_check.py --addr XX:...   # 指定蓝牙 ID
"""

import argparse
import asyncio
import sys
import time

from bleak import BleakClient, BleakScanner

DEFAULT_ADDR = "C4:26:04:07:04:D0"
FFE1_UUID = "0000ffe1-0000-1000-8000-00805f9b34fb"
PROBE_CMD = b"[sweep,0,0,0,0]"     # 非法参数：期望回 [sweep,err]


async def wait_for_device(addr, wait_s):
    """在 wait_s 秒内持续扫描，返回出现的目标 BleakDevice 或 None。"""
    t0 = time.monotonic()
    found = asyncio.get_running_loop().create_future()

    def cb(dev, adv):
        if dev.address.upper() == addr.upper() and not found.done():
            found.set_result((dev, adv.rssi, adv.local_name))
            print("[scan] 发现 %s  名=%s  RSSI=%s  t=%.1fs" %
                  (dev.address, adv.local_name, adv.rssi, time.monotonic() - t0), flush=True)

    scanner = BleakScanner(detection_callback=cb)
    await scanner.start()
    try:
        try:
            dev, rssi, name = await asyncio.wait_for(found, timeout=wait_s)
            print("[scan] 命中目标 %.1fs" % (time.monotonic() - t0), flush=True)
            return dev
        except asyncio.TimeoutError:
            print("[scan] %.0fs 内未发现 %s（未广播）" % (wait_s, addr), flush=True)
            return None
    finally:
        try:
            await scanner.stop()
        except Exception:
            pass


async def probe(addr, wait_s, listen_s):
    dev = await wait_for_device(addr, wait_s)
    if dev is None:
        return 2

    rx = bytearray()
    got = asyncio.Event()

    def on_notify(sender, data: bytearray):
        rx.extend(data)
        print("[rx] %d B: %s | %r" % (len(data), bytes(data).hex(" "), bytes(data)), flush=True)
        if b"[sweep" in bytes(rx):
            got.set()

    try:
        async with BleakClient(dev, timeout=15.0) as client:
            print("[conn] connected=%s" % client.is_connected, flush=True)
            print("[conn] mtu=%s" % getattr(client, "mtu_size", "?"), flush=True)
            for s in client.services:
                print("[svc ] %s -> %s" % (s.uuid, [str(c.uuid) for c in s.characteristics]), flush=True)
            ch = client.services.get_characteristic(FFE1_UUID)
            if ch is None:
                print("[err] 没有 FFE1（不是 HC-04BLE 透传通道？）", flush=True)
                return 3

            await client.start_notify(FFE1_UUID, on_notify)
            await asyncio.sleep(0.2)
            # 先清掉可能残留的文本（开机横幅等）
            rx.clear()
            print("[tx] %r" % PROBE_CMD, flush=True)
            await client.write_gatt_char(FFE1_UUID, PROBE_CMD, response=False)

            try:
                await asyncio.wait_for(got.wait(), timeout=listen_s)
            except asyncio.TimeoutError:
                pass
            text = bytes(rx).decode("latin-1", "replace")
            ok_reply = "[sweep,err]" in text
            printable = all(32 <= b < 127 or b in (9, 10, 13) for b in rx) if rx else False
            print("[verdict] rx=%d B  可打印=%s  收到[sweep,err]=%s" % (len(rx), printable, ok_reply), flush=True)
            if ok_reply:
                print("[verdict] PASS：蓝牙 ID 连接成功 + USART1 9600 双向解析正常（08 固件在位）", flush=True)
            elif rx:
                print("[verdict] 连上了但回执异常：波特率/波特率配置或固件版本不匹配（应 9600）", flush=True)
            else:
                print("[verdict] 连上了但无回执：检查 PA9/PA10 是否被 ESP32 A 板占用、模块 TX/RX 接线", flush=True)
            try:
                await client.stop_notify(FFE1_UUID)
            except Exception:
                pass
            return 0 if ok_reply else 1
    except Exception as exc:
        print("[err] 连接/探测失败：%s: %s" % (type(exc).__name__, exc), flush=True)
        return 4


def main():
    ap = argparse.ArgumentParser(description="HC-04BLE 链路探测（按蓝牙 ID 连接并验证 FFE1）")
    ap.add_argument("--addr", default=DEFAULT_ADDR, help="蓝牙 ID（默认 %s）" % DEFAULT_ADDR)
    ap.add_argument("--wait", type=float, default=90.0, help="等待广播的秒数（默认 90）")
    ap.add_argument("--listen", type=float, default=3.0, help="发出探测后等回执的秒数（默认 3）")
    args = ap.parse_args()
    rc = asyncio.run(probe(args.addr, args.wait, args.listen))
    sys.exit(rc)


if __name__ == "__main__":
    main()
