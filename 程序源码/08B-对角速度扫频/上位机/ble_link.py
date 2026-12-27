# -*- coding: utf-8 -*-
"""HC-04BLE 蓝牙透传适配（bleak）：按蓝牙 ID 当串口用

车上 H1 的 HC-04BLE 是 BLE 串口透传模块（GATT 服务 FFE0，特征 FFE1），
电脑没有对应 COM 口（BLE 不是 SPP），模块 UART 波特率固定 9600 也改不了。
这里用 bleak 按 BLE 地址连接，并把 FFE1 的通知/写入包装成 pyserial 风格的
最小接口，供 sweep_phase_margin.py 直接替换串口对象：

    write(data) / read(size) / in_waiting / reset_input_buffer() / close()

默认蓝牙 ID：C4:26:04:07:04:D0
"""

import asyncio
import collections
import threading
import time

DEFAULT_ADDRESS = "C4:26:04:07:04:D0"
FFE1_UUID = "0000ffe1-0000-1000-8000-00805f9b34fb"

# 写入分片：HC-04BLE 默认 ATT MTU 23 → 单次最多 20 字节
WRITE_CHUNK = 20
WRITE_CHUNK_GAP_S = 0.03
RECONNECT_DELAY_S = 2.0


class BleSerial:
    """把 HC-04BLE 的 FFE1 透传通道包装成串口风格对象（后台线程维护连接）"""

    def __init__(self, address=DEFAULT_ADDRESS, timeout=0.05, connect_timeout=20.0, log=None):
        self.address = str(address)
        self.timeout = float(timeout)
        self.connect_timeout = float(connect_timeout)
        self.log = log or (lambda s: print(s, flush=True))

        self._rx = collections.deque()
        self._rxlen = 0
        self._cond = threading.Condition()
        self._connected = threading.Event()
        self._stop = threading.Event()
        self._client = None
        self._loop = None
        self._err = ""
        self._thread = threading.Thread(target=self._run, name="ble-link", daemon=True)
        self._thread.start()

        # 等首次连接结果（超过 connect_timeout 就放弃并清理，避免遗留线程）
        if not self._connected.wait(self.connect_timeout):
            err = self._err or "连接超时"
            self.close()
            raise OSError("BLE 连接 %s 失败：%s" % (self.address, err))

    # ---------------- pyserial 风格接口 ----------------
    @property
    def in_waiting(self):
        with self._cond:
            return self._rxlen

    @property
    def connected(self):
        c = self._client
        return bool(self._connected.is_set() and c is not None and c.is_connected)

    def reset_input_buffer(self):
        with self._cond:
            self._rx.clear()
            self._rxlen = 0

    def read(self, size=1):
        """读最多 size 字节；无数据时最多等 timeout 秒（对齐 pyserial.read）"""
        try:
            size = int(size)
        except Exception:
            size = 1
        if size <= 0:
            size = 1
        deadline = time.monotonic() + max(0.0, self.timeout)
        with self._cond:
            while self._rxlen == 0:
                remain = deadline - time.monotonic()
                if remain <= 0.0:
                    return b""
                self._cond.wait(min(remain, 0.05))
            out = bytearray()
            while self._rx and len(out) < size:
                out.append(self._rx.popleft())
            self._rxlen -= len(out)
            return bytes(out)

    def write(self, data):
        """写入透传通道（自动按 MTU 分片）；成功返回字节数，失败/未连接返回 0"""
        data = bytes(data)
        loop = self._loop
        client = self._client
        if loop is None or client is None or not client.is_connected:
            return 0
        fut = asyncio.run_coroutine_threadsafe(self._write_all(client, data), loop)
        try:
            return int(fut.result(timeout=3.0 + WRITE_CHUNK_GAP_S * (len(data) // WRITE_CHUNK)))
        except Exception as exc:
            self._err = "%s: %s" % (type(exc).__name__, exc)
            return 0

    def close(self):
        """置停止标志让后台线程正常 stop_notify/disconnect 后退出"""
        self._stop.set()
        if self._thread.is_alive():
            self._thread.join(timeout=2.5)

    # ---------------- 后台 BLE 连接/通知 ----------------
    def _run(self):
        loop = asyncio.new_event_loop()
        self._loop = loop
        asyncio.set_event_loop(loop)
        try:
            loop.run_until_complete(self._worker())
        except Exception as exc:
            self._err = "%s: %s" % (type(exc).__name__, exc)
        finally:
            self._connected.clear()
            self._client = None
            try:
                loop.close()
            except Exception:
                pass

    async def _worker(self):
        from bleak import BleakClient
        while not self._stop.is_set():
            client = None
            try:
                client = BleakClient(self.address, disconnected_callback=self._on_disconnect,
                                     timeout=15.0)
                await client.connect()
                await client.start_notify(FFE1_UUID, self._on_notify)
                self._client = client
                self._err = ""
                self._connected.set()
                self.log("[蓝牙] 已连接 %s" % self.address)
                while client.is_connected and not self._stop.is_set():
                    await asyncio.sleep(0.05)
                try:
                    if client.is_connected:
                        await client.stop_notify(FFE1_UUID)
                except Exception:
                    pass
                try:
                    await client.disconnect()
                except Exception:
                    pass
            except Exception as exc:
                self._err = "%s: %s" % (type(exc).__name__, exc)
            self._client = None
            self._connected.clear()
            if self._stop.is_set():
                break
            self.log("[蓝牙] 连接断开/失败（%s），%.0f 秒后重连" % (self._err, RECONNECT_DELAY_S))
            await asyncio.sleep(RECONNECT_DELAY_S)

    async def _write_all(self, client, data):
        try:
            mtu = int(getattr(client, "mtu_size", 23) or 23)
        except Exception:
            mtu = 23
        chunk = max(1, min(WRITE_CHUNK, mtu - 3))
        n = 0
        for i in range(0, len(data), chunk):
            part = data[i:i + chunk]
            await client.write_gatt_char(FFE1_UUID, part, response=False)
            n += len(part)
            if i + chunk < len(data):
                await asyncio.sleep(WRITE_CHUNK_GAP_S)
        return n

    def _on_notify(self, _sender, data):
        if not data:
            return
        with self._cond:
            self._rx.extend(bytes(data))
            self._rxlen += len(data)
            self._cond.notify_all()

    def _on_disconnect(self, _client):
        # 实际状态由 _worker 的 client.is_connected 判定并负责重连
        self._connected.clear()
