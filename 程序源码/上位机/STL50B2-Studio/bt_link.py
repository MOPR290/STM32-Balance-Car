"""PC 端蓝牙输出通道：HC-04BLE（BLE 串口透传）→ STM32 USART1（9600）。

临时补救方案：ESP32 A 板→STM32 的 UART 链路不通时，由电脑直接经蓝牙模块
把上位机生成的 LC 二进制指令帧（12 字节、类型 1）写给 STM32。
STM32 的 USART1 中断里本来就有 LC 状态机，同一套帧无需改固件；
STM32 在直立页且直立环已使能时回的类型 3 回执也经 FFE1 通知回到这里，
交给 duplex.Board 的解析器，让上位机的 "mcu 回执" 判断照常工作。
"""
import asyncio
import threading

DEFAULT_ADDRESS = 'C4:26:04:07:04:D0'
FFE1 = '0000ffe1-0000-1000-8000-00805f9b34fb'


class BleLink:
    def __init__(self, address=DEFAULT_ADDRESS, on_data=None, log=None):
        self.address = address
        self.on_data = on_data
        self.log = log or (lambda s: print(s, flush=True))
        self.connected = False
        self.error = ''
        self.tx = 0
        self.rx = 0
        self._pending = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._loop = None
        self.thread = threading.Thread(target=self._run, name='ble-link', daemon=True)
        self.thread.start()

    def write(self, frame):
        """非阻塞：只保留最新一帧，由发送循环按串口节拍写出。"""
        with self._lock:
            self._pending = bytes(frame)
        return self.connected

    def close(self):
        # 只置停止标志，让 _worker 正常退出 async with 并断开 BLE；
        # 不要直接 loop.stop()，否则 BleakClient.__aexit__ 不会执行，
        # Windows 侧会残留 GATT 连接，模块保持“已连接”且不再广播。
        self._stop.set()

    def _take(self):
        with self._lock:
            frame, self._pending = self._pending, None
        return frame

    def _run(self):
        loop = asyncio.new_event_loop()
        self._loop = loop
        asyncio.set_event_loop(loop)
        try:
            loop.run_until_complete(self._worker())
        except Exception as exc:
            self.error = f'{type(exc).__name__}: {exc}'
            self.log(f'[蓝牙] 线程退出: {self.error}')
        finally:
            self.connected = False
            try:
                loop.close()
            except Exception:
                pass

    async def _worker(self):
        from bleak import BleakClient
        while not self._stop.is_set():
            try:
                async with BleakClient(self.address, timeout=20.0) as client:
                    await client.start_notify(FFE1, self._on_notify)
                    self.connected = True
                    self.error = ''
                    self.log(f'[蓝牙] 已连接 {self.address}')
                    while client.is_connected and not self._stop.is_set():
                        frame = self._take()
                        if frame:
                            try:
                                await client.write_gatt_char(FFE1, frame, response=False)
                                self.tx += 1
                            except Exception as exc:
                                self.error = f'{type(exc).__name__}: {exc}'
                                break
                        await asyncio.sleep(0.02)
            except Exception as exc:
                self.error = f'{type(exc).__name__}: {exc}'
            self.connected = False
            if self._stop.is_set():
                break
            self.log(f'[蓝牙] 连接断开/失败（{self.error}），2 秒后重连')
            await asyncio.sleep(2.0)

    def _on_notify(self, _sender, data):
        self.rx += len(data)
        if self.on_data:
            self.on_data(bytes(data))
