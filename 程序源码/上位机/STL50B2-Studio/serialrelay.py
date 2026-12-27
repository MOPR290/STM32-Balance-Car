"""Open the B-board COM port from the web UI and bridge it to the local app.

The browser talks to the local server only.  This module owns the serial port
and forwards bytes to the loopback TCP listener of :class:`duplex.Board`:
scans go up to the app, 12-byte LC frames go down to the board.  pyserial is
optional; without it the bundled Windows PowerShell relay is used instead.
"""
import re
import select
import shutil
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

BAUD = 460800
LC_LENGTH = 12
_port_cache = (0., [])


class RelayError(Exception):
    pass


def normalize_port(name):
    name = str(name or '').strip()
    return name.upper() if re.fullmatch(r'(?i)COM\d{1,3}', name) else name


def valid_port(name):
    name = normalize_port(name)
    return bool(re.fullmatch(r'COM\d{1,3}', name)
                or re.fullmatch(r'/dev/tty[A-Za-z0-9._-]+', name))


def list_ports():
    """Serial ports available to the computer that actually holds the board."""
    global _port_cache
    now = time.monotonic()
    if now - _port_cache[0] < 3.:
        return _port_cache[1]
    result = []
    if sys.platform != 'win32' and shutil.which('powershell.exe'):
        # WSL: COM ports live on the Windows side, list them through PowerShell.
        try:
            output = subprocess.run(
                ['powershell.exe', '-NoProfile', '-Command',
                 '[System.IO.Ports.SerialPort]::GetPortNames()'],
                capture_output=True, text=True, timeout=5, check=False).stdout
            result = [{'device': name, 'description': 'Windows 串口'}
                      for name in re.findall(r'(?m)^\s*(COM\d{1,3})\s*$', output)]
        except (OSError, subprocess.SubprocessError):
            result = []
    else:
        try:
            from serial.tools import list_ports as ports
            result = [{'device': p.device, 'description': p.description or ''}
                      for p in ports.comports()]
        except Exception:
            result = []
    _port_cache = (now, result)
    return result


def check_lc(frame):
    if len(frame) != LC_LENGTH or frame[:2] != b'LC' or frame[2] != 1 or frame[9] != 0:
        raise RelayError('收到格式错误的 LC 指令')


def pump(serial_port, sock, stop, sleep=time.sleep):
    """Copy bytes both ways until stopped or the link breaks."""
    pending = bytearray()
    while not stop.is_set():
        try:
            readable, _, _ = select.select([sock], [], [], 0)
        except (OSError, ValueError):
            raise RelayError('控制连接已关闭')
        if readable:
            chunk = sock.recv(512)
            if not chunk:
                raise RelayError('导航服务已断开')
            pending += chunk
            while len(pending) >= LC_LENGTH:
                frame = bytes(pending[:LC_LENGTH])
                del pending[:LC_LENGTH]
                check_lc(frame)
                serial_port.write(frame)
        waiting = serial_port.in_waiting
        if waiting > 4096:
            raise RelayError('雷达数据积压，请检查串口速率和 B 板连接')
        if waiting:
            data = serial_port.read(min(waiting, 2048))
            if data:
                sock.sendall(data)
        else:
            sleep(.002)


class SerialRelay:
    """Background bridge between one serial port and the app's loopback port."""
    def __init__(self, port, bridge):
        self.port = normalize_port(port)
        if not valid_port(self.port):
            raise RelayError('串口名称无效，应类似 COM5')
        self.bridge = bridge
        self.error = ''
        self.connected = False
        self.process = None
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.run, name='serial-relay', daemon=True)
        self.thread.start()

    @property
    def active(self):
        return self.thread.is_alive()

    def status(self):
        return dict(port=self.port, connected=self.connected, active=self.active,
                    error=self.error)

    def run(self):
        com_on_wsl = sys.platform != 'win32' and self.port.upper().startswith('COM')
        if com_on_wsl:
            self._powershell()
            return
        try:
            import serial
        except ImportError:
            self._powershell()
            return
        sock = serial_port = None
        try:
            serial_port = serial.Serial()
            serial_port.port = self.port
            serial_port.baudrate = BAUD
            serial_port.timeout = .04
            serial_port.write_timeout = .07
            # Keep DTR/RTS low before opening, like B-Relay.ps1, so the board
            # is not reset by a control-line transition.
            serial_port.dtr = False
            serial_port.rts = False
            try:
                serial_port.open()
            except Exception as exc:
                raise RelayError('无法打开 %s：%s' % (self.port, exc))
            try:
                sock = socket.create_connection(('127.0.0.1', self.bridge), timeout=3)
            except OSError:
                raise RelayError('导航服务端口尚未监听')
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.connected = True
            pump(serial_port, sock, self.stop)
        except RelayError as exc:
            self.error = str(exc)
        except Exception as exc:
            self.error = str(exc) or type(exc).__name__
        finally:
            self.connected = False
            for item in (serial_port, sock):
                if item is not None:
                    try:
                        item.close()
                    except Exception:
                        pass

    def _powershell(self):
        """Fallback used when pyserial is unavailable (or for COM ports in WSL)."""
        script = Path(__file__).resolve().with_name('B-Relay.ps1')
        if not script.exists():
            self.error = '找不到 B-Relay.ps1，无法启动串口中继'
            return
        executable = shutil.which('powershell.exe') or shutil.which('powershell')
        if not executable:
            self.error = '未安装 pyserial，且找不到 PowerShell，无法打开串口'
            return
        path = str(script)
        if sys.platform != 'win32':
            try:
                path = subprocess.run(['wslpath', '-w', path], capture_output=True,
                                      text=True, timeout=5).stdout.strip()
            except (OSError, subprocess.SubprocessError):
                path = ''
            if not path:
                self.error = '无法转换 B-Relay.ps1 的路径'
                return
        try:
            self.process = subprocess.Popen(
                [executable, '-NoProfile', '-ExecutionPolicy', 'Bypass',
                 '-File', path, '-Port', self.port, '-BridgePort', str(self.bridge)],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except OSError as exc:
            self.error = '无法启动 PowerShell 中继：%s' % exc
            return
        self.connected = True
        while not self.stop.is_set():
            if self.process.poll() is not None:
                self.connected = False
                self.error = '串口中继已退出，请检查 %s 是否被占用' % self.port
                return
            time.sleep(.15)
        self.connected = False
        if self.process.poll() is None:
            try:
                self.process.terminate()
            except OSError:
                pass

    def close(self):
        self.stop.set()
        if self.process is not None and self.process.poll() is None:
            try:
                self.process.terminate()
            except OSError:
                pass
        if self.thread.is_alive():
            self.thread.join(timeout=1.5)
