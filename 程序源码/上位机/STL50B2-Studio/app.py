"""Local application server. Only read resources explicitly listed below."""
import argparse
import json
import pathlib
import re
import secrets
import threading
import time
import traceback
from collections import OrderedDict
import urllib.parse
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from bt_link import DEFAULT_ADDRESS as BT_ADDRESS
import diag
from import_sample import SAMPLE
from radar import Recording, demo
from planner import plan
from autonomy import CTRL_DT, Navigation
from mapstore import MapStore
from duplex import Board
from serialrelay import RelayError, SerialRelay, list_ports, normalize_port, valid_port
from source import Live, normalize, snapshot

ROOT = pathlib.Path(__file__).resolve().parent
LIMIT = 16 * 1024 * 1024
ASSETS = {'/': ('index.html', 'text/html'), '/app.js': ('app.js', 'text/javascript'),
          '/navigation.js': ('navigation.js', 'text/javascript'),
          '/navigation.css': ('navigation.css', 'text/css'),
          '/autonomy.js': ('autonomy.js', 'text/javascript'),
          '/autonomy.css': ('autonomy.css', 'text/css'),
          '/style.css': ('style.css', 'text/css'), '/mark.svg': ('mark.svg', 'image/svg+xml')}


class JsonRecording:
    def __init__(self, data, name):
        self.sweeps = []
        stamps = []
        snapshot_file = name.lower().endswith('.json')
        if snapshot_file:
            self.sweeps = snapshot(json.loads(data))
            stamps = [s['timestamp'] for s in self.sweeps]
        for line in ([] if snapshot_file else data.splitlines()):
            if not line.strip():
                continue
            row = json.loads(line)
            self.sweeps.append(normalize(row, {}))
            stamps.append(float(row.get('timestamp', 0)))
            if len(self.sweeps) > 4000:
                raise ValueError
        if not stamps:
            raise ValueError
        delta = stamps[-1] - stamps[0]
        hz = (len(stamps)-1)/delta if delta > 0 else 7
        self.meta = dict(name=name, count=len(stamps), hz=hz if .1 <= hz <= 60 else 7)


class Sessions:
    """Separate map and controller state for each browser tab."""
    def __init__(self, server=None):
        self.server=server
        self.lock = threading.Lock()
        self.items_lock = threading.Lock()
        self.items = OrderedDict()

    @staticmethod
    def watch(key, nav):
        """记录导航/定位状态与自主跟随的瞬态跳变，供 /api/diag 回看。"""
        tag = key[-6:]
        diag.edge(('status', key), nav.status, 'nav', f'导航状态 -> {nav.status}', session=tag)
        diag.edge(('track', key), nav.slam.status, 'slam', f'定位状态 -> {nav.slam.status}', session=tag)
        diag.edge(('recover', key), nav.slam.recover, 'slam', f'重定位 recover={nav.slam.recover}', session=tag)
        diag.edge(('follow', key), getattr(nav, 'following', False), 'nav',
                  f'自主跟随 following={getattr(nav, "following", False)}', session=tag)

    def sense(self, key, nav, board):
        """把实时流中尚未处理的扫描送进导航。调用方须持有 self.lock。"""
        stream=self.server.live.state(nav.last_index or 0)
        if stream['error']:
            nav.stop('stale')
            nav.slam.status='stale'
            if nav.slam.graph.frames:
                nav.slam.recover=True
            nav.path=[]
        elif stream['scans']:
            live_board=isinstance(board,Board)
            if live_board:
                from duplex import MAX_V, MAX_W
                link=board.info(key)
                a,b=link['axes']
                nav.following=link['armed'] and link['mode']=='auto'
                nav.limits=(MAX_V,MAX_W)
                nav.velocity=(a*MAX_V/100,-b*MAX_W/100)
                virtual=link['virtual']
            else:
                virtual=False
            # 一次请求可能积压多圈扫描：逐圈按各自时间戳/里程更新，
            # 只取最后一圈会把 dt 拉长，转弯时预测偏差会导致 ICP 丢定位；
            # 积压超过 4 圈时只补最近 4 圈，避免“处理越慢积压越多”的雪球
            scans=stream['scans'][-4:]
            for s in scans:
                # 页面暂停/请求间隔长不强制重定位：车未移动时继续用上一帧位姿做 ICP，
                # 真正位姿跳变由 ICP 失败（lost）自然触发重定位，避免卡在“等待重定位”
                dt=s['timestamp']-getattr(nav,'stamp',s['timestamp']-.1)
                odom=s.get('odom') if live_board else None
                rpm=None if (not live_board or virtual) else s.get('rpm')
                nav.read_scan(s['index'],s['points'],odom,dt,rpm)
                nav.stamp=s['timestamp']
            nav.sensed=scans[-1].get('received',self.server.live.last)

    def hold(self):
        """网页在后台时浏览器会把定时器节流到秒级，前端心跳会断。
        自主移动改由服务端维持：继续处理实时扫描并按同一套条件续期，与页面可见性无关。"""
        board=getattr(self.server,'live',None)
        if not isinstance(board,Board):
            return
        with self.items_lock:
            pairs=list(self.items.items())
        for key,nav in pairs:
            if nav.source!='live' or not board.auto_owned(key):
                continue
            if not self.lock.acquire(timeout=.01):
                return
            try:
                before=nav.last_index
                self.sense(key,nav,board)
                if nav.last_index==before:
                    nav.control_fast()   # 扫描间隙按 20Hz 直接刷新双向量角速度指令
                board.hold_auto(key,nav)
                self.watch(key,nav)
            finally:
                self.lock.release()

    def keep(self):
        while True:
            time.sleep(CTRL_DT)
            try:
                self.hold()
            except Exception as exc:    # 后台线程不能因单次异常退出
                diag.log('api','后台续期异常: '+str(exc)[:80])

    def handle(self, data):
        action = data['action']
        if action == 'drive':
            # 控制心跳不排队等全局会话锁：建图/规划一次可能算上百毫秒，
            # 心跳若被堵在后面就会拖到租约过期，表现为“控制未启用或已超时”
            with self.items_lock:
                key = data['session']
                if key not in self.items:
                    raise ValueError('会话已结束，请重置')
                self.items.move_to_end(key)
                nav = self.items[key]
            board = getattr(self.server, 'live', None)
            if not isinstance(board, Board):
                raise ValueError('当前是只读点云模式')
            info = board.issue(key, nav, data)
            info['board'] = board.info(key)
            self.watch(key, nav)
            return dict(session=key, source=nav.source, **info)
        with self.lock:
            info={}
            if action in ('new','restore'):
                key = secrets.token_hex(16)
                if action=='restore':
                    nav,kind,rec=self.server.store.read(bool(data.get('previous')),data.get('zone'))
                    nav.source=kind
                    if rec:
                        info['recording']=self.server.import_data(*rec)
                else:
                    nav=Navigation(data['mode'], data.get('radius', .15), data.get('margin', 0.))
                    nav.source=data.get('source','default') if nav.mode=='scan' else 'sim'
                with self.items_lock:
                    self.items[key]=nav
                    if len(self.items) > 8:
                        self.items.popitem(last=False)
            else:
                key = data['session']
                with self.items_lock:
                    if key not in self.items:
                        raise ValueError('会话已结束，请重置')
                    self.items.move_to_end(key)
                    nav = self.items[key]
            board = getattr(self.server,'live',None)
            if action=='save':
                rec=None
                if nav.source=='file':
                    upload=self.server.upload
                    if upload is None or upload.meta['id']!=data.get('id'):
                        raise ValueError('导入数据已更换')
                    rec=upload.original
                self.server.store.save(nav,nav.source,rec,data.get('zone'))
                info['zones']=self.server.store.zones()
                info['tiles']=nav.tile_count
            elif action == 'step':
                for _ in range(max(1, min(int(data.get('count', 1)), 4))):
                    nav.step()
            elif action == 'scan':
                if nav.source=='live':
                    raise ValueError('实时定位只读取服务端扫描')
                nav.read_scan(int(data['index']),data['points'],dt=data.get('dt',.1))
            elif action=='sensor' and nav.source=='live':
                self.sense(key,nav,board)
            elif action == 'stale':
                nav.stop('stale')
                nav.slam.status='stale'
                nav.path = []
            elif action not in ('new','restore'):
                nav.change(action,data.get('value'))
            if isinstance(board,Board):
                board.check_navigation(key,nav)
                info['board']=board.info(key)
            self.watch(key,nav)
            return dict(nav.state(), session=key,source=nav.source,**info)


class Studio(ThreadingHTTPServer):
    def import_data(self,name,data):
        if name.lower().endswith('.bin'):
            rec = Recording(data, name)
        elif name.lower().endswith(('.jsonl', '.json')):
            rec = JsonRecording(data, name)
        else:
            raise ValueError
        rec.meta['id'] = secrets.token_hex(8)
        rec.original=(name,data)
        self.upload=rec
        return rec.meta

    def link_info(self):
        board = self.live
        is_board = isinstance(board, Board)
        relay = self.relay
        return dict(
            board=is_board,
            connected=bool(is_board and (board.connected or getattr(board, 'virtual', False))),
            mode=('bt' if is_board and board.bt else 'espnow') if is_board else None,
            bt=bool(is_board and board.bt),
            bt_connected=bool(is_board and board.bt and board.bt.connected),
            bt_address=getattr(getattr(board, 'bt', None), 'address', None) or BT_ADDRESS,
            free=bool(is_board and getattr(board, 'free_arm', False)),
            pin_required=bool(is_board and board.pin and not getattr(board, 'free_arm', False)),
            bridge_port=board.port if is_board else self.bridge_port,
            ports=list_ports(),
            relay=relay.status() if relay else None,
        )

    def connect_link(self, data):
        """Create the duplex link if needed and open the B-board serial port."""
        if not isinstance(data, dict):
            raise ValueError('无效连接请求')
        port = normalize_port(data.get('port'))
        if not valid_port(port):
            raise ValueError('请填写有效的 B 板串口，例如 COM5')
        mode = data.get('mode', 'bt')
        if mode not in ('bt', 'espnow'):
            raise ValueError('不支持的 STM32 链路')
        address = str(data.get('bt') or BT_ADDRESS).strip()
        if mode == 'bt':
            if not re.fullmatch(r'(?:[0-9A-Fa-f]{2}:){5}[0-9A-Fa-f]{2}', address):
                raise ValueError('蓝牙地址格式应为 XX:XX:XX:XX:XX:XX')
            try:
                import bleak  # noqa: F401
            except ImportError:
                raise ValueError('蓝牙直连需要安装 bleak（pip install bleak）')
        with self.link_lock:
            board = self.live
            existing = isinstance(board, Board)
            if existing and board.link.owner:
                raise ValueError('请先停止并锁定移动控制再重新连接')
            created = not existing
            old_live = None if existing else board
            if created:
                try:
                    # Let the OS pick a free loopback port.  The old fixed 9126
                    # listener may already belong to another running instance
                    # or an external Relay.cmd, and Windows would still allow
                    # the duplicate bind.
                    board = Board(0, True, free_arm=True)
                except OSError:
                    raise ValueError('无法创建本机串口桥接端口')
            try:
                relay = self.relay
                if not board.connected:
                    if not (relay and relay.active and relay.port == port):
                        if relay:
                            relay.close()
                            self.relay = None
                        relay = SerialRelay(port, board.port)
                        self.relay = relay
                    deadline = time.monotonic() + 3
                    while (time.monotonic() < deadline and not relay.connected
                           and not relay.error):
                        time.sleep(.02)
                    if relay.error or not relay.connected:
                        error = relay.error or '串口连接超时，请检查 %s 和 B 板连接' % port
                        relay.close()
                        self.relay = None
                        raise ValueError(error)
                board.set_bt(address if mode == 'bt' else None)
            except (RelayError, OSError) as exc:
                if created:
                    self._drop_new_board(board)
                raise ValueError(str(exc))
            except Exception:
                if created:
                    self._drop_new_board(board)
                raise
            if created:
                if isinstance(old_live, Live):
                    old_live.stop.set()
                self.live = board
            info = self.link_info()
            info.update(message='已连接 ' + port,
                        restore=bool(self.autoload and self.store.path.exists()))
            return info

    def _drop_new_board(self, board):
        if self.relay:
            self.relay.close()
            self.relay = None
        board.stop.set()
        board.close()
        board.thread.join(timeout=1)

    def disconnect_link(self):
        with self.link_lock:
            board = self.live
            if isinstance(board, Board) and board.link.owner:
                raise ValueError('请先停止并锁定移动控制')
            if self.relay:
                self.relay.close()
                self.relay = None
            if isinstance(board, Board):
                board.stop.set()
                board.close()
                board.thread.join(timeout=1.5)
                self.live = Live(self.live_config)
            return self.link_info()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass

    def send_data(self, value, mime='application/json', code=200):
        if not isinstance(value, bytes):
            value = json.dumps(value, ensure_ascii=False, separators=(',', ':')).encode()
        self.send_response(code)
        self.send_header('Content-Type', mime+'; charset=utf-8')
        self.send_header('Content-Length', str(len(value)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Content-Security-Policy', "default-src 'self'; style-src 'self' 'unsafe-inline'; frame-ancestors 'none'; object-src 'none'")
        self.end_headers()
        try:
            self.wfile.write(value)
        except (ConnectionError, TimeoutError):
            pass

    def local(self):
        allowed = {f'{host}:{self.server.server_port}' for host in ('localhost', '127.0.0.1')}
        return self.headers.get('Host') in allowed

    def do_GET(self):
        if not self.local():
            return self.send_error(403)
        url = urllib.parse.urlsplit(self.path)
        args = dict(urllib.parse.parse_qsl(url.query))
        if url.path in ASSETS:
            name, mime = ASSETS[url.path]
            return self.send_data((ROOT/'web'/name).read_bytes(), mime)
        try:
            if url.path == '/api/live':
                return self.send_data(self.server.live.state(int(args.get('after', 0))))
            if url.path == '/api/meta':
                return self.send_data(dict(self.server.default.meta, id='default',
                     restore=self.server.autoload and self.server.store.path.exists(),
                     zones=self.server.store.zones(),
                     board=isinstance(self.server.live,Board)))
            if url.path == '/api/connect':
                return self.send_data(self.server.link_info())
            if url.path == '/api/sessions':
                sessions = self.server.sessions
                with sessions.items_lock:
                    items = list(sessions.items.items())
                result = []
                for key, nav in items:
                    try:
                        result.append(dict(session=key, source=nav.source, mode=nav.mode,
                                           state=nav.state()))
                    except Exception:
                        continue
                return self.send_data(result)
            if url.path == '/api/diag':
                since = float(args.get('since', 0) or 0)
                limit = max(1, min(int(args.get('limit', 1000) or 1000), 5000))
                return self.send_data(dict(now=round(time.time(), 3), events=diag.read(since, limit)))
            if url.path == '/api/scan':
                key = args.get('id', 'default')
                rec = self.server.default if key == 'default' else self.server.upload
                if rec is None or (key != 'default' and rec.meta['id'] != key):
                    return self.send_data({'error': '录制已被替换，请重新导入'}, code=409)
                i = int(args['i'])
                if not 0 <= i < len(rec.sweeps):
                    raise ValueError
                count = min(8, max(1, int(args.get('n', 1))))
                scans = []
                for index in range(max(0, i-count+1), i+1):
                    s = rec.sweeps[index]
                    scans.append(dict(s if isinstance(s, dict) else s.as_dict(), index=index))
                return self.send_data(scans)
        except (ValueError, KeyError):
            return self.send_error(400)
        self.send_error(404)

    def do_POST(self):
        if not self.local():
            return self.send_error(403)
        url = urllib.parse.urlsplit(self.path)
        if url.path in ('/api/connect', '/api/disconnect'):
            if self.headers.get('X-Lidar-Plan') != '1':
                return self.send_error(403)
            try:
                if url.path == '/api/disconnect':
                    result = self.server.disconnect_link()
                else:
                    size = int(self.headers.get('Content-Length', 0))
                    if not 0 < size <= 4096:
                        return self.send_error(413)
                    result = self.server.connect_link(json.loads(self.rfile.read(size)))
            except ValueError as exc:
                diag.log('api', str(exc)[:100], api=url.path)
                return self.send_data({'error': str(exc)[:100]}, code=400)
            except (KeyError, TypeError, IndexError, AttributeError, OverflowError):
                diag.log('api', '无效连接请求', api=url.path)
                return self.send_data({'error': '无效连接请求'}, code=400)
            return self.send_data(result)
        if url.path=='/api/halt' and self.headers.get('X-Lidar-Plan')=='1':
            board=self.server.live
            if isinstance(board,Board):
                board.issue(None,None,{'command':'halt'})
            return self.send_data({'locked':True})
        if url.path == '/api/navigation' and self.headers.get('X-Lidar-Plan') == '1':
            data = None
            try:
                size = int(self.headers.get('Content-Length', 0))
                if not 0 < size <= 512*1024:
                    return self.send_error(413)
                data = json.loads(self.rfile.read(size))
                result = self.server.sessions.handle(data)
            except ValueError as exc:
                diag.log('api', str(exc)[:100], action=(data or {}).get('action'),
                         command=(data or {}).get('command'))
                return self.send_data({'error':str(exc)[:100]},code=400)
            except OSError:
                diag.log('api', '地图文件不存在或无法访问', action=(data or {}).get('action'))
                return self.send_data({'error':'地图文件不存在或无法访问'},code=400)
            except (KeyError, TypeError, IndexError, AttributeError, OverflowError, RecursionError) as exc:
                # 记录异常类型与最深层栈帧，便于定位接口 400 的根因
                tb = traceback.extract_tb(exc.__traceback__)
                where = ('%s:%d' % (pathlib.Path(tb[-1].filename).name, tb[-1].lineno)
                         if tb else '?')
                diag.log('api', '无效导航请求 %s: %s @%s' % (
                    type(exc).__name__, str(exc)[:80], where),
                    action=(data or {}).get('action'))
                return self.send_data({'error':'无效导航请求'},code=400)
            if isinstance(result, dict) and result.get('error'):
                diag.log('api', str(result['error'])[:100], action=(data or {}).get('action'))
            return self.send_data(result)
        if url.path == '/api/plan' and self.headers.get('X-Lidar-Plan') == '1':
            try:
                size = int(self.headers.get('Content-Length', 0))
                if not 0 < size <= 512*1024:
                    return self.send_error(413)
                payload=json.loads(self.rfile.read(size))
                result = plan(payload)
            except (ValueError, KeyError, TypeError, AttributeError, OverflowError, RecursionError):
                return self.send_data({'error':'地图、车体或坐标参数无效'}, code=400)
            return self.send_data(result)
        if self.headers.get('X-Lidar-Import') != '1':
            return self.send_error(403)
        if url.path != '/api/import':
            return self.send_error(404)
        if not self.server.loading.acquire(False):
            return self.send_data({'error': '正在处理另一个文件'}, code=409)
        try:
            size = int(self.headers.get('Content-Length', 0))
            if not 0 < size <= LIMIT:
                return self.send_data({'error': '请选择不超过 16 MiB 的非空文件'}, code=413)
            name = dict(urllib.parse.parse_qsl(url.query))['name'][:240]
            data = self.rfile.read(size)
            self.send_data(self.server.import_data(name,data))
        except (ValueError, TypeError, IndexError, KeyError, AttributeError, OverflowError, RecursionError):
            self.send_data({'error': '无法解析，请检查 BIN 是否有完整圈，或核对 JSON / JSONL 格式。'}, code=400)
        finally:
            self.server.loading.release()


def make_server(port, sample=None, config=None, maps=None, bridge=9126):
    server = Studio(('127.0.0.1', port), Handler)
    server.store=MapStore(maps or ROOT/'data'/'maps')
    server.autoload=True
    server.default = (Recording(sample.read_bytes(), sample.name) if sample
                      else Recording(demo(), '模拟场景 · 室内工坊'))
    server.upload = None
    server.loading = threading.Lock()
    server.sessions = Sessions(server)
    threading.Thread(target=server.sessions.keep,daemon=True).start()
    server.live = Live(config)
    server.live_config = config
    server.bridge_port = bridge
    server.relay = None
    server.link_lock = threading.RLock()
    return server


def main():
    parser = argparse.ArgumentParser(description='巡迹 · LiDAR Studio')
    parser.add_argument('--port', type=int, default=8790)
    parser.add_argument('--demo', action='store_true')
    parser.add_argument('--open', action='store_true')
    parser.add_argument('--bridge',type=int,help='Loopback TCP port for the B-board gateway')
    parser.add_argument('--allow-motion',action='store_true',help='Enable LC handshake, still requires manual arming')
    parser.add_argument('--no-pin',action='store_true',help='Skip the terminal enable code; still requires clicking Arm')
    parser.add_argument('--bt',nargs='?',const='C4:26:04:07:04:D0',default=None,metavar='ADDR',
                        help='Send LC commands over Bluetooth LE (HC-04BLE) instead of ESP-NOW; needs --bridge for scans')
    parser.add_argument('--virtual-board', action='store_true', help='Use a simulated duplex link')
    parser.add_argument('--config', type=pathlib.Path, default=ROOT/'source.json')
    args = parser.parse_args()
    if args.allow_motion and not args.bridge:
        parser.error('--allow-motion requires --bridge')
    if args.no_pin and not args.allow_motion:
        parser.error('--no-pin requires --allow-motion')
    if args.bt and not args.bridge:
        parser.error('--bt requires --bridge (scans still come from the B board)')
    if args.virtual_board and (args.bridge or args.allow_motion):
        parser.error('virtual board is isolated from hardware')
    if args.bridge and args.demo:
        parser.error('--demo cannot use a board')
    sample = SAMPLE if SAMPLE.exists() and not args.demo else None
    cfg = None
    if args.config.exists() and not args.demo and not args.bridge:
        cfg = json.loads(args.config.read_text(encoding='utf-8-sig'))
    with make_server(args.port, sample, cfg, bridge=args.bridge or 9126) as server:
        server.autoload=not args.demo or args.virtual_board
        if args.virtual_board:
            from virtual_board import VirtualBoard
            server.store=MapStore(ROOT/'data'/'maps-virtual')
            server.live=Board(0,True)
            server.live.virtual=True
            server.live.pin='000000'
            server.emulator=VirtualBoard(server.live)
        if args.bridge:
            server.live=Board(args.bridge,args.allow_motion,bt_address=args.bt,free_arm=args.no_pin)
            print('B board gateway 127.0.0.1',server.live.port,flush=True)
            if args.bt:
                print('指令输出：蓝牙 HC-04BLE',args.bt,'（B 板只收雷达扫描）',flush=True)
            if server.live.pin:
                if server.live.free_arm:
                    print('LC output locked / 免启用码模式（页面上点“启用控制”即可）',flush=True)
                else:
                    print('LC output locked / 本次启用码',server.live.pin,flush=True)
        url = f'http://127.0.0.1:{server.server_port}/'
        print(f'巡迹 · LiDAR Studio   {url}   Ctrl+C 停止', flush=True)
        if args.open:
            import shutil
            import subprocess
            if shutil.which('cmd.exe'):
                subprocess.Popen(['cmd.exe', '/d', '/c', 'start', '', url])
            else:
                webbrowser.open(url)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            server.live.stop.set()
            if server.relay:
                server.relay.close()
            if server.live.thread:
                server.live.thread.join(timeout=1)
            if hasattr(server.live,'close'):
                server.live.close()


if __name__ == '__main__':
    main()
