"""PC end of the rc1 ESP-NOW link. A single stream carries scans and LC replies."""
import binascii
import math
import secrets
import socket
import struct
import threading
import time
from collections import deque

from radar import Assembler, Decoder
import diag

# 速度标度按轮速 rpm 计：轮径 65mm，1rpm = π×0.065/60 ≈ 3.4034mm/s
# 满轴 ±100 对应最大速度指令 400rpm（≈1.361m/s）；前进/后退点动固定 100rpm（≈0.340m/s，轴值 ±25）
# 注意：STM32 07D 固件 LC_SPD_FULL_RPM=400，实车目标转速 = 轴值×4rpm
RPM_TO_MS = math.pi * .065 / 60.
SPEED_FULL_RPM = 400
JOG_FB_RPM = 100
MAX_V = SPEED_FULL_RPM * RPM_TO_MS
MAX_W = 1.0   # 满轴转角指令 ±1.0rad/s（±57.3°/s），与 STM32 07D 固件 LC_YAW_FULL_DEG10=573 对齐（上位机 w 单位即 rad/s）
W_CMD_MAX = 2.0   # 上位机角速度指令限幅（rad/s）：增大控制律/航向环输出上限；超过满轴 MAX_W 时经 axes 归一化限到轴值 ±100
# 点动 L/R 取满轴 42%（±0.42rad/s）
JOG = {'F':(JOG_FB_RPM*RPM_TO_MS,0.), 'B':(-JOG_FB_RPM*RPM_TO_MS,0.),
       'L':(0.,.42*MAX_W), 'R':(0.,-.42*MAX_W)}
# 蓝牙（HC-04BLE 透传）往返比 ESP-NOW 慢一个连接间隔量级，回执新鲜度与等待窗口都要放宽：
# STM32 自身 LC_ACTIVE_MS=500ms 超时仍是最终兜底，这里只影响上位机判“就绪”的抖动
BT_REPLY_TTL = .90      # 蓝牙模式下等待回执的指令保留时长
BT_READY_WINDOW = .60   # 蓝牙模式下回执距现在多久仍算就绪（连接间隔抖动时留足余量）


def packet(seq,speed=0,turn=0,kind=1):
    if max(abs(speed),abs(turn))>100 or kind not in (1,2,3,4):
        raise ValueError('LC range')
    buf=struct.pack('<2sBIbbB',b'LC',kind,seq&0xffffffff,speed,turn,0)
    return buf+struct.pack('<H',binascii.crc_hqx(buf,0xffff))


def axes(v,w):
    # Rate-limit the pair by a common scale so the pursuit curvature is preserved.
    scale=max(1.,abs(v)/MAX_V,abs(w)/MAX_W)
    return round(100*v/MAX_V/scale),round(-100*w/MAX_W/scale)


def odom_packet(seq,v,w,pitch):
    def q(value):
        return max(-127,min(127,round(value)))
    raw=struct.pack('<2sBIbbb',b'LC',5,seq,q(v*500),q(w*50),q(pitch*2))
    return raw+struct.pack('<H',binascii.crc_hqx(raw,0xffff))


class MotorLink:
    def __init__(self):
        self.seq=secrets.randbits(32)
        self.pending={}
        self.ack={2:-math.inf,3:-math.inf}
        self.owner=None
        self.request=(0.,0.)
        self.actual=(0,0)
        self.until=0.
        self.reason='等待双端零速确认'
        self.lease=None
        self.mode='stop'
        self.last=-math.inf
        self.since=0.
        self.valid_before=0.
        self.odom=None
        self.telem=None     # STM32 kind=6 实测遥测：(到达时刻, 车速0.1rpm, 偏航0.1°/s, 俯仰0.01°, flags)
        self.via_bt=False   # True=指令经蓝牙直达 STM32，A 板回执由蓝牙连接代替
        self.map_ok=False   # True=激光雷达地图/定位仍在跟踪：蓝牙回执中断时仍允许继续导航

    def measured(self,now):
        if self.odom and 0<=now-self.odom[0]<.23:
            return self.odom[1:]
        # 没有 kind=5 里程帧时，用 STM32 类型 6 遥测合成里程：
        # 平均轮速 → 线速度 v，陀螺偏航角速度（右转为正）→ 逆时针为正的 w
        t=self.telem
        if t and 0<=now-t[0]<.30 and (t[4]&3)==1:
            _,spd,yaw,pitch,flags=t
            return (spd/10*RPM_TO_MS, -yaw/10*math.pi/180, pitch/100)
        return None

    def receive(self,kind,seq,speed,turn,*extra):
        now=time.monotonic()
        if kind==6:
            # STM32 遥测：Decoder 回调参数映射为 (kind, 车速0.1rpm, 偏航0.1°/s, 俯仰0.01°, flags)
            self.telem=(now,seq,speed,turn,extra[0] if extra else 0)
            return
        if kind!=5:
            self.reply(kind,seq,speed,turn,now)
            return
        sent=self.pending.get(seq)
        if (sent and now-sent[0]<.22 and (not self.odom or sent[0]>self.odom[0])
                and abs(speed)<127 and abs(turn)<127):
            self.odom=(sent[0],speed*.002,turn*.02,extra[0]*.5)

    def window(self):
        return BT_READY_WINDOW if self.via_bt else .245

    def ready(self,now):
        if self.via_bt:
            return now-self.ack[3]<BT_READY_WINDOW   # 蓝牙模式只需 STM32 的类型 3 回执
        return now-min(self.ack.values())<.245

    def tolerant(self,now):
        """蓝牙回执中断但地图/定位仍在跟踪时放宽就绪判定（ESP-NOW 保持原规则）。"""
        return self.ready(now) or (self.via_bt and self.map_ok)

    def stop(self,reason):
        if self.owner:
            diag.log('link', f'控制中断: {reason}', mode=self.mode)
        self.owner=self.lease=None
        self.request=(0.,0.)
        self.mode='stop'
        self.reason=reason
        self.ack={2:-math.inf,3:-math.inf}
        self.pending.clear()
        self.odom=None

    def reply(self,kind,seq,speed,turn,now):
        if kind==4:
            self.stop('A 板报告超时')
            return
        sent=self.pending.get(seq)
        ttl=BT_REPLY_TTL if self.via_bt else .24
        if sent and now-sent[0]<ttl and sent[1:]==(speed,turn):
            # 蓝牙模式记回执到达时刻而不是发帧时刻：蓝牙转发延迟不应消耗新鲜度预算，
            # 否则往返一抖动就会在“就绪/等待”之间反复翻转；ESP-NOW 路径保持原语义
            self.ack[kind]=now if self.via_bt else max(self.ack[kind],sent[0])

    def arm(self,owner,now):
        if self.owner or not self.tolerant(now) or self.actual!=(0,0):
            raise ValueError('需要空闲链路及 A 板和 STM32 的新鲜零速回执')
        self.lease=secrets.token_hex(16)
        self.owner=owner
        self.reason=''
        self.until=now+.36
        return self.lease

    def request_motion(self,owner,lease,mode,now,velocity=None):
        if not self.owner or self.owner!=owner or self.lease!=lease or now>=self.until or not self.tolerant(now):
            raise ValueError('控制未启用或已超时')
        if mode not in ('stop','auto',*JOG):
            raise ValueError('不支持的动作')
        if mode!=self.mode:
            self.since=now
        self.mode=mode
        if velocity is not None:
            # 航向闭环始终开启：各模式都可携带航向 PD 给出的角速度指令
            self.request=velocity
        else:
            self.request=JOG.get(mode,(0.,0.))
        # 心跳 90 ms 一次；租约留出页面定时器抖动与线程调度的余量，仍短于 STM32 的 500 ms 兜底
        self.until=now+.40

    def cycle(self,now,scan_age):
        ttl=BT_REPLY_TTL if self.via_bt else .25
        self.pending={k:v for k,v in self.pending.items() if now-v[0]<ttl}
        if self.owner:
            if now>=self.until or now-self.last>.22 or not self.tolerant(now):
                self.stop('控制心跳或回执超时')
            elif scan_age>.32:
                self.stop('雷达扫描已超时')
            elif self.mode=='auto' and now>=self.valid_before:
                self.stop('自主规划已过期')
            elif self.mode in ('F','B') and now-self.since>=3.:
                self.stop('点动超过 3 秒')
        target=axes(*self.request) if self.owner else (0,0)
        # 点动前进/后退要求按下即给满 ±100rpm，不走斜坡；其余动作仍按 (14,24)/周期限速
        if target!=(0,0) and self.mode not in ('F','B'):
            target=tuple(max(a-d,min(a+d,b)) for a,b,d in zip(self.actual,target,(14,24)))
        self.last=now
        self.actual=target
        self.seq=(self.seq+1)&0xffffffff
        self.pending[self.seq]=(now,*target)
        return packet(self.seq,*target)


class Board:
    """Exclusive reader/writer. The serial relay connects to WSL's loopback listener."""
    def __init__(self,port,enable=False,bt_address=None,free_arm=False):
        self.listener=socket.socket()
        self.listener.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
        self.listener.bind(('127.0.0.1',port))
        self.listener.listen(1)
        self.listener.settimeout(.2)
        self.port=self.listener.getsockname()[1]
        self.stop=threading.Event()
        self.pin=str(secrets.randbelow(900000)+100000) if enable else None
        self.free_arm=bool(free_arm and enable)   # True=免启用码，点击“启用控制”即可
        self.lock=threading.Lock()
        self.buffer=deque(maxlen=8)
        self.last=-math.inf
        self.count=0
        self.connected=False
        self.link=MotorLink()
        self.decoder=Decoder()
        self.bt_decoder=Decoder(self.link.receive)
        self.last_cmd=None
        self.bt=None
        if bt_address:
            from bt_link import BleLink
            self.bt=BleLink(bt_address,self._on_ble_data,log=self._bt_log)
            self.link.via_bt=True
        self.thread=threading.Thread(target=self.run,daemon=True)
        self.thread.start()

    @staticmethod
    def _bt_log(text):
        diag.log('bt', text)
        print(text, flush=True)

    def _on_ble_data(self,data):
        """蓝牙通知收到的字节（STM32 类型 3 回执等）交给独立的 LC 解析器。"""
        with self.lock:
            for _ in self.bt_decoder.feed(data):
                pass

    def set_bt(self,address):
        """连接、替换或关闭蓝牙直连通道。address 为空或 None 时关闭。"""
        address=str(address or '').strip()
        current=self.bt
        if not address:
            if current is None:
                return
            with self.lock:
                self.bt=None
                self.link.via_bt=False
                self.bt_decoder=Decoder(self.link.receive)
            current.close()
            return
        if current is not None and getattr(current,'address',None)==address:
            return
        from bt_link import BleLink
        decoder=Decoder(self.link.receive)
        if current is not None:
            with self.lock:
                self.bt=None
            current.close()
        link=BleLink(address,self._on_ble_data,log=self._bt_log)
        with self.lock:
            self.bt=link
            self.bt_decoder=decoder
            self.link.via_bt=True

    def close(self):
        if self.bt:
            self.bt.close()

    def state(self,after):
        with self.lock:
            error=('等待 B 板串口网关' if not self.connected else
                   '等待有效雷达扫描' if time.monotonic()-self.last>.35 else '')
            diag.edge('live.error', error, 'live', f'实时流: {error}' if error else '实时流恢复')
            stats=self.decoder.stats()
            return dict(configured=True,error=error,count=self.count,seq=self.count,
                        telemetry=dict(frames=stats['frames'],crc_errors=stats['crc'],
                                       discarded_bytes=stats['discarded']),
                        scans=[] if error else [s for s in self.buffer if s['index']>after])

    @staticmethod
    def _map_alive(nav):
        """地图仍在且定位正常：SLAM 已有地图且激光雷达跟踪未丢失。"""
        slam=getattr(nav,'slam',None)
        return bool(slam and getattr(nav,'mode',None)=='scan'
                    and getattr(nav,'source',None)=='live'
                    and slam.status in ('initial','tracking')
                    and slam.graph.frames and not slam.recover)

    def _auto_fresh(self, nav, now):
        """自主移动的规划新鲜度：预览就绪、未重定位、扫描与规划时间不过期。"""
        # 按雷达 7Hz 与建图处理耗时放宽：nav.sensed 是最后一圈扫描到达时刻（滞后最多一圈 143ms）
        return (nav.status=='preview' and not nav.slam.recover
                and now-getattr(nav,'sensed',0)<=.65
                and nav.last_index is not None and self.count-nav.last_index<=4)

    def auto_owned(self, owner):
        with self.lock:
            return self.link.owner==owner and self.link.mode=='auto'

    def hold_auto(self, owner, nav):
        """服务端为自主移动续期：网页切到后台后浏览器定时器被节流，前端心跳会断。
        条件与 issue(command='auto') 完全一致：规划或定位失效时照样立即停止。"""
        with self.lock:
            if self.link.owner!=owner or self.link.mode!='auto':
                return
            now=time.monotonic()
            self.link.map_ok=self._map_alive(nav)
            if not self._auto_fresh(nav,now):
                self.link.stop('规划或定位失效')
                return
            try:
                self.link.request_motion(owner,self.link.lease,'auto',now,nav.velocity)
            except ValueError:
                return
            self.link.valid_before=nav.sensed+.70

    def info(self,owner):
        with self.lock:
            now=time.monotonic()
            bt_ok=bool(self.bt and self.bt.connected)
            a=bt_ok if self.bt else now-self.link.ack[2]<.245
            t=self.link.telem
            telemetry=None if not t or now-t[0]>1.0 else dict(
                rpm=round(t[1]/10,1),yaw=round(t[2]/10,1),pitch=round(t[3]/100,2),
                flags=t[4],age=round(now-t[0],2))
            ready=self.link.ready(now)
            degraded=bool(self.link.via_bt and self.link.map_ok and not ready)
            diag.edge('link.bt', bt_ok if self.bt else None, 'link',
                      '蓝牙已连接' if bt_ok else '蓝牙断开')
            diag.edge('link.ready', ready, 'link', '回执就绪' if ready else '回执中断',
                      reason=self.link.reason)
            diag.edge('link.degraded', degraded, 'link',
                      '蓝牙降级运行（按地图继续导航）' if degraded else '蓝牙恢复正常')
            diag.edge('link.owner', self.link.owner is not None, 'link',
                      '控制已启用' if self.link.owner else '控制已释放', mode=self.link.mode)
            diag.edge('link.map_ok', bool(self.link.map_ok), 'link',
                      '地图跟踪有效' if self.link.map_ok else '地图跟踪失效')
            return dict(enabled=bool(self.pin),connected=self.connected,virtual=getattr(self,'virtual',False),
                        bt=bt_ok if self.bt else None,
                        free=bool(self.free_arm),
                        bt_tx=getattr(self.bt,'tx',0) if self.bt else None,
                        bt_rx=getattr(self.bt,'rx',0) if self.bt else None,
                        armed=self.link.owner==owner and bool(owner),mode=self.link.mode,
                        ready=ready,map_ok=bool(self.link.via_bt and self.link.map_ok),
                        degraded=bool(self.link.via_bt and self.link.map_ok and not ready),
                        axes=self.link.actual,seq=self.link.seq,
                        a=a,mcu=now-self.link.ack[3]<self.link.window(),
                        telemetry=telemetry,
                        reason=self.link.reason if not ready else '')

    def check_navigation(self,owner,nav):
        with self.lock:
            self.link.map_ok=self._map_alive(nav)
            if self.link.owner==owner and self.link.mode=='auto' and nav.status!='preview':
                self.link.stop('自主任务已停止')

    def issue(self,owner,nav,data):
        with self.lock:
            now=time.monotonic()
            self.link.map_ok=self._map_alive(nav)
            mode=data['command']
            new_press=mode in ('L','R') and self.last_cmd!=mode
            self.last_cmd=mode
            if mode=='halt':
                self.link.stop('已停止并锁定')
                return {}
            if not self.pin or not self.connected or now-self.last>.32:
                raise ValueError('没有可写的实时串口链路')
            if nav.mode!='scan' or nav.source!='live':
                raise ValueError('录制与仿真禁止硬件输出')
            if mode=='arm':
                if not self.free_arm and not secrets.compare_digest(str(data['pin']),self.pin):
                    raise ValueError('请输入启动终端中的本次启用码')
                return dict(lease=self.link.arm(owner,now))
            if mode=='auto':
                if not self._auto_fresh(nav,now):
                    self.link.stop('规划或定位失效')
                    raise ValueError('无有效的当前路线')
            if mode in JOG:
                # Reject movement when there is no coverage in the intended sector.
                pts=self.buffer[-1]['points']
                distances=[d/1000 for a,d,_ in pts if mode in ('L','R') or
                           abs((a-(180 if mode=='B' else 0)+180)%360-180)<=50]
                if len(distances)<10 or min(distances)<nav.radius+nav.margin:
                    self.link.stop('点动方向余量不足')
                    raise ValueError('点动方向余量不足')
            velocity=nav.velocity
            if mode!='auto':
                # 航向闭环始终开启：未按转向键（停止/前进/后退）也持续用航向 PD 保持 heading_cmd
                if mode in ('L','R') and new_press:
                    nav.jog_step(mode)
                dt=now-nav.jog_time if nav.jog_time is not None else 0.
                nav.jog_time=now
                w=nav.jog_heading(dt)
                v=JOG[mode][0] if mode in ('F','B') else 0.
                velocity=(v,w)
            self.link.request_motion(owner,data.get('lease'),mode,now,velocity)
            if mode=='auto':
                self.link.valid_before=nav.sensed+.70
            return {}

    def serve(self,conn):
        assembler=Assembler()
        frame_time=0.
        conn.settimeout(.012)
        conn.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
        with self.lock:
            self.link=MotorLink()
            self.link.via_bt=self.bt is not None
            self.decoder=Decoder(self.link.receive)
            self.bt_decoder=Decoder(self.link.receive)
            self.connected=True
        try:
            while not self.stop.is_set():
                try:
                    chunk=conn.recv(4096)
                    if not chunk:
                        break
                except socket.timeout:
                    chunk=b''
                send=None
                with self.lock:
                    now=time.monotonic()
                    for frame in self.decoder.feed(chunk):
                        if now-frame_time>.25:
                            assembler=Assembler()
                        frame_time=now
                        sweep=assembler.push(frame)
                        if sweep:
                            self.count+=1
                            self.buffer.append(dict(sweep.as_dict(),index=self.count,timestamp=time.time(),received=now,
                                                    odom=self.link.measured(now)))
                            self.last=now
                    # 20Hz 下发：与自主控制周期对齐，转向轴变化能及时送到 STM32 陀螺仪环
                    if self.pin and (now-self.link.last>=.05 or
                                     (not self.link.owner and self.link.actual!=(0,0))):
                        send=self.link.cycle(now,now-self.last)
                if send:
                    if self.bt:
                        self.bt.write(send)   # 蓝牙模式：指令走 BLE，B 板只负责上行扫描
                    else:
                        conn.sendall(send)
        finally:
            with self.lock:
                self.connected=False
                self.buffer.clear()
                self.last=-math.inf
                self.link.stop('已断开')
            if self.pin:
                try:
                    for k in (1,2,3):
                        zero=packet(self.link.seq+k)
                        if self.bt:
                            self.bt.write(zero)
                        else:
                            conn.sendall(zero)
                        time.sleep(.025)
                except OSError:
                    pass

    def run(self):
        with self.listener:
            while not self.stop.is_set():
                try:
                    conn,_=self.listener.accept()
                    with conn:
                        self.serve(conn)
                except OSError:
                    continue
