import shutil
import subprocess
import tempfile
import time
import unittest
from pathlib import Path

from autonomy import Navigation
from duplex import Board, MotorLink, MAX_V, MAX_W, RPM_TO_MS, axes, packet
from radar import Decoder
from virtual_board import VirtualBoard, sweep


class DuplexTest(unittest.TestCase):
    def test_fragmented_stream(self):
        self.assertEqual(packet(1,42,-30).hex(),'4c4301010000002ae200a5ce')
        frames=list(sweep((0,0,0),0))
        replies=[]
        decoder=Decoder(lambda *r:replies.append(r))
        bad=bytearray(packet(3,0,0,2))
        bad[11]^=1
        data=b''.join(frames[:9])+bad+packet(1,42,-30,3)+b''.join(frames[9:])
        got=[f for b in data for f in decoder.feed(bytes([b]))]
        self.assertEqual(len(got),30)
        self.assertEqual(replies,[(3,1,42,-30)])
        self.assertEqual(axes(MAX_V,MAX_W),(100,-100))
        self.assertEqual(axes(100*RPM_TO_MS,0),(25,0))

    def armed(self):
        m=MotorLink()
        m.cycle(0,0)
        m.reply(2,m.seq,0,0,.01)
        m.reply(3,m.seq,1,0,.02)
        with self.assertRaises(ValueError):
            m.arm('tab',.03)
        m.reply(3,m.seq,0,0,.04)
        lease=m.arm('tab',.05)
        with self.assertRaises(ValueError):
            m.request_motion('other',lease,'F',.055)
        m.request_motion('tab',lease,'F',.06)
        m.cycle(.1,0)
        self.assertGreater(m.actual[0],0)
        return m

    def test_expiry(self):
        m=self.armed()
        m.cycle(.2,0)
        m.cycle(.25,0)
        self.assertIsNone(m.owner)
        self.assertEqual(m.actual,(0,0))
        m=self.armed()
        m.cycle(.2,.33)
        self.assertIsNone(m.owner)
        m=self.armed()
        m.reply(4,m.seq,0,0,.11)
        m.cycle(.12,0)
        self.assertEqual(m.actual,(0,0))
        self.assertIsNone(m.owner)

    def test_virtual_serial(self):
        board=Board(0,True)
        try:
            emu=VirtualBoard(board)
            deadline=time.monotonic()+3
            while time.monotonic()<deadline and (not board.count or not board.info('t')['ready']):
                time.sleep(.025)
            self.assertTrue(board.count)
            self.assertEqual(emu.velocity,(0,0))
            nav=Navigation('scan')
            nav.source='file'
            req=dict(command='arm',pin=board.pin)
            with self.assertRaises(ValueError):
                board.issue('t',nav,req)
            nav.source='live'
            lease=board.issue('t',nav,req)
            with self.assertRaises(ValueError):
                board.issue('t',nav,dict(command='auto',**lease))
            self.assertFalse(board.info('t')['armed'])
        finally:
            board.stop.set()
            board.thread.join(1)

    def test_bt_reply_loss_tolerated_while_map_alive(self):
        # 蓝牙回执中断但地图/定位仍在：不停止，允许继续下发导航指令
        m=MotorLink(); m.via_bt=True
        m.cycle(0,0)
        with self.assertRaises(ValueError):
            m.arm('tab',.05)            # 无回执且无地图：不能启用
        m.map_ok=True
        lease=m.arm('tab',.05)          # 地图仍在：无新鲜回执也可启用
        m.valid_before=99.
        t=.06
        for _ in range(8):
            m.request_motion('tab',lease,'auto',t,velocity=(.2,0.))
            m.cycle(t,0)
            t+=.1
        self.assertEqual(m.owner,'tab')
        self.assertGreater(m.actual[0],0)
        self.assertEqual(m.reason,'')
        m.map_ok=False                  # 地图也失效：立即停止
        with self.assertRaises(ValueError):
            m.request_motion('tab',lease,'auto',t,velocity=(.2,0.))
        m.cycle(t,0)
        self.assertIsNone(m.owner)
        self.assertEqual(m.actual,(0,0))

    def test_server_holds_auto_in_background(self):
        # 网页切到后台：前端心跳停了，服务端续期仍维持自主移动；定位失效则立即停止
        board=Board(0,True)
        try:
            emu=VirtualBoard(board)
            deadline=time.monotonic()+3
            while time.monotonic()<deadline and (not board.count or not board.info('t')['ready']):
                time.sleep(.025)
            nav=Navigation('scan'); nav.source='live'
            nav.status='preview'; nav.slam.status='tracking'; nav.slam.graph.frames.append(None)
            nav.sensed=time.monotonic(); nav.last_index=board.count; nav.velocity=(.2,0.)
            lease=board.issue('t',nav,dict(command='arm',pin=board.pin))['lease']
            board.issue('t',nav,dict(command='auto',lease=lease))
            self.assertTrue(board.info('t')['armed'])
            end=time.monotonic()+.75
            while time.monotonic()<end:        # 模拟后台：无前端请求，只有服务端续期
                nav.sensed=time.monotonic(); nav.last_index=board.count
                board.hold_auto('t',nav)
                time.sleep(.1)
            info=board.info('t')
            self.assertTrue(info['armed'])
            self.assertEqual(info['mode'],'auto')
            nav.status='lost'                  # 定位失效：保持原规则立即停止
            board.hold_auto('t',nav)
            self.assertFalse(board.info('t')['armed'])
            time.sleep(.25)
            self.assertEqual(board.info('t')['axes'],(0,0))
        finally:
            board.stop.set()
            board.thread.join(1)

    def test_board_tracks_map_alive(self):
        nav=Navigation('scan'); nav.source='live'
        self.assertFalse(Board._map_alive(nav))
        nav.slam.status='tracking'; nav.slam.graph.frames.append(None)
        self.assertTrue(Board._map_alive(nav))
        nav.slam.recover=True
        self.assertFalse(Board._map_alive(nav))
        nav.slam.recover=False; nav.source='file'
        self.assertFalse(Board._map_alive(nav))

    @unittest.skipUnless(shutil.which('cc'),'C compiler optional')
    def test_mcu(self):
        with tempfile.TemporaryDirectory() as d:
            exe=Path(d)/'lc-test'
            subprocess.run(['cc','-std=c11','-Wall','-Werror',str(Path(__file__).with_name('lc_test.c')),'-o',str(exe)],check=True)
            subprocess.run([str(exe)],check=True)
