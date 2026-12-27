import csv
import json
import math
import random
import tempfile
import time
import unittest
from pathlib import Path

from autonomy import Navigation, laser
from calibrate import fit
from controller import dynamic_window
from duplex import MotorLink, odom_packet
from fusion import deskew
from incremental import DStarLite
from mapstore import MapStore
from planner import astar
from predictive import Tracker,mpc,pendulum
from radar import Decoder


class Advanced(unittest.TestCase):
    def test_incremental_repairs(self):
        def cost(route):
            return sum(math.dist(a,b) for a,b in zip(route,route[1:]))
        randomizer=random.Random(8787)
        d=DStarLite()
        grid=[list('.'*24) for _ in range(24)]
        for t in range(90):
            start=(t%7,0)
            for _ in range(8):
                r,c=randomizer.randrange(24),randomizer.randrange(1,23)
                grid[r][c]='.' if grid[r][c]=='#' else '#'
            route=d.solve(grid,start,(23,23))
            ref=astar(grid,start,(23,23))[0]
            self.assertEqual(bool(route),bool(ref),t)
            self.assertAlmostEqual(cost(route),cost(ref),places=6,msg=str(t))
        self.assertEqual(d.reset_count,1)
        self.assertGreater(d.repairs,80)

    def test_mpc_and_gate(self):
        n=Navigation()
        n.change('strategy',dict(planner='dstar',controller='mpc',recovery=True))
        for i in range(420):
            if i==12:
                n.change('gate',None)
            if n.status!='running':
                break
            # 倒车/原地保持等非 MPC 候选输出不含俯仰预测，按 0 处理
            self.assertLess(n.out.get('peak_pitch',0.),9)
            n.step()
        self.assertEqual(n.status,'arrived')
        self.assertGreater(n.search.repairs,0)
        self.assertLess(math.dist(n.truth[:2],n.goal),.10)
        self.assertEqual(n.velocity,(0,0))
        self.assertGreater(n.min_gap,n.margin)

    def test_frontier(self):
        n=Navigation('blind')
        n.change('explore',None)
        first=n.goal
        initial=sum(x!=0 for row in n.slam.odds for x in row)
        for _ in range(125):
            n.step()
            if n.mission.completed:
                break
        self.assertIsNotNone(first)
        self.assertGreater(n.mission.completed,0)
        self.assertNotEqual(first,n.goal)
        self.assertGreater(sum(x!=0 for row in n.slam.odds for x in row),initial)
        n.change('clear',None)
        self.assertEqual(n.velocity,(0.,0.))

    def test_recovery(self):
        n=Navigation()
        self.assertTrue(n.mission.alternate(n))
        via=n.mission.via
        self.assertIn(via,n.path)
        self.assertTrue(n.mission.alternate(n))
        self.assertNotEqual(via,n.mission.via)
        self.assertFalse(n.mission.alternate(n))

    def test_patrol_restore_tiles(self):
        n=Navigation()
        n.change('goal',[.8,0])
        n.change('append',[1,1.1])
        n.change('append',[0,0])
        n.change('strategy',dict(planner='dstar',controller='mpc',recovery=True))
        with tempfile.TemporaryDirectory() as root:
            store=MapStore(root)
            store.save(n,'sim',zone='一楼')
            self.assertEqual(store.zones(),['一楼'])
            tiles=list((store.root/'tiles').iterdir())
            self.assertTrue(tiles)
            store.save(n,'sim',zone='二楼')
            self.assertEqual(len(tiles),len(list((store.root/'tiles').iterdir())))
            restored=store.read(zone='一楼')[0]
            self.assertEqual(restored.mission.queue,n.mission.queue)
            self.assertFalse(restored.recovery)
            self.assertEqual(restored.controller,'mpc')
            self.assertGreaterEqual(restored.state()['strategy']['particles'],64)
            with self.assertRaises(ValueError):
                store.read(zone='../unsafe')
            tiles[0].write_bytes(b'broken')
            with self.assertRaises(ValueError):
                store.read()
        for _ in range(200):
            if n.status!='running':
                break
            n.step()
        self.assertEqual(n.status,'arrived')
        self.assertEqual(n.mission.completed,2)
        self.assertLess(math.hypot(*n.truth[:2]),.1)

    def test_telemetry_not_ack(self):
        m=MotorLink()
        now=time.monotonic()
        m.seq=0
        m.cycle(now,0.)
        d=Decoder(m.receive)
        frame=odom_packet(1,.1,-.4,2.5)
        self.assertEqual(frame.hex(),'4c43050100000032ec05a058')
        list(d.feed(frame[:8]))
        list(d.feed(frame[8:]))
        self.assertFalse(m.ready(now+.01))
        self.assertEqual(m.measured(now+.01),(.1,-.4,2.5))
        self.assertIsNone(m.measured(now+.24))
        list(d.feed(odom_packet(2,.2,0,0)))
        self.assertEqual(m.measured(now+.05),(.1,-.4,2.5))

    def test_telemetry_odom(self):
        import binascii, struct
        def telem(spd,yaw,pitch,flags):
            raw=struct.pack('<2sBhhhB',b'LC',6,spd,yaw,pitch,flags)
            return raw+struct.pack('<H',binascii.crc_hqx(raw,0xffff))
        m=MotorLink()
        now=time.monotonic()
        d=Decoder(m.receive)
        list(d.feed(telem(300,-450,-120,1)))       # 30rpm、左转 45°/s、俯仰 -1.2°
        v,w,p=m.measured(now+.01)
        self.assertAlmostEqual(v,30*math.pi*.065/60,places=6)
        self.assertAlmostEqual(w,math.radians(45),places=6)   # STM32 右转为正，SLAM 逆时针为正
        self.assertAlmostEqual(p,-1.2,places=6)
        self.assertIsNone(m.measured(now+.31))     # 遥测过期不用
        list(d.feed(telem(0,0,0,3)))               # 倾倒标志：不可信
        self.assertIsNone(m.measured(now+.05))

    def test_ekf_deskew(self):
        self.assertEqual(deskew([[0,1000,90]],.1,0.,600)[0][1],990)
        n=Navigation('scan')
        for i in range(20):
            n.read_scan(i,laser((.01*i,0.,.02*i),False),(.105,.205,0),.1,None)
        self.assertTrue(n.slam.fused)
        self.assertLess(math.dist(n.slam.pose,(.19,0,.38)),.04)
        n.read_scan(21,laser((.19,0,.38),False))
        self.assertFalse(n.slam.fused)

    def test_dynamic_veto(self):
        tracker=Tracker()
        for k in range(10):
            tracks=tracker.update([(1,j*.02+k*.06) for j in range(10)],.1)
        self.assertAlmostEqual(tracks[0][4],.6,delta=.03)
        field=[[5.]*161 for _ in range(161)]
        args=((0,0,0),(.35,0),[(0,0),(2,0)],field,.2,.1,(),(.65,1.65))
        for controller in (dynamic_window,mpc):
            self.assertFalse(controller(*args)['blocked'])
            self.assertTrue(controller(*args,moving=[(.18,-.6,.15,0,1.2)])['blocked'])
        self.assertLess(abs(pendulum(.08,0.,0.)[0]),.08)

    def test_calibration(self):
        with Path(__file__).with_name('calibration-example.csv').open() as f:
            report=fit(csv.DictReader(f))
        self.assertAlmostEqual(report['wheelbase_m'],.18,places=3)
        self.assertAlmostEqual(report['gyro_scale'],1.)
