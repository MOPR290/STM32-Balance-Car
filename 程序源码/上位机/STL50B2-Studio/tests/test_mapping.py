import math
import tempfile
import unittest
import numpy as np

from autonomy import Navigation, laser
from mapstore import MapStore
from posegraph import Graph, wrap
from slam import Slam, cartesian, cartesian_with_conf, CONFIRM_OBS


def hall(x):
    """Fixed asymmetric hall with a side column. Beam angles are clockwise."""
    scan=[]
    for deg in range(0,360,2):
        a=math.radians(deg)
        u,v=math.cos(a),-math.sin(a)
        r=min((12-x if u>0 else -2-x)/(u or -1e-14),
              (4 if v>0 else -3)/(v or -1e-14))
        for cx,cy in [(2,1.2),(8,-1.7),(6,2.4)]:
            p=(cx-x)*u+cy*v
            disc=.35**2-((cx-x)*v-cy*u)**2
            if p>0 and disc>0:
                r=min(r,p-math.sqrt(disc))
        scan.append([deg,round(r*1000),150])
    return scan


class MappingTest(unittest.TestCase):
    def test_roundtrip(self):
        slam=Slam()
        for i in range(201):
            x=min(i,200-i)*.1
            self.assertTrue(slam.update(hall(x)),i)
            if i==100:
                self.assertAlmostEqual(slam.pose[0],10,delta=.2)
        self.assertGreater(slam.mid,80)
        self.assertGreaterEqual(slam.graph.loops,1)
        self.assertLess(math.hypot(*slam.pose[:2]),.12)

    def test_distributed_loop_correction(self):
        g=Graph()
        # Isolate a single verified closure, skipping place retrieval on sparse intermediate frames.
        scan=cartesian(laser((0,0,0),False))
        for i in range(81):
            x=min(i,80-i)*.4
            g.add((x+i*.002,i*.001,0),scan if i in (0,80) else scan[:36])
        self.assertEqual(g.loops,1)
        self.assertGreater(g.correction,.15)
        self.assertEqual(g.frames[0].pose,(0,0,0))
        self.assertLess(math.hypot(*g.frames[-1].pose[:2]),.01)
        self.assertLess(abs(g.frames[40].pose[0]-16),.02)

    def test_restart_unknown_then_rotated(self):
        with tempfile.TemporaryDirectory() as root:
            a=Navigation('scan')
            a.read_scan(1,laser((0,0,0),False))
            a.change('goal',[1.2,2.4])
            MapStore(root).save(a,'live')
            b,source,_=MapStore(root).read()
            self.assertEqual(source,'live')
            self.assertEqual(b.velocity,(0,0))
            self.assertFalse(b.path)
            b.read_scan(10,[[a,8000,100] for a in range(360)])
            self.assertEqual(b.status,'unlocalized')
            self.assertEqual(b.velocity,(0,0))
            actual=(.18,.08,1.72)
            b.read_scan(11,laser(actual,False))
            self.assertLess(math.dist(b.slam.pose[:2],actual[:2]),.04)
            self.assertLess(abs(wrap(b.slam.pose[2]-actual[2])),.02)
            self.assertEqual(b.status,'preview')
            self.assertTrue(b.path)
            b.change('goal',[.8,.4])
            MapStore(root).save(b,'live')
            self.assertEqual(MapStore(root).read(True)[0].goal,list(a.goal))
            self.assertEqual(MapStore(root).read()[0].goal,list(b.goal))

    def test_ambiguous_locations(self):
        g=Graph()
        scan=cartesian(laser((0,0,0),False))
        g.add((0,0,0),scan)
        g.add((3,0,0),scan)
        self.assertIsNone(g.locate(scan))


class ArtifactFilterTest(unittest.TestCase):
    def test_transient_ghost_does_not_block_free_space(self):
        s=Slam()
        self.assertTrue(s.update(hall(0)))
        r,c=s.mid-round(2/.1),s.mid-round(0/.1)
        self.assertEqual(s.grid()[r][c],'.')
        ghost=[(2.0,0.0)]
        # 单帧强回波落在已观测空地里：只累计确认值，不立即变成障碍
        s.integrate(ghost,np.array([100.]))
        self.assertEqual(s.grid()[r][c],'.')
        self.assertLess(s.confirm[r,c],CONFIRM_OBS)
        # 后续正常扫描中栅格保持空地，不出现 '?'/'#' 闪烁
        loc,conf=cartesian_with_conf(hall(0))
        for _ in range(4):
            s.integrate(loc,conf)
            self.assertEqual(s.grid()[r][c],'.')
        # 连续强回波确认后才成为障碍
        s2=Slam(); s2.update(hall(0))
        s2.integrate(ghost,np.array([100.]))
        s2.integrate(ghost,np.array([100.]))
        self.assertEqual(s2.grid()[r][c],'#')
        # 低置信度回波确认更慢，单次不会立即形成障碍
        s3=Slam(); s3.update(hall(0))
        s3.integrate(ghost,np.array([10.]))
        self.assertEqual(s3.grid()[r][c],'.')
