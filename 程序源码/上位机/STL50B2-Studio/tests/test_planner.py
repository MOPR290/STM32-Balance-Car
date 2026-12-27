import math
import random
import unittest

from import_sample import SAMPLE
from planner import (MID, OPEN, OBS, UNKNOWN, STEP, astar, cell, crossed, demo_pair,
                     distances, inflate, metres, plan, scan_grid)
from radar import Recording


class PlannerTests(unittest.TestCase):
    def assert_valid(self, result):
        self.assertTrue(result['path'], result['message'])
        self.assertEqual(result['path'][0], result['start'])
        self.assertEqual(result['path'][-1], result['goal'])
        for a,b in zip(result['path'],result['path'][1:]):
            for r,c in crossed(cell(a),cell(b)):
                self.assertEqual(result['grid'][r][c], OPEN)

    def test_closed_gate_changes_route(self):
        args = dict(source='example', goal=[5.7,-5.7])
        opened = plan(args)
        closed = plan(dict(args,closed=True))
        self.assert_valid(opened)
        self.assert_valid(closed)
        self.assertGreater(closed['length'], opened['length']+4)
        self.assertTrue(any(closed['grid'][r][c] != OPEN
                            for a,b in zip(opened['path'],opened['path'][1:])
                            for r,c in crossed(cell(a),cell(b))))

    def test_diagonal_and_supercover(self):
        self.assertEqual(astar(['.#','#.'],(0,0),(1,1))[0], [])
        self.assertEqual(set(crossed((0,0),(1,1))), {(0,0),(0,1),(1,0),(1,1)})
        for a in range(8):
            for b in range(8):
                self.assertEqual(set(crossed((0,0),(a,b))),set(crossed((a,b),(0,0))))
        route,_ = astar(['.'*10]*10,(1,1),(4,7))
        self.assertAlmostEqual(sum(math.dist(a,b) for a,b in zip(route,route[1:])),3*math.sqrt(2)+3)

    def test_inflation_closes_narrow_corridor(self):
        raw = [list('.'*25) for _ in range(25)]
        for row in raw:
            row[8] = row[16] = OBS
        grid = [row[:] for row in raw]
        inflate(grid,.15)
        self.assertEqual(grid[12][12], OPEN)
        inflate(raw,.45)
        self.assertNotEqual(raw[12][12], OPEN)

    def test_distance_transform_matches_brute_force(self):
        rng = random.Random(42)
        grid = [[rng.choice('.......?#') for _ in range(18)] for _ in range(18)]
        obstacles = [(r,c) for r,row in enumerate(grid) for c,v in enumerate(row) if v != OPEN]
        dist = distances(grid)
        for r,row in enumerate(dist):
            for c,d in enumerate(row):
                closest = min(math.dist((r,c),p) for p in obstacles)
                self.assertAlmostEqual(d, STEP*min(closest,r+1,c+1,18-r,18-c))

    def test_scan_coordinates_and_occlusion(self):
        points = [[a,3000,70] for a in range(360) if not 75<a<105]
        points.append([0,2000,1])
        grid = scan_grid(points)
        self.assertEqual(grid[MID-20][MID], OBS)
        self.assertEqual(grid[MID-23][MID], UNKNOWN)
        self.assertEqual(grid[MID][MID+10], UNKNOWN)
        self.assertEqual(grid[MID][MID-10], OPEN)
        self.assertEqual(metres(cell([1.5,-1])), [1.5,-1])
        # The blind wedge reaches the origin. Use a start inside known free space.
        self.assertFalse(plan(dict(source='scan',points=points,goal=[1,0]))['path'])
        self.assert_valid(plan(dict(source='scan',points=points,start=[1,1],goal=[1,0])))
        self.assertFalse(plan(dict(source='scan',points=points,start=[1,1],goal=[0,-1]))['path'])

    def test_dynamic_obstacle_cancels(self):
        args = dict(source='scan',points=[[a,4000,100] for a in range(360)],goal=[2,0])
        self.assert_valid(plan(args))
        args['points'].append([0,2000,100])
        self.assertFalse(plan(args)['path'])
        self.assertFalse(plan(dict(source='scan',points=[],auto=True))['path'])

    def test_bad_goals(self):
        self.assertFalse(plan(dict(source='example',goal=[5.9,0]))['path'])
        self.assertEqual(plan(dict(source='example',goal=[0,0]))['path'],[[0,0]])
        with self.assertRaises(ValueError):
            plan(dict(source='example',goal=[9,1]))
        self.assertIsNone(demo_pair(['##','#.']))

    @unittest.skipUnless(SAMPLE.exists(), 'Private sample not included')
    def test_archived_data(self):
        rec = Recording(SAMPLE.read_bytes(), 'live60')
        args = dict(source='scan',points=rec.sweeps[0].as_dict()['points'])
        self.assertFalse(plan(dict(args,goal=[1,1]))['path'])
        self.assert_valid(plan(dict(args,auto=True)))
