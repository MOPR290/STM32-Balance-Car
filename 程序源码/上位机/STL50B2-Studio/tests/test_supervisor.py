import math
import unittest

from autonomy import Navigation
from controller import reverse_target
from mission import Mission
from nav_ai import ACTIONS, ALLOWED, FEATURES, MODEL_PATH, Supervisor, heuristic, vector
from planner import OBS, OPEN, cell, inflate


class SupervisorModel(unittest.TestCase):
    def test_model_loaded_and_bounded(self):
        ai = Supervisor()
        self.assertEqual(ai.model, 'mlp', '缺少本地模型权重 models/nav_supervisor.json')
        self.assertTrue(MODEL_PATH.exists())
        self.assertIn('mlp', ai.describe())
        self.assertEqual(len(FEATURES), 22)
        self.assertEqual(len(vector({})), len(FEATURES))
        ai.enabled = True
        decision = ai.decide({'reason': 'blocked'})
        self.assertIn(decision['action'], ACTIONS)
        self.assertGreaterEqual(decision['confidence'], 0.)
        self.assertLessEqual(decision['confidence'], 1.)
        self.assertIn(decision['source'], ('model', 'rule'))

    def test_reason_masks_impossible_actions(self):
        ai = Supervisor()
        for reason, allowed in ALLOWED.items():
            for _ in range(12):
                view = {'reason': reason, 'front_clear': .2, 'left_clear': .6,
                        'right_clear': .1, 'clearance': .3, 'dynamic': 0}
                self.assertIn(ai.decide(view)['action'], allowed)
        self.assertEqual(heuristic({'reason': 'blocked', 'dynamic': 1}), 'wait')
        self.assertEqual(heuristic({'reason': 'unreachable', 'local_buffer': .2}), 'relax')
        self.assertEqual(heuristic({'reason': 'start', 'local_buffer': .1}), 'relax')
        self.assertEqual(heuristic({'reason': 'start', 'front_clear': .1, 'rear_clear': .5}), 'reverse')
        self.assertEqual(heuristic({'reason': 'blocked', 'dynamic': 0, 'front_clear': .1,
                                    'rear_clear': .6, 'left_clear': .2, 'right_clear': .1}), 'reverse')
        self.assertIn('reverse', ALLOWED['start'])

    def test_rule_fallback_without_weights(self):
        ai = Supervisor(path=MODEL_PATH.with_name('__missing_model__.json'))
        self.assertEqual(ai.model, 'rule')
        decision = ai.decide({'reason': 'blocked', 'dynamic': 0, 'front_clear': .1,
                              'left_clear': .5, 'right_clear': .2, 'clearance': .5})
        self.assertEqual(decision['action'], 'via_left')
        self.assertEqual(decision['source'], 'rule')


class Recovery(unittest.TestCase):
    def test_reverse_target_prefers_open_space_behind(self):
        n = 161
        grid = [[OBS] * n for _ in range(n)]
        for r in range(5, n - 5):
            for c in range(5, n - 5):
                grid[r][c] = OPEN
        for c in range(70, 91):
            grid[78][c] = OBS          # 车前方 0.2 m 一堵墙
        found = reverse_target((0., 0., 0.), grid, inflate(grid, .15), 80, .15, 0.)
        self.assertIsNotNone(found)
        target, out = found
        self.assertLess(target[0], -.15)
        self.assertLess(out['v'], 0.)
        self.assertFalse(out['blocked'])
        boxed = [[OBS] * n for _ in range(n)]
        for r in range(5, n - 5):
            for c in range(5, n - 5):
                boxed[r][c] = OPEN
        for r in range(76, 85):
            for c in range(76, 85):
                if max(abs(r - 80), abs(c - 80)) == 4:
                    boxed[r][c] = OBS
        self.assertIsNone(reverse_target((0., 0., 0.), boxed, inflate(boxed, .15), 80, .15, 0.))

    def test_stranded_start_reverses_out_and_arrives(self):
        nav = Navigation('sim')
        mid = nav.slam.mid
        r, c = cell((0, 0), mid)
        grid = [row[:] for row in nav._base_grid]
        grid[r][c] = OBS          # 车体所在格被标成障碍，放宽余量也无法解决
        nav.build(grid)
        nav.goal = [1.8, 0.0]
        nav.mission = Mission()
        nav.path = []
        nav.control()
        self.assertEqual(nav.status, 'running')
        self.assertTrue(any(h['ok'] and h['action'] == 'reverse' for h in nav.ai.history))
        self.assertLessEqual(nav.velocity[0], 0.)
        for _ in range(200):
            if nav.status != 'running':
                break
            nav.step()
        self.assertEqual(nav.status, 'arrived')
        self.assertLess(math.dist(nav.truth[:2], nav.goal), .10)
        self.assertGreater(nav.min_gap, 0.)

    def test_narrow_gap_uses_relax_when_margin_blocks(self):
        nav = Navigation('sim', radius=.15, margin=.25)
        mid = nav.slam.mid
        n = 2 * mid + 1
        grid = [[OBS] * n for _ in range(n)]
        for r in range(5, n - 5):
            for c in range(5, n - 5):
                grid[r][c] = OPEN
        wall, gap = mid - 6, mid + 9
        for c in range(5, n - 5):
            if c not in (gap - 1, gap, gap + 1):
                grid[wall][c] = OBS
        nav.build(grid)
        nav.goal = [2.0, -0.9]
        nav.mission = Mission()
        nav.path = []
        nav.control()
        self.assertEqual(nav.status, 'running')
        self.assertTrue(nav.state()['strategy']['relaxed'])
        self.assertTrue(nav.path)
        self.assertTrue(any(h['ok'] and h['action'] == 'relax' for h in nav.ai.history))

    def test_goal_covered_moves_to_nearby_cell(self):
        nav = Navigation('sim')
        mid = nav.slam.mid
        goal = [1.0, 0.0]
        r, c = cell(goal, mid)
        grid = [row[:] for row in nav._base_grid]
        grid[r][c] = OBS
        nav.build(grid)
        nav.goal = goal
        nav.mission = Mission()
        nav.path = []
        nav.control()
        self.assertEqual(nav.status, 'running')
        self.assertEqual(nav.ai.alt_goal, goal)
        self.assertNotEqual(nav.goal, goal)
        self.assertTrue(nav.path)
        self.assertEqual(nav.ai.last['action'], 'replan')

    def test_unreachable_goal_falls_back_to_reachable_cell(self):
        nav = Navigation('sim')
        mid = nav.slam.mid
        r, c = cell([1.5, 1.5], mid)
        grid = [row[:] for row in nav._base_grid]
        for dr in range(-1, 2):
            for dc in range(-1, 2):
                if dr or dc:
                    grid[r + dr][c + dc] = OBS
        nav.build(grid)
        nav.goal = [1.5, 1.5]
        nav.mission = Mission()
        nav.path = []
        nav.control()
        self.assertEqual(nav.status, 'running')
        self.assertEqual(nav.ai.alt_goal, [1.5, 1.5])
        self.assertLess(math.dist(nav.goal, [1.5, 1.5]), .35)

    def test_unreachable_goal_skips_to_next_queue_target(self):
        nav = Navigation('sim')
        mid = nav.slam.mid
        r, c = cell((0, 0), mid)
        grid = [row[:] for row in nav._base_grid]
        for i in range(r - 4, r + 5):
            for j in range(c - 4, c + 5):
                if max(abs(i - r), abs(j - c)) == 4:
                    grid[i][j] = OBS
        nav.build(grid)
        nav.goal = [2.0, 0.0]
        nav.mission = Mission()
        nav.mission.queue = [[0.2, 0.0]]
        nav.path = []
        nav.control()
        self.assertEqual(nav.status, 'running')
        self.assertEqual(nav.goal, [0.2, 0.0])
        self.assertEqual(nav.ai.aborted, 1)
        self.assertGreater(nav.velocity[0], 0.)

    def test_dynamic_obstacle_waits_then_resumes(self):
        nav = Navigation('sim')
        nav.moving = [(0.25, 0.0, 0.15, -0.4, 0.0)]
        nav.control()
        self.assertEqual(nav.status, 'running')
        self.assertEqual(nav.velocity, (0., 0.))
        self.assertEqual(nav.ai.last['action'], 'wait')
        nav.moving = []
        zero = 0
        for _ in range(20):
            nav.control()
            if nav.velocity == (0., 0.):
                zero += 1
            else:
                break
        self.assertGreater(zero, 0)
        self.assertGreater(nav.velocity[0], 0.)

    def test_margin_passage_ai_recovers_and_arrives(self):
        stopped = Navigation('sim', radius=.15, margin=.35)
        stopped.change('strategy', dict(planner='astar', controller='dwa', recovery=False, ai=False))
        for _ in range(120):
            if stopped.status != 'running':
                break
            stopped.step()
        self.assertNotEqual(stopped.status, 'arrived')
        self.assertEqual(stopped.ai.attempts, 0)

        nav = Navigation('sim', radius=.15, margin=.35)
        for _ in range(420):
            if nav.status != 'running':
                break
            nav.step()
        self.assertEqual(nav.status, 'arrived')
        self.assertLess(math.dist(nav.truth[:2], nav.goal), .10)
        self.assertGreater(nav.min_gap, 0.)
        # 双向量循迹贴合轨迹后，该场景可能无需恢复动作直接通过；若触发过恢复，不允许留下失败记录
        self.assertFalse(any(not h['ok'] for h in nav.ai.history))

    def test_tight_guard_proactively_seeks_open_space(self):
        """接近障碍、前方吃紧而侧方空旷时，未等 blocked/stalled 就主动绕向空地。"""
        from autonomy import TIGHT_SLOW
        n = 161
        grid = [[OBS] * n for _ in range(n)]
        for r in range(5, n - 5):
            for c in range(5, n - 5):
                grid[r][c] = OPEN
        for c in range(4, 12):
            grid[80 - c][80] = OBS     # 车前方 0.4~1.1m 一堵墙（cell 第一维为 x），左侧开阔
        nav = Navigation('sim', radius=.15)
        nav.observe([], []) if False else None
        nav.grid = [row[:] for row in grid]
        nav.field = inflate(nav.grid, nav.radius)
        nav.slam.pose = (0., 0., 0.)
        nav.goal = [1.5, 1.5]
        nav.velocity = (0.02, 0.)
        nav.feedback = (0.02, 0.)
        nav._tight_slow = 0
        for _ in range(TIGHT_SLOW - 1):
            self.assertFalse(nav._tight_guard())
        self.assertTrue(nav._tight_guard())
        self.assertEqual(nav.ai.last['reason'], 'tight')
        self.assertIn(nav.ai.last['action'], ALLOWED['tight'])
        self.assertNotEqual(nav.status, 'blocked')

    def test_tight_guard_ignores_open_corridor(self):
        """前方通畅时不得误触发主动避让。"""
        from autonomy import TIGHT_SLOW
        n = 161
        grid = [[OBS] * n for _ in range(n)]
        for r in range(5, n - 5):
            for c in range(5, n - 5):
                grid[r][c] = OPEN
        nav = Navigation('sim', radius=.15)
        nav.grid = [row[:] for row in grid]
        nav.field = inflate(nav.grid, nav.radius)
        nav.slam.pose = (0., 0., 0.)
        nav.goal = [1.5, 0.]
        nav.velocity = (0.02, 0.)
        nav.feedback = (0.02, 0.)
        for _ in range(TIGHT_SLOW + 3):
            self.assertFalse(nav._tight_guard())

    def test_zero_speed_sway_does_not_report_blocked(self):
        """零速前后摆动让起点净距在安全余量边缘来回穿越，不应反复判成 blocked。"""
        from controller import dynamic_window
        from predictive import mpc
        from planner import N
        field = [[0.12] * N for _ in range(N)]   # 车体贴着障碍：净距略低于 margin
        path = [[0., 0.], [1., 0.]]
        base = ((0., 0.), path, field, .15, .10, (), (.65, 3.49))
        for swerve in (0., .02, -.02):
            pose = (swerve, 0., 0.)
            self.assertFalse(dynamic_window(pose, *base)['blocked'])
            self.assertFalse(mpc(pose, *base)['blocked'])
        # 真逼近的运动障碍仍必须否决，不能靠原地保持掩盖
        self.assertTrue(mpc((0., 0., 0.), *base, moving=[(.18, -.6, .15, 0, 1.2)])['blocked'])

    def test_blocked_is_debounced_before_stopping(self):
        """静态受阻需连续若干拍才判定，单拍抖动只保持停车。"""
        from autonomy import BLOCKED_HOLD
        nav = Navigation('sim')
        nav.change('strategy', dict(planner='astar', controller='dwa', recovery=False, ai=False))
        nav.compute = lambda pose=None: dict(v=0., w=0., reference=[0., 0.], target=[0., 0.],
                                            error=0., candidates=0, accepted=0,
                                            prediction=[], blocked=True)
        self.assertGreaterEqual(BLOCKED_HOLD, 2)
        for _ in range(BLOCKED_HOLD - 1):
            nav.control()
            self.assertNotEqual(nav.status, 'blocked')
            self.assertEqual(nav.velocity, (0., 0.))
        nav.control()
        self.assertEqual(nav.status, 'blocked')

    def test_tight_guard_chooses_open_space_target_and_resumes(self):
        """空间不足时选出的脱困目标必须落在开阔空地，到达后清空临时路径回到原目标。"""
        from autonomy import TIGHT_SLOW
        from escape import ESC_TARGET_GAP, choose_target
        n = 161
        grid = [[OBS] * n for _ in range(n)]
        for r in range(5, n - 5):
            for c in range(5, n - 5):
                grid[r][c] = OPEN
        for c in range(4, 12):
            grid[80 - c][80] = OBS
        nav = Navigation('sim', radius=.15)
        nav.grid = [row[:] for row in grid]
        nav.field = inflate(nav.grid, nav.radius)
        nav.slam.pose = (0., 0., 0.)
        nav.goal = [1.5, 1.5]
        nav.velocity = (0.02, 0.)
        nav.feedback = (0.02, 0.)
        pick = choose_target(nav.field, nav.grid, nav.slam.pose, nav.radius)
        self.assertIsNotNone(pick)
        self.assertGreaterEqual(pick['gap'], ESC_TARGET_GAP)
        self.assertGreater(pick['room_gain'], 0.)
        self.assertGreaterEqual(pick['cost'], .35)
        nav._tight_slow = 0
        for _ in range(TIGHT_SLOW - 1):
            self.assertFalse(nav._tight_guard())
        self.assertTrue(nav._tight_guard())
        self.assertEqual(nav.ai.last['reason'], 'tight')
        self.assertEqual(nav.ai.last['action'], 'escape')
        run = nav._escape_run
        self.assertIsNotNone(run)
        self.assertGreaterEqual(len(nav.path), 2)
        self.assertEqual(run['target'], [round(x, 2) for x in run['target']])
        # 到达空地：解除脱困任务并清空路径，下一拍回到原目标重新规划
        nav.slam.pose = (run['target'][0], run['target'][1], 0.)
        self.assertFalse(nav._escape_control())
        self.assertIsNone(nav._escape_run)
        self.assertEqual(nav.path, [])

    def test_escape_target_avoids_recent_failed_position(self):
        """最近触发过空间不足/脱困失败的位置应被记忆回避，避免来回折返。"""
        from escape import choose_target
        n = 161
        grid = [[OBS] * n for _ in range(n)]
        for r in range(5, n - 5):
            for c in range(5, n - 5):
                grid[r][c] = OPEN
        field = inflate(grid, .15)
        pose = (0., 0., 0.)
        first = choose_target(field, grid, pose, .15)
        self.assertIsNotNone(first)
        avoid = [(first['target'][0], first['target'][1], 5.)]
        second = choose_target(field, grid, pose, .15, avoid=avoid)
        self.assertIsNotNone(second)
        self.assertNotEqual(second['target'], first['target'])
        self.assertGreater(math.dist(second['target'], first['target']), .25)

    def test_escape_requires_wide_space_not_open_corridor(self):
        """四周开阔时即使缓慢行驶也不得判定为空间不足，避免误触发主动脱困。"""
        from escape import TIGHT_AHEAD, assess
        n = 161
        grid = [[OBS] * n for _ in range(n)]
        for r in range(5, n - 5):
            for c in range(5, n - 5):
                grid[r][c] = OPEN
        field = inflate(grid, .15)
        space = assess(field, (0., 0., 0.), .15)
        self.assertFalse(space['tight'])
        self.assertGreater(space['front'], TIGHT_AHEAD)
        self.assertGreater(space['room'], .8)
