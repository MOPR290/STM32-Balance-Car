import math
import unittest

from app import Sessions
from autonomy import Navigation, laser
from controller import (ACCEL, DT, DUAL_K, DUAL_VMIN, POS_KD, TURN_ACCEL,
                        dynamic_window, track)
from planner import N
from slam import Slam, advance


class Algorithms(unittest.TestCase):
    def test_motion_and_track(self):
        x,y,a=advance((0,0,0),1,1,math.pi/2)
        self.assertAlmostEqual(x,1)
        self.assertAlmostEqual(y,1)
        self.assertAlmostEqual(a,math.pi/2)
        for side in (-1,1):
            target,_,_,v,w=track((0,0,0),[(0,0),(2,side)],.2)
            self.assertGreater(v,0)
            self.assertGreater(side*w,0)
            self.assertGreater(side*target[1],0)

    def test_position_loop_damps_approach(self):
        # 用末段小信号检验 P/D 线性关系：距离与速度都取在不触发 vmax 与零速限幅的区间内
        *_, slow, _ = track((0, 0, 0), [(0, 0), (.04, 0)], 0.)
        *_, fast, _ = track((0, 0, 0), [(0, 0), (.04, 0)], .01)
        *_, stop, _ = track((0, 0, 0), [(0, 0), (.04, 0)], 5.)
        self.assertAlmostEqual(slow - fast, POS_KD * .01, places=6)
        self.assertGreater(fast, 0.)
        self.assertEqual(stop, 0.)

    def test_position_loop_no_overshoot_under_latency(self):
        # 一阶速度惯性 + 指令/测量延迟，复现实车到点超调：仅 P 会冲过目标，加 D 后停在容差内
        import collections
        import controller

        def rest(kd, vmax=1.36, goal=4.):
            saved = controller.POS_KD
            controller.POS_KD = kd
            try:
                x = v = t = 0.
                commands = collections.deque([(0., 0.)])
                history = collections.deque([(0., 0., 0.)])
                clock = 0.
                stopped = None
                while clock < 12.:
                    if stopped is None and clock + 1e-9 >= t:
                        cutoff = max(0., clock - .12)
                        measure = next(s for s in reversed(history) if s[0] <= cutoff + 1e-9)
                        if goal - measure[1] <= .08:
                            stopped = clock
                            reference = 0.
                        else:
                            reference = track((measure[1], 0., 0.), [(0., 0.), (goal, 0.)],
                                              measure[2], (vmax, 1.))[3]
                        commands.append((clock + .10, reference))
                        t += .10
                    target = commands[0][1]
                    while len(commands) > 1 and commands[1][0] <= clock:
                        commands.popleft()
                        target = commands[0][1]
                    v += (target - v) * min(1., .05 / .18)
                    x += v * .05
                    clock += .05
                    history.append((clock, x, v))
                    if stopped is not None and clock > stopped + .15 and v < .005:
                        break
                return x - goal
            finally:
                controller.POS_KD = saved

        self.assertGreater(rest(0.), .08)
        self.assertLess(abs(rest(POS_KD)), .08)

    def test_dual_vector_lateral_correction(self):
        # 车在轨迹左侧（d>0）应向右回正（w<0），右侧则相反，两侧对称
        _, a_left, error, _, w_left = track((.5, .15, 0.), [(0., 0.), (2., 0.)], .3)
        _, _, _, _, w_right = track((.5, -.15, 0.), [(0., 0.), (2., 0.)], .3)
        self.assertAlmostEqual(error, .15, places=6)
        self.assertLess(w_left, 0.)
        self.assertGreater(w_right, 0.)
        self.assertAlmostEqual(w_left, -w_right, places=6)
        # 偏差越大修正越强；速度越高修正角越小；低速用 V_min 保护，不会无限放大
        _, a_near, _, _, _ = track((.5, .05, 0.), [(0., 0.), (2., 0.)], .3)
        _, a_far, _, _, _ = track((.5, .25, 0.), [(0., 0.), (2., 0.)], .3)
        _, a_fast, _, _, _ = track((.5, .15, 0.), [(0., 0.), (2., 0.)], .8)
        self.assertLess(abs(a_near), abs(a_far))
        self.assertLess(abs(a_fast), abs(a_left))
        _, a_zero, _, _, _ = track((.5, .15, 0.), [(0., 0.), (2., 0.)], 0.)
        self.assertAlmostEqual(a_zero, -math.atan2(DUAL_K * .15, DUAL_VMIN), places=6)
        self.assertLess(abs(a_zero), math.pi / 2)
        # 车头已经对准期望航向时，航向误差为零（减去的是相对车体的误差）
        _, _, _, _, w_aligned = track((.5, .15, a_left), [(0., 0.), (2., 0.)], .3)
        self.assertAlmostEqual(w_aligned, 0., places=6)

    def test_dual_vector_curvature_feedforward(self):
        # 拐角进入前视距离后，左弯期望航向提前左偏，右弯提前右偏；直线无前馈
        straight = track((1.7, 0., 0.), [(0., 0.), (2., 0.), (4., 0.)], .4)
        left = track((1.7, 0., 0.), [(0., 0.), (2., 0.), (2., 2.)], .4)
        right = track((1.7, 0., 0.), [(0., 0.), (2., 0.), (2., -2.)], .4)
        self.assertAlmostEqual(straight[1], 0., places=6)
        self.assertGreater(left[1], 0.)
        self.assertLess(right[1], 0.)
        self.assertAlmostEqual(left[1], -right[1], places=6)
        # 弯道限速仍然生效：曲率越大参考速度越低
        self.assertLess(left[3], straight[3])
        # 远离拐角（拐角未进入前视距离）时不提前前馈，避免长直道切弯
        far = track((1.0, 0., 0.), [(0., 0.), (2., 0.), (2., 2.)], .4)
        self.assertAlmostEqual(far[1], 0., places=6)

    def test_window_rejects_unsafe_rollout(self):
        field=[[5.]*N for _ in range(N)]
        args=((0,0,0),(.46,0),[(0,0),(4,0)],field,.2,.1)
        clear=dynamic_window(*args)
        self.assertGreater(clear['v'],.46)
        self.assertLessEqual(clear['v']-.46,ACCEL*DT+1e-10)
        self.assertLessEqual(abs(clear['w']),TURN_ACCEL*DT)
        danger=dynamic_window(*args,nearby=[(.54,0)])
        self.assertTrue(danger['blocked'])
        self.assertEqual((danger['v'],danger['w']),(0,0))

    def test_laser_only_tracking(self):
        tracker=Slam()
        for i in range(12):
            true=(i*.042,i*.017,i*.014)
            self.assertTrue(tracker.update(laser(true,False)))
        self.assertLess(math.dist(true[:2],tracker.pose[:2]),.04)
        self.assertLess(abs(true[2]-tracker.pose[2]),.025)
        before=tracker.grid()
        self.assertFalse(tracker.update([]))
        self.assertEqual(tracker.grid(),before)
        self.assertFalse(tracker.update([(i,500,40) for i in range(360)]))
        self.assertEqual(tracker.grid(),before)

    def test_session_isolation_and_stale(self):
        sessions=Sessions()
        a=sessions.handle(dict(action='new',mode='scan'))['session']
        b=sessions.handle(dict(action='new',mode='scan'))['session']
        first=sessions.handle(dict(action='scan',session=a,index=1,points=laser((0,0,0),False)))
        self.assertEqual(first['frames'],1)
        self.assertEqual(sessions.items[b].slam.count,0)
        moving=sessions.handle(dict(action='goal',session=a,value=[1,0]))
        self.assertEqual(moving['status'],'preview')
        self.assertGreater(moving['velocity'][0],0)
        stopped=sessions.handle(dict(action='stale',session=a))
        self.assertEqual(stopped['velocity'],(0,0))
        self.assertFalse(stopped['path'])
        self.assertEqual(sessions.handle(dict(action='goal',session=a,value=[1,0]))['velocity'],(0,0))

    def test_stream_gap_does_not_force_relocalization(self):
        """STM32/串口短暂断开只应停止输出，恢复扫描后沿用原地图与位姿继续匹配。"""
        from types import SimpleNamespace
        class Link:
            error='等待 B 板串口网关'
            scans=[]
            last=0.
            def state(self, after):
                return dict(error=self.error, scans=list(self.scans))
        link=Link()
        sessions=Sessions(SimpleNamespace(live=link))
        nav=Navigation('scan')
        nav.source='live'
        nav.read_scan(1,laser((0,0,0),False))
        nav.stamp=1.
        nav.change('goal',[.5,0])
        self.assertTrue(nav.slam.graph.frames)
        sessions.sense('s',nav,link)
        self.assertEqual(nav.slam.status,'stale')
        self.assertFalse(nav.slam.recover)       # 不因短时断流置重定位标记
        self.assertTrue(nav.slam.graph.frames)   # 地图与关键帧保留
        link.error=''
        link.scans=[dict(index=2,points=laser((0,0,0),False),timestamp=2.)]
        sessions.sense('s',nav,link)
        self.assertEqual(nav.slam.status,'tracking')
        self.assertNotIn(nav.status,('unlocalized','stale'))
        self.assertFalse(nav.slam.recover)
        self.assertLess(math.dist(nav.slam.pose[:2],(0,0)),.02)


class EndToEnd(unittest.TestCase):
    def test_waypoints_chain_into_single_trajectory(self):
        nav=Navigation('sim')
        points=[[0.8,0.0],[1.5,0.5],[1.0,1.5]]
        nav.change('goal',points[0])
        for point in points[1:]:
            nav.change('append',point)
        marks=nav._active_marks()
        self.assertEqual([m[0] for m in marks],points)
        for point in points:
            self.assertTrue(any(abs(p[0]-point[0])<1e-6 and abs(p[1]-point[1])<1e-6 for p in nav.path))
        plans=nav.plans
        path=nav.path
        passed=0
        for _ in range(420):
            if nav.status!='running':
                break
            nav.step()
            if nav.mission.completed>passed:
                passed=nav.mission.completed
                # 通过途经点只切换任务标记，不重建轨迹、不重新规划、不把速度清零
                self.assertIs(nav.path,path)
                self.assertGreater(nav.velocity[0],.05)
        self.assertEqual(nav.status,'arrived')
        self.assertEqual(nav.mission.completed,2)
        self.assertEqual(passed,2)
        # 初始轨迹已串联全部途经点（见上方断言）；途中若因空间不足主动避让，允许额外重规划
        self.assertGreaterEqual(nav.plans,plans)
        self.assertLess(math.dist(nav.truth[:2],points[-1]),.10)

    def drive(self,mode='sim',event=None):
        nav=Navigation(mode)
        goal=nav.goal[:]
        if event=='box':
            nav.change('box',[1.3,-1.2])
            self.assertTrue(nav.new_hits)
        for i in range(420):
            if i==12 and event=='gate':
                nav.change('gate',None)
                self.assertGreaterEqual(nav.plans,2)
            if nav.status!='running':
                break
            nav.step()
        self.assertEqual(nav.status,'arrived')
        self.assertEqual(nav.goal,goal)
        self.assertEqual(nav.velocity,(0,0))
        self.assertLess(math.dist(nav.truth[:2],goal),.12)   # 10cm 到达容差 + 定位误差
        self.assertGreater(nav.min_gap,nav.margin)
        self.assertLess(math.dist(nav.slam.pose[:2],nav.truth[:2]),.04)
        print(f'{event or mode}: {nav.ticks} ticks, goal error {math.dist(nav.truth[:2],goal):.3f} m, min gap {nav.min_gap:.3f} m')

    def test_without_prior_or_odometry(self):
        self.drive('blind')

    def test_default(self):
        self.drive()

    def test_gate_during_motion(self):
        self.drive(event='gate')

    def test_new_obstacle(self):
        self.drive(event='box')
