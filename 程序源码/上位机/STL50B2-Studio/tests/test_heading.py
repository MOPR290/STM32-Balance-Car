import math
import time
import unittest

from autonomy import Navigation
from controller import DT, TURN_ACCEL, dynamic_window
from duplex import Board, MotorLink
from heading import HeadingPD, wrap
from planner import N


class HeadingPDTest(unittest.TestCase):
    def test_error_sign_and_wrap(self):
        pd = HeadingPD(kp=2.0, kd=0.2, limit=1.0)
        self.assertGreater(pd.update(0.3, 0.1, .1), 0)
        self.assertAlmostEqual(pd.error, 0.2)
        # 目标 -170°、实际 +170°：误差应折算为 +20°，输出正角速度（逆时针）
        pd.reset()
        w = pd.update(-math.radians(170), math.radians(170), .1)
        self.assertGreater(w, 0)
        self.assertAlmostEqual(pd.error, math.radians(20), places=6)

    def test_derivative_damping(self):
        pd = HeadingPD(kp=2.0, kd=0.5, limit=10.)
        pd.update(1.0, 0.0, .1)
        w = pd.update(1.0, 0.1, .1)   # 误差 0.9，误差变化率 -1 rad/s
        self.assertAlmostEqual(w, 2.0 * 0.9 + 0.5 * -1.0, places=6)

    def test_clamp_and_reset(self):
        pd = HeadingPD(kp=50., kd=0., limit=1.0)
        self.assertEqual(pd.update(1.5, 0.0, .1), 1.0)
        self.assertEqual(pd.update(-1.5, 0.0, .1), -1.0)
        pd.reset()
        self.assertIsNone(pd.prev)
        self.assertEqual(pd.update(0.1, 0.1, .1), 0.)

    def test_bad_dt_skips_derivative(self):
        pd = HeadingPD(kp=2.0, kd=0.5, limit=10.)
        pd.update(1.0, 0.0, .1)
        w = pd.update(1.0, 0.1, 0.)    # dt 无效时只保留比例项
        self.assertAlmostEqual(w, 2.0 * 0.9, places=6)

    def test_closed_loop_converges(self):
        pd = HeadingPD()
        target, yaw = 0.6, 0.0
        for _ in range(40):
            yaw = wrap(yaw + pd.update(target, yaw, .1) * .1)
        self.assertLess(abs(wrap(target - yaw)), 0.02)

    def test_dwa_follows_heading_turn_reference(self):
        field = [[5.] * N for _ in range(N)]
        args = ((0, 0, 0), (.2, 0), [(0, 0), (4, 0)], field, .2, .1)
        out = dynamic_window(*args, turn_ref=.5)
        self.assertGreater(out['w'], 0)
        self.assertLessEqual(abs(out['w'] - .5), TURN_ACCEL * DT + 1e-10)


class HeadingInNavigationTest(unittest.TestCase):
    def test_live_scan_uses_lidar_heading(self):
        nav = Navigation('scan')
        nav.source = 'live'
        nav.slam.pose = [0., 0., 0.4]       # 车头偏左 0.4 rad，路径沿 +X
        nav.slam.status = 'tracking'
        nav.slam.hits = []
        nav.path = [[0., 0.], [2., 0.]]
        nav.field = [[5.] * N for _ in range(N)]
        nav.feedback = (.2, 0.)
        nav.dt = .1
        nav.goal = [2., 0.]
        out = nav.compute()
        self.assertIsNotNone(nav.heading_target)
        self.assertLess(abs(nav.heading_target), 1e-6)
        self.assertLess(nav.heading.error, -0.3)   # 目标 0 - 实际 0.4 < 0
        self.assertLess(out['w'], 0)               # 应向右转回路径方向

    def test_jog_turn_controls_heading_angle(self):
        nav = Navigation('scan')
        nav.slam.pose = [0., 0., 0.]
        self.assertEqual(nav.heading_cmd, 0.)       # 初始航向角指令为 0°
        nav.jog_step('L')
        self.assertAlmostEqual(nav.heading_cmd, math.pi / 4)
        nav.jog_step('L')
        self.assertAlmostEqual(nav.heading_cmd, math.pi / 2)
        nav.jog_step('R')
        self.assertAlmostEqual(nav.heading_cmd, math.pi / 4)
        self.assertGreater(nav.jog_heading(.1), 0)  # 车头 0°、目标 +45°：应左转（逆时针）
        nav.slam.pose = [0., 0., math.pi / 4]
        nav.jog_pd.reset()
        self.assertAlmostEqual(nav.jog_heading(.1), 0., places=6)
        # 指令超过 ±180° 时环绕
        nav.jog_step('R'); nav.jog_step('R'); nav.jog_step('R')
        self.assertAlmostEqual(nav.heading_cmd, wrap(math.pi / 4 - 3 * math.pi / 4))

    def test_motorlink_jog_turn_uses_pd_rate(self):
        m = MotorLink()
        m.cycle(0, 0)
        m.reply(2, m.seq, 0, 0, .01)
        m.reply(3, m.seq, 0, 0, .04)
        lease = m.arm('tab', .05)
        m.request_motion('tab', lease, 'L', .06, velocity=(0., .3))
        self.assertEqual(m.request, (0., .3))
        m.request_motion('tab', lease, 'R', .07, velocity=(0., 0.))
        self.assertEqual(m.request, (0., 0.))       # 到达目标角时角速度指令为 0，不退回落固定角速度
        # 航向闭环始终开启：停止/前进/后退也携带 PD 角速度指令
        m.request_motion('tab', lease, 'stop', .08, velocity=(0., .25))
        self.assertEqual(m.request, (0., .25))
        m.request_motion('tab', lease, 'F', .09, velocity=(.34, -.1))
        self.assertEqual(m.request, (.34, -.1))

    def test_board_issue_stop_keeps_heading_pd_running(self):
        board = Board(0, True)
        try:
            nav = Navigation('scan')
            nav.source = 'live'
            nav.slam.pose = [0., 0., .4]     # 真实航向 0.4 rad，航向指令初始 0°
            board.connected = True
            board.last = time.monotonic()
            board.link.cycle(board.last, 0)
            board.link.reply(2, board.link.seq, 0, 0, board.last)
            board.link.reply(3, board.link.seq, 0, 0, board.last)
            lease = board.link.arm('t', board.last)
            board.issue('t', nav, dict(command='stop', lease=lease))
            self.assertLess(board.link.request[1], -.5)   # 未按任何按钮也在输出回正角速度
            self.assertEqual(board.link.request[0], 0.)
            self.assertLess(nav.state()['heading']['w'], -.5)
        finally:
            board.stop.set()
            board.thread.join(1)

    def test_replay_without_live_source_keeps_planner_turn(self):
        nav = Navigation('scan')
        nav.source = 'default'
        nav.slam.pose = [0., 0., 0.4]
        nav.slam.status = 'tracking'
        nav.slam.hits = []
        nav.path = [[0., 0.], [2., 0.]]
        nav.field = [[5.] * N for _ in range(N)]
        nav.feedback = (.2, 0.)
        nav.dt = .1
        nav.goal = [2., 0.]
        nav.compute()
        self.assertIsNone(nav.heading_target)
        self.assertEqual(nav.heading_w, 0.)

    def test_live_scan_direct_yaw_rate(self):
        """实时自主模式：控制律 ω = k1·δ + k2·dδ/dt 直接下发，不经过航向角 PD。"""
        from controller import DUAL_KHEAD, DUAL_KHEAD_D, track
        nav = Navigation('scan')
        nav.source = 'live'
        nav.slam.pose = [0., 0., 0.4]
        nav.slam.status = 'tracking'
        nav.slam.hits = []
        nav.path = [[0., 0.], [2., 0.]]
        nav.field = [[5.] * N for _ in range(N)]
        nav.feedback = (.2, 0.)
        nav.goal = [2., 0.]
        nav.heading.kp, nav.heading.kd = 0., 0.   # 若仍走 PD，指令会被清零
        out = nav.compute()
        _, delta, _, _, ref_w = track(nav.slam.pose, nav.path, nav.feedback[0], nav.limits)
        self.assertAlmostEqual(delta, -0.4, places=6)
        wmax = nav.limits[1]
        self.assertAlmostEqual(ref_w, max(-wmax, min(wmax, DUAL_KHEAD * delta)), places=6)
        self.assertAlmostEqual(out['w'], ref_w, places=6)   # 首拍无差分基准，微分项为 0
        self.assertAlmostEqual(nav.heading_w, ref_w, places=6)
        self.assertAlmostEqual(nav.heading.rate, 0., places=6)
        # 第二拍 δ 变化：δ: -0.4 → -0.3，dδ/dt=+1.0 rad/s，微分项参与合成
        nav.slam.pose = [0., 0., 0.3]
        out = nav.compute(dt=.1)
        rate = (.1) / .1
        expected = max(-wmax, min(wmax, DUAL_KHEAD * (-0.3) + DUAL_KHEAD_D * rate))
        self.assertAlmostEqual(nav.heading.rate, rate, places=6)
        self.assertAlmostEqual(out['w'], expected, places=6)
        self.assertAlmostEqual(out['reference'][1], expected, places=6)
        self.assertAlmostEqual(nav.heading_w, expected, places=6)

    def test_control_fast_20hz_extrapolates_heading(self):
        """20Hz 高频刷新：用当前角速度外推车头朝向，不改动 SLAM 位姿。"""
        from autonomy import CTRL_DT
        nav = Navigation('scan')
        nav.source = 'live'
        nav.slam.pose = [0., 0., 0.4]
        nav.slam.status = 'tracking'
        nav.slam.hits = []
        nav.path = [[0., 0.], [2., 0.]]
        nav.field = [[5.] * N for _ in range(N)]
        nav.feedback = (.2, 0.)
        nav.goal = [2., 0.]
        nav.following = True
        nav.status = 'preview'
        nav._ctrl_stamp = 10.
        nav.velocity = (0., 0.)
        self.assertFalse(nav.control_fast(10. + CTRL_DT - .01))
        self.assertTrue(nav.control_fast(10. + CTRL_DT))
        self.assertLess(nav.velocity[1], 0.)       # 车头偏左 0.4 rad，应向右转回
        self.assertAlmostEqual(nav.slam.pose[2], 0.4)   # 不污染 SLAM 位姿
        w1 = nav.velocity[1]
        e1 = nav.heading.error
        self.assertTrue(nav.control_fast(10. + 2 * CTRL_DT))
        self.assertLess(abs(nav.heading.error), 0.4)    # 外推后航向误差及时减小
        # 控制律 ω = k1·δ + k2·dδ/dt：微分项按两拍 δ 差商计算后与比例项合成限幅
        from controller import DUAL_KHEAD, DUAL_KHEAD_D
        rate = wrap(nav.heading.error - e1) / CTRL_DT
        self.assertAlmostEqual(nav.heading.rate, rate, places=5)
        w2 = max(-nav.limits[1], min(nav.limits[1],
                                     DUAL_KHEAD * nav.heading.error + DUAL_KHEAD_D * rate))
        self.assertAlmostEqual(nav.velocity[1], w2, places=5)
        self.assertLessEqual(abs(nav.velocity[1]), abs(w1) + 1e-6)   # 误差减小后转向量随之减小


if __name__ == '__main__':
    unittest.main()
