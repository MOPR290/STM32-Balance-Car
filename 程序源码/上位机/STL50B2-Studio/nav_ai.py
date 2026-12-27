"""本地轻量导航监督模型（NavSupervisor）。

由当前导航状态提取 22 维特征，经两层 MLP 选出受阻后的恢复动作（重规划 / 绕行 /
等待 / 放弃等）。纯本地 NumPy 推理，权重保存在 models/nav_supervisor.json；
权重缺失或置信度不足时退化为确定性规则，保证任何情况下都有保守行为。
"""
from collections import deque
import json
import math
import pathlib

import numpy as np

from controller import clearance
from planner import BUFFER, OPEN, STEP, UNKNOWN

ROOT = pathlib.Path(__file__).resolve().parent
MODEL_PATH = ROOT / 'models' / 'nav_supervisor.json'

ACTIONS = ('replan', 'relax', 'via_left', 'via_right', 'turn_away', 'wait', 'reverse', 'abort')
REASONS = ('blocked', 'stalled', 'unreachable', 'goal', 'start', 'tight')
ALLOWED = {
    'blocked': ('replan', 'relax', 'via_left', 'via_right', 'turn_away', 'wait', 'reverse', 'abort'),
    'stalled': ('replan', 'relax', 'via_left', 'via_right', 'turn_away', 'wait', 'reverse', 'abort'),
    'unreachable': ('replan', 'relax', 'reverse', 'abort'),
    'goal': ('replan', 'relax', 'abort'),
    'start': ('relax', 'replan', 'reverse', 'abort'),
    'tight': ('escape', 'via_left', 'via_right', 'replan', 'turn_away', 'reverse', 'relax', 'abort'),
}

FEATURES = (
    'blocked', 'unreachable', 'stalled', 'goal_occluded', 'start_blocked',
    'explore', 'goal_dist', 'path_len', 'attempts', 'plans',
    'clearance', 'front_clear', 'left_clear', 'right_clear', 'rear_clear',
    'local_free', 'local_buffer', 'local_unknown',
    'dynamic', 'quality', 'stuck', 'goal_blocked',
)


def build_view(grid, field, pose, *, reason, goal=None, path_len=0, attempts=0,
               plans=0, moving=0, explore=False, quality=1., stuck=0., radius=.15,
               step=STEP):
    """由地图、距离场与导航状态构造监督特征视图（运行时与训练脚本共用）。"""
    x, y, a = pose
    n = len(grid) if grid else 0
    mid = n // 2
    reach = max(1, int(1.5 / step))
    r0, c0 = mid - round(x / step), mid - round(y / step)
    free = buf = unk = total = 0
    if grid:
        for r in range(max(0, r0 - reach), min(n, r0 + reach + 1)):
            row = grid[r]
            for c in range(max(0, c0 - reach), min(n, c0 + reach + 1)):
                if (r - r0) ** 2 + (c - c0) ** 2 > reach * reach:
                    continue
                total += 1
                value = row[c]
                if value == OPEN:
                    free += 1
                elif value == BUFFER:
                    buf += 1
                elif value == UNKNOWN:
                    unk += 1

    def clear_at(offset):
        if field is None:
            return 0.
        px, py = x + .55 * math.cos(a + offset), y + .55 * math.sin(a + offset)
        return max(0., min(1., clearance(field, px, py) - radius))

    near = min((clear_at(k * math.pi / 4) for k in range(8)), default=0.)
    goal_blocked = False
    goal_dist = 9.
    if goal is not None:
        goal_dist = min(9., math.dist((x, y), goal))
        gx, gy = goal
        gr, gc = mid - round(gx / step), mid - round(gy / step)
        goal_blocked = not (0 <= gr < n and 0 <= gc < n) or grid[gr][gc] != OPEN
    return dict(
        reason=reason, explore=bool(explore), goal_dist=goal_dist, path_len=path_len,
        attempts=attempts, plans=plans, clearance=near,
        front_clear=clear_at(0.), left_clear=clear_at(math.pi / 2),
        right_clear=clear_at(-math.pi / 2), rear_clear=clear_at(math.pi),
        local_free=free / max(1, total), local_buffer=buf / max(1, total),
        local_unknown=unk / max(1, total), dynamic=moving, quality=quality,
        stuck=stuck, goal_blocked=goal_blocked,
    )


def vector(view):
    """把特征视图归一化为定长向量；维度与 FEATURES 一一对应。"""
    reason = view.get('reason', '')

    def value(key, scale=1., limit=1.):
        try:
            x = float(view.get(key, 0.) or 0.)
        except (TypeError, ValueError):
            x = 0.
        return max(0., min(limit, x / scale)) if scale else 0.

    return [
        1. if reason == 'blocked' else 0.,
        1. if reason == 'unreachable' else 0.,
        1. if reason == 'stalled' else 0.,
        1. if reason == 'goal' else 0.,
        1. if reason == 'start' else 0.,
        1. if view.get('explore') else 0.,
        value('goal_dist', 5.), value('path_len', 20.), value('attempts', 8.),
        value('plans', 30.),
        value('clearance', 1.), value('front_clear', 1.), value('left_clear', 1.),
        value('right_clear', 1.), value('rear_clear', 1.),
        value('local_free', 1.), value('local_buffer', 1.), value('local_unknown', 1.),
        value('dynamic', 4.), value('quality', 1.), value('stuck', 4.5),
        1. if view.get('goal_blocked') else 0.,
    ]


def heuristic(view):
    """规则回退：权重缺失或模型置信度不足时的保守恢复顺序。"""
    reason = view.get('reason')
    if reason == 'goal':
        return 'replan'          # 目标被覆盖：改停最近可达空地
    if reason == 'tight':
        # 主动脱困未在任何受阻样本中训练过，直接按 360° 空间规则处理：
        # 先由 _act_escape 驶向可达空地，失败后按 FALLBACK 顺序逐个回退
        return 'escape'
    front = view.get('front_clear', 0.)
    rear = view.get('rear_clear', 0.)
    if reason == 'start':
        # 车后明显比车前宽敞时先倒车退出来，再重新规划
        if rear >= .25 and rear > front + .10:
            return 'reverse'
        return 'relax' if view.get('local_buffer', 0.) > 0 else 'replan'
    if reason == 'unreachable':
        if view.get('local_buffer', 0.) > .05:
            return 'relax'
        if rear >= .20 and rear > front + .10:
            return 'reverse'
        return 'replan'
    if reason in ('blocked', 'stalled'):
        if view.get('dynamic', 0) > 0:
            return 'wait'
        left = view.get('left_clear', 0.)
        right = view.get('right_clear', 0.)
        if front < .35 and rear >= max(left, right) + .10 and rear >= .25:
            return 'reverse'
        if front < .35 and left >= right:
            return 'via_left'
        if front < .35:
            return 'via_right'
        if view.get('clearance', 0.) < .4:
            return 'turn_away'
        return 'replan'
    return 'replan'


class Supervisor:
    """导航监督器：在线选择恢复动作，限制单目标重试次数并记录决策历史。"""

    MAX_ATTEMPTS = 6
    MIN_CONFIDENCE = .45

    def __init__(self, enabled=True, path=MODEL_PATH):
        self.enabled = bool(enabled)
        self.path = pathlib.Path(path)
        self.weights = self._load(self.path)
        self.attempts = 0
        self.alt_goal = None      # 目标被障碍覆盖时的临时替代目标
        self.aborted = 0          # 放弃并切换目标的次数
        self.last = None
        self.history = deque(maxlen=16)

    @staticmethod
    def _load(path):
        try:
            data = json.loads(pathlib.Path(path).read_text(encoding='utf-8'))
            if (list(data.get('actions', [])) != list(ACTIONS) or
                    len(data.get('features', [])) != len(FEATURES)):
                return None
            w1 = np.asarray(data['W1'], dtype=np.float64)
            b1 = np.asarray(data['b1'], dtype=np.float64)
            w2 = np.asarray(data['W2'], dtype=np.float64)
            b2 = np.asarray(data['b2'], dtype=np.float64)
            if w1.shape != (len(FEATURES), b1.size) or w2.shape != (b1.size, len(ACTIONS)):
                return None
            return dict(data=data, W1=w1, b1=b1, W2=w2, b2=b2)
        except (OSError, ValueError, KeyError, TypeError):
            return None

    @property
    def model(self):
        return 'mlp' if self.weights else 'rule'

    def describe(self):
        if not self.weights:
            return 'rule'
        data = self.weights['data']
        return 'mlp v%s · %d 样本 · 验证准确率 %s' % (
            data.get('version', '1'), int(data.get('samples', 0)),
            ('%.0f%%' % (100 * data.get('accuracy', 0.)))
            if data.get('accuracy') is not None else '—')

    def decide(self, view):
        """返回动作决策：模型优先，置信度不足或无权重重时回退到规则。"""
        action, confidence, source = None, 0., 'rule'
        if view.get('reason') == 'tight':
            # 主动避让未在任何受阻样本中训练过，直接按净距规则选空地，避免模型误判
            action, source = heuristic(view), 'rule'
        elif self.weights:
            x = np.asarray(vector(view), dtype=np.float64)
            hidden = np.tanh(x @ self.weights['W1'] + self.weights['b1'])
            logits = hidden @ self.weights['W2'] + self.weights['b2']
            logits = logits - logits.max()
            prob = np.exp(logits)
            prob /= prob.sum()
            allowed = ALLOWED.get(view.get('reason'))
            if allowed:
                for i, name in enumerate(ACTIONS):
                    if name not in allowed:
                        prob[i] = 0.
                if prob.sum() > 0:
                    prob /= prob.sum()
            index = int(np.argmax(prob))
            action, confidence, source = ACTIONS[index], float(prob[index]), 'model'
            if confidence < self.MIN_CONFIDENCE:
                action, source = heuristic(view), 'rule'
        else:
            action = heuristic(view)
        decision = dict(action=action, confidence=round(confidence, 3), source=source,
                        reason=view.get('reason', ''))
        self.last = decision
        return decision

    def record(self, action, decision, ok):
        entry = dict(action=action, confidence=decision.get('confidence', 0.),
                     source=decision.get('source', 'rule'), ok=bool(ok),
                     reason=decision.get('reason', ''))
        self.history.append(entry)
        return entry

    def reset(self, keep_alt=False):
        self.attempts = 0
        self.last = None
        if not keep_alt:
            self.alt_goal = None

    def state(self):
        last = self.last or {}
        return dict(enabled=self.enabled, model=self.model, model_info=self.describe(),
                    action=last.get('action'), confidence=last.get('confidence', 0.),
                    source=last.get('source'), reason=last.get('reason'),
                    fallback=bool(last.get('fallback', False)),
                    attempts=self.attempts, max_attempts=self.MAX_ATTEMPTS,
                    alt_goal=self.alt_goal, aborted=self.aborted,
                    history=[dict(h) for h in list(self.history)[-8:]])
