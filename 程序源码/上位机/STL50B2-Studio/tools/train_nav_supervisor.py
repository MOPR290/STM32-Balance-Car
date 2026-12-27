"""生成受阻恢复样本并训练本地导航监督小模型，导出 models/nav_supervisor.json。

用法：python tools/train_nav_supervisor.py [--samples 1400] [--seed 7]
训练只依赖 numpy + torch；运行时推理只用 numpy，不联网。
"""
import argparse
import json
import math
import random
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from controller import clearance, reverse_target
from nav_ai import ACTIONS, ALLOWED, FEATURES, MODEL_PATH, build_view, vector
from planner import (BUFFER, OBS, OPEN, STEP, astar, cell, crossed, inflate,
                     metres, simplify)

R = .15          # 车体半径
N_SMALL = 81     # 训练模拟地图边长（格），约 8.1 m 见方
MID = N_SMALL // 2

# 动作代价：越小越优先。wait 最低（动态障碍前等待最安全），受阻时优先主动绕开/转向，
# 单纯重算同一条路排在其后，因为正常控制循环本来每帧都会重算
COST = {'replan': 1.35, 'via_left': 1.05, 'via_right': 1.05,
        'turn_away': 1.15, 'relax': 1.2, 'wait': .9, 'reverse': 1.02, 'abort': 3.0}


def copy_grid(grid):
    return [row[:] for row in grid]


def blank_map(rng):
    """外圈墙 + 若干随机矩形障碍。"""
    n = N_SMALL
    grid = [[OPEN] * n for _ in range(n)]
    for i in range(n):
        for w in range(2):
            grid[w][i] = grid[n - 1 - w][i] = OBS
            grid[i][w] = grid[i][n - 1 - w] = OBS
    for _ in range(rng.randint(4, 9)):
        h, w = rng.randint(2, 7), rng.randint(2, 8)
        r, c = rng.randint(3, n - 4 - h), rng.randint(3, n - 4 - w)
        for i in range(r, r + h):
            for j in range(c, c + w):
                grid[i][j] = OBS
    return grid


def open_cells(grid, lo=4, hi=N_SMALL - 4):
    return [(r, c) for r in range(lo, hi) for c in range(lo, hi) if grid[r][c] == OPEN]


def plan_nodes(grid, field, start, goal, weight=1., simplify_comfort=.30):
    if grid[start[0]][start[1]] != OPEN or grid[goal[0]][goal[1]] != OPEN:
        return []
    route = astar(grid, start, goal, field, weight=weight)[0]
    if not route:
        return []
    return simplify(grid, route, field, comfort=simplify_comfort)


def ring_cells(goal, span, grid):
    n = len(grid)
    cells = []
    for dr in range(-span, span + 1):
        for dc in range(-span, span + 1):
            if max(abs(dr), abs(dc)) != span:
                continue
            r, c = goal[0] + dr, goal[1] + dc
            if 0 <= r < n and 0 <= c < n and grid[r][c] == OPEN:
                cells.append((math.hypot(dr, dc), (r, c)))
    return [q for _, q in sorted(cells)]


def steer_clear(field, pose, nodes):
    """按路径的初始前进方向检查净距：与 DWA 是否会因近障拒绝一致。"""
    x, y, _ = pose
    aim = None
    for rc in nodes:
        px, py = metres(rc, MID)
        if math.hypot(px - x, py - y) >= .3:
            aim = (px, py)
            break
    if aim is None and nodes:
        aim = metres(nodes[-1], MID)
    if aim is None:
        return False
    b = math.atan2(aim[1] - y, aim[0] - x)
    gap = min(clearance(field, x + .1 * j * math.cos(b), y + .1 * j * math.sin(b))
              for j in range(1, 4)) - R
    return gap >= .04


def action_ok(action, state):
    """在轻量栅格世界里复现 Navigation 恢复动作的成功判据（与 autonomy.py 对齐）。"""
    grid, field = state['grid'], state['field']
    raw, margin, dyn = state['raw'], state['margin'], state['dynamic']
    pose, goal = state['pose'], state['goal']
    start, goal_cell = state['start'], state['goal_cell']
    blocked = state['reason'] in ('blocked', 'stalled')
    if action == 'replan':
        if grid[start[0]][start[1]] != OPEN:
            return False
        if grid[goal_cell[0]][goal_cell[1]] != OPEN:
            for span in range(1, 10):
                for q in ring_cells(goal_cell, span, grid)[:6]:
                    if plan_nodes(grid, field, start, q, weight=0., simplify_comfort=0.):
                        return True
            return False
        nodes = (plan_nodes(grid, field, start, goal_cell, weight=0., simplify_comfort=0.)
                 or plan_nodes(grid, field, start, goal_cell, weight=.3, simplify_comfort=.15))
        if not nodes:
            return False
        return not blocked or steer_clear(field, pose, nodes)
    if action == 'relax':
        if margin <= 0:
            return False
        relaxed = copy_grid(raw)
        field2 = inflate(relaxed, R)
        nodes = (plan_nodes(relaxed, field2, start, goal_cell)
                 or plan_nodes(relaxed, field2, start, goal_cell, simplify_comfort=0.))
        if not nodes:
            return False
        return not blocked or steer_clear(field2, pose, nodes)
    if action in ('via_left', 'via_right'):
        if grid[start[0]][start[1]] != OPEN or grid[goal_cell[0]][goal_cell[1]] != OPEN:
            return False
        side = 1 if action == 'via_left' else -1
        x, y, a = pose
        for turn in (.8, 1.15, 1.55, 2.0, 2.5, 2.9):
            b = a + turn * side
            p = (x + .6 * math.cos(b), y + .6 * math.sin(b))
            if max(abs(p[0]), abs(p[1])) > (MID - 2) * STEP:
                continue
            q = cell(p, MID)
            if q == start or grid[q[0]][q[1]] != OPEN:
                continue
            if not all(grid[i][j] == OPEN for i, j in crossed(start, q)):
                continue
            route = plan_nodes(grid, field, q, goal_cell)
            if not route:
                continue
            if not blocked or steer_clear(field, pose, [start, q] + route):
                return True
        return False
    if action == 'turn_away':
        x, y, a = pose
        for k in range(8):
            b = a + k * math.pi / 4
            gap = min(clearance(field, x + .1 * j * math.cos(b), y + .1 * j * math.sin(b))
                      for j in range(1, 6)) - R
            if gap >= .05:
                return True
        return False
    if action == 'reverse':
        # 车后存在可安全倒车到达的空地，且倒车后从该处能正常规划到目标
        found = reverse_target(pose, grid, field, MID, R, margin)
        if found is None:
            return False
        q = cell(found[0], MID)
        if any(state['raw'][i][j] == OBS for i, j in crossed(start, q)
               if (i, j) != start):
            return False
        return bool(plan_nodes(grid, field, q, goal_cell))
    if action == 'wait':
        return bool(dyn)
    return False


def side_clear(state, side):
    """车侧 0.6 m 方向上的净距（0~1），用于区分向左/向右哪边更空旷。"""
    x, y, a = state['pose']
    b = a + side * math.pi / 2
    gap = min(clearance(state['field'], x + .1 * j * math.cos(b), y + .1 * j * math.sin(b))
              for j in range(1, 6)) - R
    return max(0., min(1., gap / .35))


def label_of(state):
    ranked = []
    for action in ALLOWED[state['reason']]:
        if not action_ok(action, state):
            continue
        cost = COST[action]
        if action == 'via_left':
            cost += .06 * (1. - side_clear(state, 1))
        elif action == 'via_right':
            cost += .06 * (1. - side_clear(state, -1))
        # 代价相同时偏向左侧，与规则回退一致，避免同类状态出现随机标签
        ranked.append((round(cost, 4), action != 'via_left' and action != 'via_right',
                       ACTIONS.index(action), action))
    if not ranked:
        return 'abort'
    return min(ranked)[-1]


def pose_clear(grid, cell_rc, step=STEP):
    """确保车体半径内没有障碍（以格中心近似）。"""
    n = len(grid)
    r, c = cell_rc
    for dr in (-1, 0, 1):
        for dc in (-1, 0, 1):
            rr, cc = r + dr, c + dc
            if not (0 <= rr < n and 0 <= cc < n) or grid[rr][cc] == OBS:
                return False
    return True


def place_obstacle(grid, pose, dist, width=1, heading=None):
    x, y, a = pose
    if heading is not None:
        a = heading
    n = len(grid)
    for j in range(-width, width + 1):
        px = x + dist * math.cos(a) - .1 * j * math.sin(a)
        py = y + dist * math.sin(a) + .1 * j * math.cos(a)
        r, c = MID - round(px / STEP), MID - round(py / STEP)
        r2, c2 = MID - round(x / STEP), MID - round(y / STEP)
        if (r, c) != (r2, c2) and 2 <= r < n - 2 and 2 <= c < n - 2:
            grid[r][c] = OBS


def make_case(rng, kind):
    """构造一类受阻场景；返回状态字典或 None（放弃该次随机地图）。"""
    raw = blank_map(rng)
    cells = open_cells(raw)
    if len(cells) < 30:
        return None
    if kind == 'stranded':
        # 车体所在格被标成障碍（如定位漂移或噪点导致），四周其实有空间：
        # 倒车退到后方空格后即可重新规划，relax/replan 都因起点非通行而失败
        s = rng.choice(cells)
        if not pose_clear(raw, s) or not (6 <= s[0] <= N_SMALL - 7 and 6 <= s[1] <= N_SMALL - 7):
            return None
        far = [(r, c) for r, c in cells if 12 < math.hypot(r - s[0], c - s[1]) < 30]
        if not far:
            return None
        goal_rc = rng.choice(far)
        raw[s[0]][s[1]] = OBS
        pose = (*metres(s, MID), rng.uniform(-math.pi, math.pi))
        grid = copy_grid(raw)
        field = inflate(grid, R)
        return dict(raw=raw, grid=grid, field=field, pose=pose, margin=0.,
                    goal=metres(goal_rc, MID), goal_cell=goal_rc, start=s,
                    reason='start', dynamic=0)
    if kind in ('margin', 'start'):
        # 竖直墙 + 3 格缺口：默认余量会封住缺口，取消余量后可通
        n = N_SMALL
        for i in range(2, n - 2):
            raw[i][40] = OBS
        gap = rng.randint(8, n - 12)
        for i in range(gap, gap + 3):
            raw[i][40] = OPEN
        left = [(r, c) for r in range(4, n - 4) for c in range(4, 36) if raw[r][c] == OPEN]
        right = [(r, c) for r in range(4, n - 4) for c in range(45, n - 4) if raw[r][c] == OPEN]
        if not left or not right:
            return None
        if kind == 'margin':
            start_rc = rng.choice(left)
            goal_rc = rng.choice(right)
            pose = (*metres(start_rc, MID), rng.uniform(-math.pi, math.pi))
            margin = rng.choice([.25, .30, .35])
            reason = 'unreachable'
        else:
            # 车停在缺口左侧 2 格处（距墙 0.22 m），余量把它标成缓冲带 → start 非通行
            gr = gap + 1
            raw[gr][38] = OPEN
            if not pose_clear(raw, (gr, 38)):
                return None
            start_rc, goal_rc = (gr, 38), rng.choice(right)
            pose = (*metres(start_rc, MID), 0.)
            margin = .25
            reason = 'start'
        grid = copy_grid(raw)
        field = inflate(grid, R + margin)
        state = dict(raw=raw, grid=grid, field=field, pose=pose, margin=margin,
                     goal=metres(goal_rc, MID), goal_cell=goal_rc, start=start_rc,
                     reason=reason, dynamic=0)
        return state
    if kind == 'jammed':
        # 起点被 2 格厚障碍圈封在小房间里，目标在远处 → 所有恢复动作都无效
        s = rng.choice(cells)
        if not (6 <= s[0] <= N_SMALL - 7 and 6 <= s[1] <= N_SMALL - 7):
            return None
        for r in range(s[0] - 2, s[0] + 3):
            for c in range(s[1] - 2, s[1] + 3):
                if max(abs(r - s[0]), abs(c - s[1])) == 2:
                    raw[r][c] = OBS
        far = [(r, c) for r, c in open_cells(raw)
               if 22 < math.hypot(r - s[0], c - s[1]) < 34]
        if not far:
            return None
        goal_rc = rng.choice(far)
        pose = (*metres(s, MID), rng.uniform(-math.pi, math.pi))
        grid = copy_grid(raw)
        field = inflate(grid, R)
        return dict(raw=raw, grid=grid, field=field, pose=pose, margin=0.,
                    goal=metres(goal_rc, MID), goal_cell=goal_rc, start=s,
                    reason='unreachable', dynamic=0)
    # 其他场景：先挑一对可达的起点/目标
    pair = None
    for _ in range(40):
        s, t = rng.choice(cells), rng.choice(cells)
        if 1.8 < math.dist(metres(s, MID), metres(t, MID)) < 5.5 and pose_clear(raw, s):
            field0 = inflate(copy_grid(raw), R)
            if plan_nodes(copy_grid(raw), field0, s, t):
                pair = (s, t)
                break
    if not pair:
        return None
    s, t = pair
    sx, sy = metres(s, MID)
    gx, gy = metres(t, MID)
    heading = math.atan2(gy - sy, gx - sx) + rng.uniform(-.7, .7)
    pose = (sx, sy, heading)
    dynamic = 0
    if kind in ('blocked', 'stalled', 'dynamic', 'boxed'):
        if kind == 'boxed':
            for r in range(s[0] - 2, s[0] + 3):
                for c in range(s[1] - 2, s[1] + 3):
                    if max(abs(r - s[0]), abs(c - s[1])) == 2:
                        raw[r][c] = OBS
            reason = 'blocked'
        else:
            place_obstacle(raw, pose, rng.uniform(.32, .50), width=rng.randint(0, 1),
                           heading=heading + rng.choice([-.65, -.35, .35, .65]))
            reason = 'stalled' if kind == 'stalled' else 'blocked'
            dynamic = 1 if kind == 'dynamic' else 0
        margin = rng.choice([0., 0., .1])
    elif kind == 'goal':
        raw[t[0]][t[1]] = OBS
        reason = 'goal'
        margin = rng.choice([0., 0., .15])
    elif kind == 'unreachable':
        for r in range(t[0] - 1, t[0] + 2):
            for c in range(t[1] - 1, t[1] + 2):
                if (r, c) != t:
                    raw[r][c] = OBS
        reason = 'unreachable'
        margin = 0.
    else:
        return None
    grid = copy_grid(raw)
    field = inflate(grid, R + margin)
    return dict(raw=raw, grid=grid, field=field, pose=pose, margin=margin,
                goal=(gx, gy), goal_cell=t, start=s, reason=reason, dynamic=dynamic)


def view_of(state, rng, path_len=0):
    x, y, a = state['pose']
    stuck = rng.uniform(.5, 3.5) if state['reason'] in ('blocked', 'stalled') else rng.uniform(0., 1.5)
    return build_view(state['grid'], state['field'], state['pose'], reason=state['reason'],
                      goal=state['goal'], path_len=path_len,
                      attempts=rng.choice([0, 0, 0, 1, 2, 3]), plans=rng.randint(0, 12),
                      moving=state['dynamic'], explore=False,
                      quality=rng.uniform(.78, 1.), stuck=stuck, radius=R)


def gather(count, seed):
    rng = random.Random(seed)
    kinds = ['blocked', 'stalled', 'dynamic', 'blocked', 'stalled', 'dynamic',
             'margin', 'start', 'stranded', 'blocked', 'stalled', 'stranded',
             'goal', 'unreachable', 'boxed', 'jammed', 'start', 'stranded']
    samples, labels, cases = [], [], []
    attempts = 0
    while len(samples) < count and attempts < count * 8:
        attempts += 1
        kind = kinds[len(samples) % len(kinds)]
        state = make_case(rng, kind)
        if state is None:
            continue
        nodes = plan_nodes(state['grid'], state['field'], state['start'], state['goal_cell'])
        path_len = len(nodes) if state['reason'] in ('blocked', 'stalled') else 0
        view = view_of(state, rng, path_len)
        x = vector(view)
        samples.append(x)
        labels.append(ACTIONS.index(label_of(state)))
        cases.append((kind, state, view))
    return np.asarray(samples, dtype=np.float32), np.asarray(labels, dtype=np.int64), cases


def report(labels):
    counts = np.bincount(labels, minlength=len(ACTIONS))
    return '  '.join(f'{a}:{int(c)}' for a, c in zip(ACTIONS, counts))


def train(xs, ys, seed):
    import torch
    import torch.nn as nn

    torch.manual_seed(seed)
    np.random.seed(seed)
    order = np.random.permutation(len(xs))
    cut = max(1, int(len(xs) * .85))
    train_idx, val_idx = order[:cut], order[cut:]
    xt = torch.tensor(xs[train_idx])
    yt = torch.tensor(ys[train_idx])
    xv = torch.tensor(xs[val_idx])
    yv = torch.tensor(ys[val_idx])

    class Net(nn.Module):
        def __init__(self):
            super().__init__()
            self.fc1 = nn.Linear(len(FEATURES), 32)
            self.fc2 = nn.Linear(32, len(ACTIONS))

        def forward(self, x):
            return self.fc2(torch.tanh(self.fc1(x)))

    net = Net()
    optimizer = torch.optim.Adam(net.parameters(), lr=.02, weight_decay=1e-4)
    loss_fn = nn.CrossEntropyLoss()
    best_acc, best_state = 0., None
    for epoch in range(420):
        net.train()
        optimizer.zero_grad()
        loss = loss_fn(net(xt), yt)
        loss.backward()
        optimizer.step()
        if epoch % 10 == 0 or epoch == 419:
            net.eval()
            with torch.no_grad():
                acc = float((net(xv).argmax(1) == yv).float().mean())
                if acc >= best_acc:
                    best_acc = acc
                    best_state = {k: v.detach().clone() for k, v in net.state_dict().items()}
    net.load_state_dict(best_state)
    net.eval()
    with torch.no_grad():
        result = dict(
            accuracy=round(float((net(xv).argmax(1) == yv).float().mean()), 4),
            train_accuracy=round(float((net(xt).argmax(1) == yt).float().mean()), 4),
            W1=net.fc1.weight.detach().numpy().T.round(5).tolist(),
            b1=net.fc1.bias.detach().numpy().round(5).tolist(),
            W2=net.fc2.weight.detach().numpy().T.round(5).tolist(),
            b2=net.fc2.bias.detach().numpy().round(5).tolist(),
        )
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--samples', type=int, default=1400)
    parser.add_argument('--seed', type=int, default=7)
    args = parser.parse_args()
    started = time.time()
    xs, ys, cases = gather(args.samples, args.seed)
    print(f'样本 {len(xs)} 条，标签分布：{report(ys)}')
    result = train(xs, ys, args.seed)
    data = dict(version='1.1', trained=time.strftime('%Y-%m-%d'),
                samples=int(len(xs)), accuracy=result['accuracy'],
                train_accuracy=result['train_accuracy'],
                features=list(FEATURES), actions=list(ACTIONS),
                W1=result['W1'], b1=result['b1'], W2=result['W2'], b2=result['b2'])
    MODEL_PATH.parent.mkdir(exist_ok=True)
    MODEL_PATH.write_text(json.dumps(data, ensure_ascii=False), encoding='utf-8')
    print(f'验证准确率 {result["accuracy"]:.1%}，训练集 {result["train_accuracy"]:.1%}，'
          f'权重已写入 {MODEL_PATH.relative_to(ROOT)}（{MODEL_PATH.stat().st_size} 字节，'
          f'{time.time() - started:.1f} s）')


if __name__ == '__main__':
    main()
