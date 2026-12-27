"""空间不足主动脱困：360° 净距探测、空地候选评分与脱困目标选择。

与受阻后的被动恢复不同，这里在车体尚未被卡死、但四周余量已经吃紧时，
就评估车体周围的真实可通行空间，选出一个“明显更宽敞且可达”的空地作为
临时目标，驶入后再回到原目标重新规划。
"""
import heapq
import math

from controller import clearance
from planner import MID, MOVES, OPEN, STEP, cell, metres

RING_DIRS = 16           # 360° 空间探测方向数
RING_REACH = 1.4         # 方向可通行距离探测上限（米）
TIGHT_AHEAD = .55        # 车头方向可通行距离低于此值：前方吃紧
TIGHT_ROOM = .45         # 周围 0.8m 平均开阔度低于此值：四周空间不足
TIGHT_GAP = .10          # 车体中心净距低于此值：已经贴边
TIGHT_BEST = .50         # 至少存在一个方向达到此开阔距离才值得主动脱困
TIGHT_GAIN = .20         # 且该方向要明显好于前方
ESC_RANGE = 2.2          # 脱困目标最远搜索距离（米）
ESC_MIN_DIST = .35       # 脱困目标距当前位置的最小距离（米）
ESC_TARGET_GAP = .15     # 空地目标的最小净距（米，已扣车体半径）
ESC_ROOM_MIN = .55       # 空地目标周围的平均开阔度下限
ESC_STEP = STEP


def wrap(angle):
    """把角度归一化到 (-pi, pi]。"""
    while angle > math.pi:
        angle -= 2 * math.pi
    while angle <= -math.pi:
        angle += 2 * math.pi
    return angle


def survey(field, pose, radius, dirs=RING_DIRS, reach=RING_REACH, step=ESC_STEP):
    """按 16 个方向探测车体周围空间。

    返回每个方向：
      angle  绝对方向角（rad，0 为全局 X 正向，相对车头偏移为 k*2pi/dirs）
      offset 相对车头的偏移角（rad）
      free   可沿该方向继续行驶的距离（保持净距 >= 0.005m）
      peak   该方向上遇到的最大净距（米，已扣半径）
      at     最大净距出现的位置距车体的距离
    """
    x, y, a = pose
    sectors = []
    for k in range(dirs):
        offset = k * 2 * math.pi / dirs
        ang = a + offset
        ca, sa = math.cos(ang), math.sin(ang)
        free = peak = at = 0.
        d = step
        while d <= reach + 1e-9:
            gap = clearance(field, x + d * ca, y + d * sa) - radius
            if gap < .005:
                break
            free = d
            if gap > peak:
                peak, at = gap, d
            d += step
        sectors.append(dict(angle=ang, offset=offset, free=round(free, 3),
                            peak=round(peak, 3), at=round(at, 3)))
    return sectors


def local_room(field, x, y, radius, reach=.8, dirs=8, step=ESC_STEP):
    """位置 (x,y) 周围的平均开阔度（0~1）：八个方向可通行距离占 reach 的比例。"""
    total = 0.
    for k in range(dirs):
        ang = k * 2 * math.pi / dirs
        ca, sa = math.cos(ang), math.sin(ang)
        free = 0.
        d = step
        while d <= reach + 1e-9:
            if clearance(field, x + d * ca, y + d * sa) - radius < .005:
                break
            free = d
            d += step
        total += min(free, reach) / reach
    return total / dirs


def assess(field, pose, radius):
    """综合评估当前空间：前方是否吃紧、四周是否受困、哪个方向最宽敞。"""
    x, y, a = pose
    sectors = survey(field, pose, radius)
    front = sectors[0]['free']
    center_gap = clearance(field, x, y) - radius
    room = local_room(field, x, y, radius)
    # 选方向时同时看“能走多远”和“沿途最宽处”，避免选进窄长通道
    best = max(sectors, key=lambda s: s['free'] + .4 * max(0., s['peak']))
    front_blocked = front < TIGHT_AHEAD
    cramped = room < TIGHT_ROOM or center_gap < TIGHT_GAP
    # 四周都窄时也允许尝试（哪怕改善有限），后续由动作失败回退兜底
    escape_worthy = best['free'] >= max(TIGHT_BEST, front + TIGHT_GAIN) or (cramped and best['free'] >= .25)
    tight = (front_blocked or cramped) and escape_worthy
    return dict(tight=tight, front=round(front, 3), gap=round(center_gap, 3),
                room=round(room, 3), best=round(best['free'], 3),
                best_offset=round(wrap(best['angle'] - a), 3),
                best_angle=wrap(best['angle']), sectors=sectors)


def _reachable(grid, start, limit, step=ESC_STEP):
    """从起点在 OPEN 栅格上做有界 8 邻域 Dijkstra，返回可达格及其路径代价（米）。"""
    n = len(grid)
    if not (0 <= start[0] < n and 0 <= start[1] < n) or grid[start[0]][start[1]] != OPEN:
        return {}
    dist = {start: 0.}
    heap = [(0., start)]
    while heap:
        cost, (r, c) = heapq.heappop(heap)
        if cost > dist.get((r, c), math.inf) + 1e-9:
            continue
        if cost > limit:
            continue
        for dr, dc, w in MOVES:
            nr, nc = r + dr, c + dc
            if not (0 <= nr < n and 0 <= nc < n) or grid[nr][nc] != OPEN:
                continue
            if dr and dc and (grid[nr][c] != OPEN or grid[r][nc] != OPEN):
                continue
            ncst = cost + w * step
            if ncst > limit:
                continue
            if ncst + 1e-9 < dist.get((nr, nc), math.inf):
                dist[(nr, nc)] = ncst
                heapq.heappush(heap, (ncst, (nr, nc)))
    return dist


def is_wide(field, pose, radius):
    """当前位置是否四周宽敞，可作为倒车/退回时的“已知安全点”。"""
    x, y, a = pose
    if clearance(field, x, y) - radius < .30:
        return False
    for k in range(4):
        ang = a + k * math.pi / 2
        if clearance(field, x + .45 * math.cos(ang), y + .45 * math.sin(ang)) - radius < .15:
            return False
    return True


def choose_target(field, grid, pose, radius, goal=None, avoid=(), mid=MID,
                  reach=ESC_RANGE, min_dist=ESC_MIN_DIST,
                  min_gap=ESC_TARGET_GAP, min_room=ESC_ROOM_MIN):
    """在可达范围内挑选最开阔、可达、方向代价小的空地作为脱困目标。

    参数：
      goal   原目标坐标，用于给“离原目标更近”的空地轻微加分
      avoid  [(x, y, 强度), ...] 最近触发过空间不足或脱困失败的位置，越靠近扣分越多
      min_dist / min_gap / min_room 脱困目标的最低要求
    返回 dict(target, score, gap, room, cost, offset, room_gain) 或 None。
    """
    if not grid or field is None:
        return None
    n = len(grid)
    x, y, a = pose
    try:
        start = cell((x, y), mid)
    except ValueError:
        return None
    dist = _reachable(grid, start, reach)
    if len(dist) < 2:
        return None
    base_room = local_room(field, x, y, radius)
    dirs = 24
    best = None
    for k in range(dirs):
        off = k * 2 * math.pi / dirs
        bearing = a + off
        ca, sa = math.cos(bearing), math.sin(bearing)
        for d in (.45, .75, 1.05, 1.35, 1.65, 1.95):
            if d > reach or d < min_dist:
                continue
            px, py = x + d * ca, y + d * sa
            if max(abs(px), abs(py)) > mid * STEP:
                continue
            q = cell((px, py), mid)
            if q == start or dist.get(q) is None:
                continue
            r, c = q
            if any(grid[r + dr][c + dc] != OPEN for dr in (-1, 0, 1) for dc in (-1, 0, 1)):
                continue
            gap = clearance(field, px, py) - radius
            if gap < min_gap:
                continue
            room = local_room(field, px, py, radius)
            if room < min_room:
                continue
            cost = dist[q]
            penalty = 0.
            for ax, ay, strength in avoid:
                penalty += strength * math.exp(-((math.dist((px, py), (ax, ay)) / .40) ** 2))
            turn = abs(wrap(bearing - a)) / math.pi
            gbonus = 0.
            if goal is not None:
                gbonus = max(-.4, min(.4, math.dist((x, y), goal) - math.dist((px, py), goal)))
            score = (1.2 * room + .6 * min(gap, .45) / .45 - .32 * (cost / reach)
                     - .22 * turn + .30 * gbonus - penalty)
            if best is None or score > best[0]:
                best = (score, dict(target=[round(px, 2), round(py, 2)],
                                    score=round(score, 3), gap=round(gap, 3),
                                    room=round(room, 3), room_gain=round(room - base_room, 3),
                                    cost=round(cost, 3), offset=round(wrap(bearing - a), 3),
                                    cell=q))
    return best[1] if best else None
