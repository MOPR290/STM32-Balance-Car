"""Local, circular-footprint planning. Public coordinates are metres, X forward, Y left."""
import bisect
import heapq
import math
import time
from collections import deque
from functools import lru_cache

N = 161
MID = N // 2
STEP = 0.10
UNKNOWN, OBS, OPEN, BUFFER = '?', '#', '.', '+'
# 距障碍或未知区不足 15 cm 才视为空间不足（原先额外叠加 √2·STEP 过于保守）
SAFE_GAP = 0.15
MOVES = [(dr, dc, math.hypot(dr, dc)) for dr in (-1, 0, 1)
         for dc in (-1, 0, 1) if dr or dc]


def cell(xy,mid=MID):
    x, y = xy
    if not (-mid*STEP <= x <= mid*STEP and -mid*STEP <= y <= mid*STEP):
        raise ValueError('坐标超出地图范围')
    return mid-round(x/STEP), mid-round(y/STEP)


def metres(rc,mid=MID):
    r, c = rc
    return [round((mid-r)*STEP, 2), round((mid-c)*STEP, 2)]


def walls(closed):
    rectangles = []

    def wall(top, left, bottom, right):
        rectangles.append((top,left,bottom,right))

    wall(0, 0, 5, 160)
    wall(155, 0, 160, 160)
    wall(0, 0, 160, 5)
    wall(0, 155, 160, 160)
    wall(56, 49, 60, 89)
    wall(56, 106, 60, 154)
    if closed:
        wall(56, 90, 60, 105)
    wall(22, 75, 43, 82)
    wall(39, 101, 43, 131)
    wall(76, 115, 100, 133)
    wall(99, 49, 103, 96)
    wall(77, 25, 121, 31)
    wall(121, 65, 138, 82)
    wall(119, 108, 136, 133)
    wall(25, 23, 36, 44)
    return rectangles


def example(closed):
    """Known floor plan for reproducible detours and gate closures."""
    grid = [[OPEN]*N for _ in range(N)]
    for top,left,bottom,right in walls(closed):
        for r in range(top,bottom+1):
            grid[r][left:right+1] = [OBS]*(right-left+1)
    return grid


@lru_cache(maxsize=1)
def polar_cells():
    return [(math.degrees(math.atan2(c-MID, MID-r)) % 360, math.hypot(c-MID, r-MID)*100, r, c)
            for r in range(1, N-1) for c in range(1, N-1)
            if math.hypot(c-MID, r-MID) < MID]


def scan_grid(points):
    """Bracket each cell between observed rays. Never fill broad, unseen sectors."""
    if not isinstance(points, list) or len(points) > 8192:
        raise ValueError('点数超限')
    grid = [[UNKNOWN]*N for _ in range(N)]
    returns = {}
    hits = set()
    for angle, mm, _confidence in points:
        if not (0 <= angle <= 360 and 0 <= mm <= 65535):
            raise ValueError('点位数值不正确')
        if not mm:
            continue
        a = angle % 360
        returns[a] = min(mm, returns.get(a, math.inf))
        theta = math.radians(a)
        r = MID-round(mm*math.cos(theta)/100)
        c = MID+round(mm*math.sin(theta)/100)
        if 0 <= r < N and 0 <= c < N:
            hits.add((r, c))
    if not returns:
        return grid
    angles = sorted(returns)
    distances = [returns[a] for a in angles]
    angles = [angles[-1]-360] + angles + [angles[0]+360]
    distances = [distances[-1]] + distances + [distances[0]]
    for angle, mm, r, c in polar_cells():
        i = bisect.bisect_right(angles, angle)
        if angles[i]-angles[i-1] <= 2.0 and mm < min(distances[i], distances[i-1]):
            grid[r][c] = OPEN
    for r, c in hits:
        grid[r][c] = OBS
    return grid


def distances(grid):
    """Squared Euclidean distance transform, then distance to blocked cell centres in m."""
    n = len(grid)
    cost = [[0]*n for _ in range(n)]
    # 行向：到本行最近非通行格的平方距离。内层循环是热点，局部绑定并把比较内联，避免 min() 调用开销
    for r in range(n):
        row, out = grid[r], cost[r]
        nearest = -1
        for c in range(n):
            if row[c] != OPEN:
                nearest = c
            d = c-nearest
            out[c] = d*d
        nearest = n
        for c in range(n-1, -1, -1):
            if row[c] != OPEN:
                nearest = c
            d = nearest-c
            q = d*d
            if q < out[c]:
                out[c] = q
    # 列向：每列取 f(q) + (r-q)^2 的下包络（与逐格暴力计算等价，结果完全一致）
    sqrt, step, inf = math.sqrt, STEP, math.inf
    for c in range(n):
        f = [row[c] for row in cost]
        hull, start = [], []
        for q in range(n):
            fq = f[q]+q*q
            while hull:
                p = hull[-1]
                cross = (fq-f[p]-p*p)/(2*(q-p))
                if cross > start[-1]:
                    break
                hull.pop()
                start.pop()
            start.append(cross if hull else -inf)
            hull.append(q)
        i, m = 0, len(hull)
        for r in range(n):
            if i+1 < m and start[i+1] <= r:
                i += 1
            q = hull[i]
            v = f[q]+(r-q)*(r-q)
            edge = (r+1)*(r+1)
            if edge < v:
                v = edge
            edge = (n-r)*(n-r)
            if edge < v:
                v = edge
            cost[r][c] = step*sqrt(v)
    return cost


def inflate(grid, padding):
    dist = distances(grid)
    # padding 即物理距离阈值（米）：距非通行格中心不超过 padding 的空地标为缓冲带。
    for r, row in enumerate(grid):
        for c, value in enumerate(row):
            if value == OPEN and dist[r][c] <= padding:
                row[c] = BUFFER
    return dist


def astar(grid, start, goal, dist=None, comfort=.35, weight=1.):
    """8-connected A*, octile lower bound, no diagonal squeezing.
    dist 为距离场时，越靠近障碍步进代价越高，让路线自然走通道中间（窄道仍可通过）。"""
    n = len(grid)

    def heuristic(p):
        a, b = abs(p[0]-goal[0]), abs(p[1]-goal[1])
        return max(a, b) + (math.sqrt(2)-1)*min(a, b)

    frontier = [(heuristic(start), 0, start)]
    cost, parent, expanded = {start: 0}, {start: None}, []
    while frontier:
        _, travelled, current = heapq.heappop(frontier)
        if travelled > cost[current]:
            continue
        expanded.append(current)
        if current == goal:
            path = []
            while current is not None:
                path.append(current)
                current = parent[current]
            return path[::-1], expanded
        r, c = current
        for dr, dc, step in MOVES:
            a, b = r+dr, c+dc
            if not (0 <= a < n and 0 <= b < n) or grid[a][b] != OPEN:
                continue
            if dr and dc and (grid[a][c] != OPEN or grid[r][b] != OPEN):
                continue
            penalty = 1. + (weight*max(0., comfort-dist[a][b])/comfort if dist else 0.)
            candidate = travelled+step*penalty
            if candidate + 1e-10 < cost.get((a, b), math.inf):
                cost[a, b] = candidate
                parent[a, b] = current
                heapq.heappush(frontier, (candidate+heuristic((a, b)), candidate, (a, b)))
    return [], expanded


def crossed(start, end):
    """All cells touched by a segment between centres, including both sides of corners."""
    r, c = start
    dr, dc = end[0]-r, end[1]-c
    sr, sc = (1 if dr > 0 else -1), (1 if dc > 0 else -1)
    nr, nc = abs(dr), abs(dc)
    i = j = 0
    yield r, c
    while i < nr or j < nc:
        order = (1+2*i)*nc - (1+2*j)*nr
        if order == 0:
            yield r+sr, c
            yield r, c+sc
        if order <= 0:
            r += sr
            i += 1
        if order >= 0:
            c += sc
            j += 1
        yield r, c


def simplify(grid, route, dist=None, comfort=.30):
    result = []
    i = 0
    while i < len(route):
        result.append(route[i])
        if i+1 == len(route):
            break
        j = len(route)-1
        while j > i+1 and not all(grid[r][c] == OPEN and
                                  (dist is None or (r, c) in (route[i], route[j]) or
                                   dist[r][c] >= comfort)
                                  for r, c in crossed(route[i], route[j])):
            j -= 1
        i = j
    return result


def demo_pair(grid):
    """Find a reproducible pair in the largest connected free region."""
    n = len(grid)
    remaining = {(r,c) for r,row in enumerate(grid) for c,v in enumerate(row) if v == OPEN}

    def flood(seed, available):
        queue = deque([seed])
        available.remove(seed)
        region = set()
        while queue:
            r,c = queue.popleft()
            region.add((r,c))
            for other in ((r+1,c), (r-1,c), (r,c+1), (r,c-1)):
                if other in available:
                    available.remove(other)
                    queue.append(other)
        return (r,c), region

    largest = set()
    for r in range(n):
        for c in range(n):
            if (r,c) in remaining:
                edge, region = flood((r,c), remaining)
                if len(region) > len(largest):
                    start, largest = edge, region
    if len(largest) < 2:
        return None
    goal, _ = flood(start, largest)
    return start, goal


def plan(data):
    started = time.perf_counter()
    radius, margin = data.get('radius', .15), data.get('margin', 0.)
    if not (.05 <= radius <= 1 and 0 <= margin <= .5):
        raise ValueError('半径或余量超出范围')
    source = data['source']
    if source == 'example':
        grid = example(bool(data.get('closed')))
    elif source == 'scan':
        grid = scan_grid(data['points'])
    else:
        raise ValueError('未知的地图来源')
    start = cell(data.get('start', [0, 0]))
    goal = cell(data['goal']) if data.get('goal') is not None else None
    dist = inflate(grid, radius+margin)
    if data.get('auto'):
        pair = demo_pair(grid)
        if pair:
            start, goal = pair
        else:
            goal = None
    message = ''
    route, expanded = [], []
    for label, point in [('起点', start), ('目标', goal)]:
        if point is None:
            message = '请点击地图选择目标'
            break
        r, c = point
        if grid[r][c] != OPEN:
            message = label + {UNKNOWN:'位于未观测区', OBS:'落在障碍物上', BUFFER:'距障碍或未知区过近'}[grid[r][c]]
            break
    else:
        route, expanded = astar(grid, start, goal, dist)
        if not route:
            message = '没有可通行的连通路线'
    path = simplify(grid, route, dist)
    if data.get('auto') and goal is None:
        message = '没有足够的连通空地，无法自动选点'
    length = sum(math.dist(a, b)*STEP for a, b in zip(path, path[1:]))
    touched = [dist[r][c] for a,b in zip(path,path[1:]) for r,c in crossed(a,b)]
    clearance = min(touched or [dist[start[0]][start[1]]])-STEP*math.sqrt(2)-radius
    return dict(grid=[''.join(row) for row in grid], step=STEP, start=metres(start),
                goal=metres(goal) if goal else None, path=list(map(metres, path)),
                expanded=[r*N+c for r,c in expanded], raw=list(map(metres, route)),
                length=round(length,3), message=message, clearance=math.floor(clearance*100)/100 if route else None,
                ms=round(1000*(time.perf_counter()-started),1))
