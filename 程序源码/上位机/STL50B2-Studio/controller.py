"""Path tracking and local trajectory search with selectable velocity limits."""
import math
from planner import MID, N, OPEN, STEP, metres
from slam import advance, wrap

DT = .05
ACCEL, TURN_ACCEL = .8, 10
V_MAX, W_MAX = 1, 3.3
V_REV = 1      # 倒车速度上限（m/s），约为前进上限的一半
REVERSE_OFFSETS = (0., .45, -.45, .9, -.9)   # 车后候选方向相对车尾的偏角（rad）
REVERSE_DISTS = (.45, .30)                    # 车后候选倒车距离（m）
TOLERANCE = .10   # 到达判定容差（m）：距目的地 10 cm 内即停止，避免在点附近反复绕圈
POS_KP = 100.0   # 位置环比例增益（1/s）：按剩余距离给出速度参考
POS_KD = 40.0    # 位置环微分增益（s）：用接近速度作误差变化率，抑制到点超调
DUAL_K = 1.2     # 双向量循迹横向偏差增益（1/m）：修正角 = atan2(K·d, V)
DUAL_VMIN = .12  # 低速保护：计算修正角时的最小速度（m/s），防止原地猛打方向
DUAL_KFF = 0.3    # 曲率前馈增益：期望航向提前 K_FF·κ·L，抵消弯道稳态内切
DUAL_FF_MAX = .30  # 曲率前馈限幅（rad），避免尖角处过早转向切入障碍
DUAL_KHEAD = 4.0   # k1：航向误差 δ 到陀螺仪角速度指令的比例增益（1/s）
DUAL_KHEAD_D = 0  # k2：航向误差变化率 dδ/dt 到角速度指令的微分增益（s），阻尼逼近过冲


def bound(v, lo, hi):
    return min(hi,max(lo,v))


def projection(point, a, b):
    dx,dy = b[0]-a[0], b[1]-a[1]
    t = bound(((point[0]-a[0])*dx+(point[1]-a[1])*dy)/max(1e-12,dx*dx+dy*dy),0.,1.)
    return a[0]+t*dx,a[1]+t*dy


def segment_direction(a, b):
    """返回有向线段的单位切向量与长度。"""
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = math.hypot(dx, dy)
    if length < 1e-9:
        return 1., 0., 0.
    return dx / length, dy / length, length


def path_sample(path, s):
    """沿路径弧长 s 处的位置与切向角；s 超过路径长度时停在终点。"""
    s = max(0., s)
    for i, (a, b) in enumerate(zip(path, path[1:])):
        dx, dy = b[0] - a[0], b[1] - a[1]
        length = math.hypot(dx, dy)
        if length < 1e-9:
            continue
        if s <= length or i == len(path) - 2:
            t = min(1., s / length)
            return a[0] + dx * t, a[1] + dy * t, math.atan2(dy, dx)
        s -= length
    a, b = path[-2], path[-1]
    return b[0], b[1], math.atan2(b[1] - a[1], b[0] - a[0])


def path_curvature(path, s, lookahead):
    """用前向窗口 [s, s+L] 的切向转角估计局部曲率（左转为正，1/m）。

    圆弧上 Δψ/L 即为曲率；直线段上为 0；只有拐角进入前视距离 L 后才开始计入，
    避免在长直线段上过早前馈导致切弯。
    """
    _, _, a0 = path_sample(path, s)
    _, _, a1 = path_sample(path, s + lookahead)
    return bound(wrap(a1 - a0) / max(.15, lookahead), -2.5, 2.5)


def track(pose, path, velocity, limits=(V_MAX, W_MAX)):
    """双向量循迹：切向决定“往哪走”，法向与横向偏差决定“往哪靠”。

    在轨迹上找最近投影点，取该处三个量：
      t —— 轨迹切向单位向量；n —— 切向左法向单位向量；
      d —— 有符号横向偏差，车体在轨迹左侧为正、右侧为负（m）。
    速度向量 t·V 与回正向量 -n·K·d 合成期望航向（车在左侧时向右回正），
    再加曲率前馈 K_FF·κ·L 抵消弯道稳态内切；减去车体当前航向得到航向误差 δ。
    低速时以 V_min 代替 V，防止偏差被放大导致原地猛打方向。
    """
    if len(path) < 2:
        # 脱困/回退动作失败会清空轨迹：无有效路径时给零速保持，避免解包 None 崩溃
        return (pose[0], pose[1]), 0., 0., 0., 0.
    pos = pose[:2]
    best = None
    arc = 0.
    for i, (a, b) in enumerate(zip(path, path[1:])):
        p = projection(pos, a, b)
        distance = math.dist(p, pos)
        if best is None or distance < best[0]:
            best = (distance, i, p, arc + math.dist(a, p))
        arc += math.dist(a, b)
    error, i, proj, s = best
    lookahead = .35 + .38 * max(0., velocity)
    # 用 [s, s+lookahead] 弦向代替单段切向：经过拐角节点（含途经点）时，期望航向随
    # 前视点提前平滑转过去，不会在节点处整段跳变，导致车在途经点原地停顿再对准
    ax, ay, _ = path_sample(path, s)
    cx, cy, _ = path_sample(path, s + lookahead)
    tx, ty = cx - ax, cy - ay
    length = math.hypot(tx, ty)
    if length < 1e-6:
        tx, ty, _ = segment_direction(path[i], path[i + 1])
    else:
        tx, ty = tx / length, ty / length
    nx, ny = -ty, tx                                  # 切向左法向
    d = tx * (pos[1] - ay) - ty * (pos[0] - ax)       # 左正右负
    kappa = path_curvature(path, s, lookahead)
    speed = max(velocity, DUAL_VMIN)                  # 低速保护
    steer_x = tx * speed - nx * DUAL_K * d
    steer_y = ty * speed - ny * DUAL_K * d
    feedforward = bound(DUAL_KFF * kappa * lookahead, -DUAL_FF_MAX, DUAL_FF_MAX)
    psi_des = wrap(math.atan2(steer_y, steer_x) + feedforward)
    delta = wrap(psi_des - pose[2])                   # 相对车体航向的误差
    target = (pose[0] + lookahead * math.cos(psi_des),
              pose[1] + lookahead * math.sin(psi_des))
    vmax, wmax = limits
    # 位置环 PD：P 项按剩余距离给速度，D 项用前向速度作误差变化率（de/dt≈-v）。
    # 只加 P 时参考速度按距离线性下降，实车在链路延迟与速度环惯性下会以较高速度
    # 冲过目标再折返；微分项让参考速度随实际速度提前收油，在容差内平稳停住。
    remaining = max(0., math.dist(pos, path[-1]) - .035)
    reference = POS_KP * remaining - POS_KD * max(0., velocity)
    v = min(vmax, max(0., reference), vmax / (1 + .38 * abs(kappa)))
    w = bound(DUAL_KHEAD * delta, -wmax, wmax)
    if abs(delta) > .85:
        # 大航向偏差按偏差线性减速而不是直接归零：0.85 rad 内不减速，1.4 rad 才停转，
        # 过途经点转弯时保持慢速圆弧转过去，不必“停一下再原地转”
        v *= max(0., 1. - (abs(delta) - .85) / .55)
    return target, delta, error, v, w


def clearance(field, x,y):
    mid=len(field)//2
    i,j = mid-round(x/STEP), mid-round(y/STEP)
    if not (0<=i<len(field) and 0<=j<len(field)):
        return 0.
    # 距离场在格子中心准确，格子之间按 1-Lipschitz 插值；不再额外扣除半格对角余量，
    # 使“距障碍不足 SAFE_GAP 即空间不足”的阈值与地图缓冲带保持一致。
    return field[i][j]-math.hypot(x-(mid-i)*STEP,y-(mid-j)*STEP)


def dynamic_window(pose, current, path, field, radius, margin, nearby=(), limits=(V_MAX,W_MAX), moving=(), turn_ref=None, command=None):
    """Apply acceleration limits, collision and braking checks to pursuit commands.

    current 为实测反馈（供 track 做阻尼/前视），command 为上一拍下发指令；
    加速度窗口以 command 为基准：实车遥测有延迟、低速时抖动到 0，若锚定实测反馈，
    每拍只能到 反馈+ACCEL*DT≈0.04m/s，速度永远爬不起来。
    """
    if len(path) < 2:
        return dict(v=0., w=0., reference=[0., 0.], target=list(pose[:2]), error=0.,
                    candidates=0, accepted=0, prediction=[], blocked=True)
    target,alpha,error,ref_v,ref_w=track(pose,path,current[0],limits)
    vmax,wmax=limits
    if turn_ref is not None:
        ref_w=bound(turn_ref,-wmax,wmax)
    v,w=current
    anchor_v=command[0] if command is not None else v
    lo,hi=max(0.,anchor_v-ACCEL*DT),min(vmax,anchor_v+ACCEL*DT)
    l,r=max(-wmax,w-TURN_ACCEL*DT),min(wmax,w+TURN_ACCEL*DT)
    speeds=sorted({lo,(hi+lo)/2,hi,bound(ref_v,lo,hi)})
    turns=sorted({l+(r-l)*i/6 for i in range(7)}|{bound(ref_w,l,r),bound(0,l,r)})
    # 零速摆动/定位抖动会让起点净距在安全余量边缘来回穿越：起点已在余量内时
    # 把门槛放宽为“不继续恶化”（floor），原地不动与远离障碍的候选仍然通过，
    # 避免摆动半个周期就把整帧判成 blocked，进而反复弹出“没有可行速度”。
    x0,y0=pose[:2]
    start_gap=clearance(field,x0,y0)-radius
    for ox,oy in nearby:
        start_gap=min(start_gap,math.hypot(ox-x0,oy-y0)-radius)
    floor=min(margin,start_gap)
    best=math.inf
    chosen=None
    accepted=0
    for speed in speeds:
        for turn in turns:
            state=pose
            trajectory=[]
            minimum=math.inf
            # Constant-curvature rollout, then brake to zero at the same curvature.
            test_speed=speed
            # 前向视野须覆盖最大速度下的完整制动过程：k>=8 起每步减速 ACCEL*DT=0.04 m/s，
            # 40 步内可刹停 32*0.04=1.28 m/s，覆盖 vmax=1.0 m/s；原 20 步只能刹停 0.48 m/s，
            # 更高速度候选永远通不过制动检查，实际巡航速度被悄限死在 0.48 m/s。
            for k in range(40):
                if k>=8:
                    test_speed=max(0.,test_speed-ACCEL*DT)
                    if test_speed<=0:
                        break
                state=advance(state,test_speed,turn*test_speed/speed if speed else turn,DT)
                x,y=state[:2]
                gap=clearance(field,x,y)-radius
                for ox,oy in nearby:
                    gap=min(gap,math.hypot(ox-x,oy-y)-radius)
                t=DT*(1+k)
                for ox,oy,size,vx,vy in moving:
                    gap=min(gap,math.hypot(ox+t*vx-x,oy+t*vy-y)-size-radius-.06*t)
                minimum=min(minimum,gap)
                if gap < floor+test_speed*DT/2:
                    break
                trajectory.append((x,y))
            if len(trajectory)<8 or test_speed>0:
                continue
            accepted+=1
            end=trajectory[7]
            deviation=min(math.dist(end,projection(end,a,b)) for a,b in zip(path,path[1:]))
            score=(3.0*abs(speed-ref_v)+.65*abs(turn-ref_w)+1.4*deviation
                   +.25*math.dist(end,target)+.6*max(0.,margin+.12-minimum))
            if score<best:
                best=score
                chosen=(speed,turn,trajectory)
    speed,turn,prediction=chosen or (0.,0.,[])
    return dict(v=speed,w=turn,reference=[ref_v,ref_w],target=target,error=error,
                candidates=len(speeds)*len(turns),accepted=accepted,prediction=prediction,
                blocked=chosen is None)


def reverse_window(pose, current, target, field, radius, margin, nearby=(), moving=(),
                   limits=(V_MAX, W_MAX), turn_ref=None):
    """倒车驶向车后目标：v<=0，转向使车尾对准目标，逐候选做碰撞和制动检查。

    起步时车体可能已处于缓冲带甚至更紧的位置，允许距离场净距不劣于起步值，
    以便退出窄区；对激光雷达实测近点仍要求保留至少 2 cm 物理净距。
    """
    x, y, a = pose
    vmax, wmax = limits
    dx, dy = target[0] - x, target[1] - y
    distance = math.hypot(dx, dy)
    bearing = math.atan2(dy, dx)
    error = wrap(bearing - (a + math.pi))    # 车尾方向与目标方位的偏差
    ref_v = -min(V_REV, max(.06, 1.1 * distance))
    ref_w = bound(2.4 * error, -wmax, wmax)
    if turn_ref is not None:
        ref_w = bound(turn_ref, -wmax, wmax)
    # 车体所在格若本身被标成非通行（start 状态），距离场在该格内不可信：
    # 净距下限取 0 再减半径，只要求不继续恶化，退出该格后再按真实余量检查
    floor = min(margin, max(0., clearance(field, x, y)) - radius)
    v0, w0 = current
    lo = max(-V_REV, min(0., v0 - ACCEL * DT))
    hi = min(0., max(lo, v0 + ACCEL * DT))
    l, r = max(-wmax, w0 - TURN_ACCEL * DT), min(wmax, w0 + TURN_ACCEL * DT)
    speeds = sorted({lo, (lo + hi) / 2, hi, bound(ref_v, lo, hi)})
    turns = sorted({l + (r - l) * i / 6 for i in range(7)} |
                   {bound(ref_w, l, r), bound(0, l, r)})
    best = math.inf
    chosen = None
    accepted = 0
    for speed in speeds:
        for turn in turns:
            state = pose
            trajectory = []
            minimum = math.inf
            test_speed = speed
            for k in range(20):
                if k >= 8:
                    test_speed = min(0., test_speed + ACCEL * DT)
                    if test_speed >= 0.:
                        break
                state = advance(state, test_speed, turn, DT)
                px, py = state[:2]
                field_gap = max(0., clearance(field, px, py)) - radius
                hit_gap = min((math.hypot(ox - px, oy - py) - radius
                               for ox, oy in nearby), default=math.inf)
                t = DT * (1 + k)
                mob_gap = min((math.hypot(ox + t * vx - px, oy + t * vy - py) -
                               size - radius - .06 * t for ox, oy, size, vx, vy in moving),
                              default=math.inf)
                minimum = min(minimum, field_gap, hit_gap, mob_gap)
                margin_v = abs(test_speed) * DT / 2
                field_ok = field_gap >= (floor + margin_v if floor >= 0. else floor)
                if (not field_ok or
                        hit_gap < .02 + margin_v or
                        mob_gap < min(margin, .05) + margin_v):
                    break
                trajectory.append((px, py))
            if len(trajectory) < 8 or test_speed < 0.:
                continue
            accepted += 1
            end = trajectory[7]
            progress = distance - math.dist(end, target)
            score = (2.4 * abs(speed - ref_v) + .7 * abs(turn - ref_w) - 1.6 * progress
                     + .6 * max(0., margin + .12 - minimum))
            if score < best:
                best = score
                chosen = (speed, turn, trajectory)
    speed, turn, prediction = chosen or (0., 0., [])
    return dict(v=speed, w=turn, reference=[ref_v, ref_w], target=list(target), error=error,
                candidates=len(speeds) * len(turns), accepted=accepted, prediction=prediction,
                blocked=chosen is None)


def reverse_target(pose, grid, field, mid, radius, margin=0., nearby=(), moving=(),
                   limits=(V_MAX, W_MAX), turn_ref=None):
    """在车后挑选四周都可通行、且能安全倒车到达的目标格；返回 (target, out) 或 None。"""
    x, y, a = pose
    n = len(grid)
    limit = mid * STEP - STEP
    best = None
    for offset in REVERSE_OFFSETS:
        b = a + math.pi + offset
        for dist in REVERSE_DISTS:
            px, py = x + dist * math.cos(b), y + dist * math.sin(b)
            if max(abs(px), abs(py)) > limit:
                continue
            r, c = mid - round(px / STEP), mid - round(py / STEP)
            if not (1 <= r < n - 1 and 1 <= c < n - 1):
                continue
            # 目标格及周围八格都要越过缓冲带，倒车后车体所在格才能直接重新规划
            if any(grid[r + dr][c + dc] != OPEN for dr in (-1, 0, 1) for dc in (-1, 0, 1)):
                continue
            target = metres((r, c), mid)
            if math.dist((x, y), target) < .18:
                continue
            out = reverse_window(pose, (0., 0.), target, field, radius, 0., nearby, moving,
                                 limits, turn_ref=turn_ref)
            if out['blocked'] or out['v'] > -.02:
                continue
            gap = clearance(field, target[0], target[1]) - radius
            score = gap - .12 * abs(offset) - .08 * (.45 - dist)
            if best is None or score > best[0]:
                best = (score, target, out)
    if best is None:
        return None
    return best[1], best[2]
