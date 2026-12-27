"""Online 2-D scan-to-map alignment and bounded log-odds occupancy mapping."""
import math
import numpy as np
from planner import MID, N, STEP, OBS, OPEN, UNKNOWN
from posegraph import Graph
from fusion import PoseEKF, deskew

# 单字节查表，避免每次渲染栅格都做 2.6 万次 Python 字符串比较
CHARS = np.frombuffer(b'?#.', dtype=np.uint8)
# 伪影过滤参数：同一栅格需连续命中累计达到阈值才确认为障碍（强回波 +2，弱回波 +1，未命中每圈衰减 1）
CONFIRM_OBS = 3
CONFIRM_MAX = 6
CONF_STRONG = 35


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def advance(pose, v, w, dt):
    """Integrate a constant body-frame twist (m/s, rad/s)."""
    x,y,a = pose
    half = w*dt/2
    distance = v*dt*(math.sin(half)/half if half else 1)
    return (x+distance*math.cos(a+half), y+distance*math.sin(a+half), wrap(a+2*half))


def cartesian_with_conf(points):
    """极坐标点转世界局部位姿，同时返回与 xy 一一对应的回波置信度。"""
    if not points:
        return [], np.empty(0, dtype=np.float64)
    arr = np.asarray(points, dtype=np.float64)
    deg, mm = arr[:,0], arr[:,1]
    if np.any((deg<0)|(deg>360)|(mm<0)|(mm>65535)):
        raise ValueError('雷达点越界')
    conf = arr[:,2] if arr.shape[1] > 2 else np.full(len(arr), 255.)
    live = mm > 0
    deg, mm, conf = deg[live], mm[live], conf[live]
    a = np.radians(deg)
    x = np.cos(a)*mm/1000
    y = -np.sin(a)*mm/1000
    order = np.lexsort((y, x, deg))
    xy = list(zip(x[order].tolist(), y[order].tolist()))
    return xy, conf[order]


def cartesian(points):
    return cartesian_with_conf(points)[0]


def solve(matrix, rhs):
    """Three-variable least squares with partial pivoting."""
    rows = [row+[value] for row,value in zip(matrix,rhs)]
    for i in range(3):
        j = max(range(i,3), key=lambda k:abs(rows[k][i]))
        rows[i], rows[j] = rows[j], rows[i]
        if abs(rows[i][i]) < 1e-8:
            return None
        rows[i] = [v/rows[i][i] for v in rows[i]]
        for k in range(3):
            if k != i:
                rows[k] = [v-rows[k][i]*b for v,b in zip(rows[k],rows[i])]
    return [row[-1] for row in rows]


class Slam:
    """Scan registration with keyframes and a growing world-frame occupancy grid."""
    def __init__(self):
        self.pose = (0.,0.,0.)
        self.odds = np.zeros((N, N), dtype=np.int16)
        self.confirm = np.zeros((N, N), dtype=np.int16)   # 连续命中累计，未命中每圈衰减
        self.free_seen = np.zeros((N, N), dtype=bool)     # 曾被自由射线穿过
        self.lines = {}
        self.count = 0
        self.inliers = 0
        self.rms = None
        self.status = 'waiting'
        self.hits = []
        self.graph = Graph()
        self.recover = False
        self.quality = None
        self.mid = MID
        self.max_mid = 400
        self.ekf=PoseEKF()
        self.amcl=None
        self.fused=self.compensated=False
        self._rows = None

    def grow(self, mid):
        if mid<=self.mid:
            return
        extra=mid-self.mid
        self.odds=np.pad(self.odds, ((extra,extra),(extra,extra)))
        self.confirm=np.pad(self.confirm, ((extra,extra),(extra,extra)))
        self.free_seen=np.pad(self.free_seen, ((extra,extra),(extra,extra)))
        self.mid=mid
        self._rows=None

    def rebuild(self):
        side=self.odds.shape[0]
        self.odds=np.zeros((side, side), dtype=np.int16)
        self.confirm=np.zeros((side, side), dtype=np.int16)
        self.free_seen=np.zeros((side, side), dtype=bool)
        self._rows=None
        self.lines.clear()
        for f in self.graph.frames:
            self.pose=f.pose
            self.integrate(f.scan)

    def align(self, points, predicted):
        # Match to short, oriented surface elements indexed by 20 cm spatial bins.
        x,y,a = predicted
        sample = points[::max(1,len(points)//120)]
        for iteration in range(7):
            co,si = math.cos(a),math.sin(a)
            aa=ab=ac=bb=bc=cc=u=v=w=err=0.
            count = 0
            limit = .23 if iteration < 3 else .13
            for px,py in sample:
                dx,dy = co*px-si*py, si*px+co*py
                tx,ty = x+dx,y+dy
                i,j = math.floor(tx*5),math.floor(ty*5)
                closest, best = None, limit**2
                for m in (i-1,i,i+1):
                    for n in (j-1,j,j+1):
                        line = self.lines.get((m,n))
                        if line:
                            d = (tx-line[0])**2+(ty-line[1])**2
                            if d < best:
                                closest,best = line,d
                if closest is None:
                    continue
                qx,qy,nx,ny = closest
                residual = nx*(qx-tx)+ny*(qy-ty)
                if abs(residual) > limit*.8:
                    continue
                rot = dx*ny-dy*nx
                weight = .04/max(.04,abs(residual))
                aa+=weight*nx*nx; ab+=weight*nx*ny; ac+=weight*nx*rot
                bb+=weight*ny*ny; bc+=weight*ny*rot; cc+=weight*rot*rot
                u+=weight*nx*residual; v+=weight*ny*residual; w+=weight*rot*residual
                count+=1
                err+=residual**2
            self.inliers = count
            self.rms = math.sqrt(err/count) if count else None
            if count < max(14,len(sample)*.32) or aa*bb-ab*ab < .004*count**2:
                return None
            correction = solve([[aa,ab,ac],[ab,bb,bc],[ac,bc,cc]],[u,v,w])
            if not correction:
                return None
            du,dv,dw = correction
            x+=du; y+=dv; a=wrap(a+dw)
            if abs(du)+abs(dv)+abs(dw)<.0006:
                break
        if (self.rms>.062 or math.hypot(x-predicted[0],y-predicted[1])>.28 or
                abs(wrap(a-predicted[2]))>.17 or max(abs(x),abs(y))>39.8):
            return None
        return x,y,a

    def update(self, points, prediction=None, odom=None, dt=0, rpm=None):
        self.fused=bool(odom and self.count and not self.recover and .025<=dt<=.4)
        self.compensated=bool(odom and rpm and 180<=rpm<=1200)
        if self.compensated:
            points=deskew(points,*odom[:2],rpm)
        local, conf = cartesian_with_conf(points)
        self.rms = None
        self.inliers = 0
        if len(local)<24:
            self.status = 'sparse'
            return False
        anchor=None
        if self.recover:
            anchor=self.graph.locate(local)
            if anchor:
                estimate=anchor[2]
                self.quality=anchor[3]
                self.recover=False
                self.ekf=PoseEKF()
                if self.amcl:
                    self.amcl.particles=[]
                    self.amcl.update(estimate,local)
            elif self.count:
                # 已跟踪过地图但重定位没找到唯一匹配：退回用上一帧位姿继续 ICP，
                # 位姿真的跳变时 align 会失败并保持等待重定位，不会永久卡死
                estimate=self.align(local,self.pose)
                if estimate is None:
                    self.status='unlocalized'
                    return False
                self.recover=False
                self.ekf=PoseEKF()
            else:
                self.status='unlocalized'
                return False
        else:
            if self.fused:
                prediction=self.ekf.predict(self.pose,odom,dt)
            seed=prediction or self.pose
            if self.amcl and self.count:
                seed=self.amcl.update(seed,local)
            estimate = self.align(local,seed) if self.count else self.pose
            if estimate and self.fused:
                estimate=self.ekf.correct(prediction,estimate,self.rms)
        if estimate is None:
            self.status = 'lost'
            self.recover=True
            return False
        self.pose = estimate
        if self.graph.add(estimate,local,anchor):
            self.rebuild()
        else:
            self.integrate(local, conf, initial=self.count==0)
        self.count+=1
        self.status='tracking' if self.count>1 or anchor else 'initial'
        return True

    def integrate(self,local,conf=None,initial=False):
        x,y,a = self.pose
        if max(abs(x),abs(y))>self.mid*STEP-1.6:
            self.grow(min(self.max_mid,self.mid+40))
        mid=self.mid
        size=2*mid+1
        co,si = math.cos(a),math.sin(a)
        n = len(local)
        if n:
            pts = np.asarray(local, dtype=np.float64)
            hx = x + co*pts[:,0] - si*pts[:,1]
            hy = y + si*pts[:,0] + co*pts[:,1]
            hits = list(zip(hx.tolist(), hy.tolist()))
            # 每圈扫描约数万次射线步进，按 (点数 × 最大步数) 整块向量化，替代逐点 Python 循环
            r0,c0 = x/STEP, y/STEP
            dr,dc = (hx-x)/STEP, (hy-y)/STEP
            steps = np.maximum(1, np.ceil(np.maximum(np.abs(dr),np.abs(dc))*2)).astype(np.int64)
            k = np.arange(int(steps.max()), dtype=np.float64)[None,:]
            div = steps[:,None].astype(np.float64)
            rr = mid - np.round(r0 + k*dr[:,None]/div)
            cc = mid - np.round(c0 + k*dc[:,None]/div)
            valid = (k < steps[:,None]) & (rr>=0) & (rr<size) & (cc>=0) & (cc<size)
            free_idx = np.unique(rr[valid].astype(np.int64)*size + cc[valid].astype(np.int64))
            r = mid - np.round(hx/STEP)
            c = mid - np.round(hy/STEP)
            inside = (r>=0) & (r<size) & (c>=0) & (c<size)
            cell_idx = r[inside].astype(np.int64)*size + c[inside].astype(np.int64)
            occ_idx = np.unique(cell_idx)
            free_idx = np.setdiff1d(free_idx, occ_idx, assume_unique=True)
            flat = self.odds.reshape(-1)
            free = self.free_seen.reshape(-1)
            # 连续命中确认：未确认的命中累计值在未命中时衰减；已确认障碍不因偶尔漏检衰减，
            # 只由自由空间证据归零（odds<=0）撤销，避免建图闪烁或把真实墙体误判为空地
            flat_confirm = self.confirm.reshape(-1)
            hit_mask = np.zeros(flat_confirm.size, dtype=bool)
            hit_mask[occ_idx] = True
            active = (flat_confirm > 0) & (flat_confirm < CONFIRM_OBS) & ~hit_mask
            flat_confirm[active] -= 1
            if free_idx.size:
                flat[free_idx] = np.maximum(flat[free_idx]-1, -8)
                free[free_idx] = True
            if occ_idx.size:
                flat[occ_idx] = np.minimum(flat[occ_idx]+4, 12)
                if initial:
                    flat_confirm[occ_idx] = CONFIRM_MAX   # 首帧直接建立初始地图
                else:
                    weight = np.ones(occ_idx.size, dtype=np.int16)
                    if conf is not None:
                        strong = conf[inside] >= CONF_STRONG
                        if strong.any():
                            weight[np.searchsorted(occ_idx, cell_idx[strong])] = 2
                    flat_confirm[occ_idx] = np.minimum(flat_confirm[occ_idx]+weight, CONFIRM_MAX)
            flat_confirm[flat <= 0] = 0
            # 参考线段只对命中点写入一次，保持原有字典语义
            lines = self.lines
            hypot, dist, floor = math.hypot, math.dist, math.floor
            for i,(tx,ty) in enumerate(hits):
                if not (0<=r[i]<size and 0<=c[i]<size):
                    continue
                prev,nxt = hits[i-1],hits[(i+1)%n]
                dx,dy = nxt[0]-prev[0],nxt[1]-prev[1]
                norm = hypot(dx,dy)
                if .018 < norm < .48 and dist(prev,(tx,ty))<.28 and dist(nxt,(tx,ty))<.28:
                    key = floor(tx*5),floor(ty*5)
                    # Retain earlier references so small frame-to-frame errors don't accumulate.
                    lines.setdefault(key,(tx,ty,-dy/norm,dx/norm))
        else:
            hits = []
        self.hits = hits
        self._rows = None

    def rows(self):
        """缓存渲染用栅格文本行（'#' 障碍 '.' 空地 '?' 未知），高频 state 请求直接复用。"""
        if self._rows is None:
            observed = self.confirm >= CONFIRM_OBS
            obs = observed & (self.odds > 0)
            code = np.zeros(self.odds.shape, dtype=np.uint8)
            # 未确认的弱命中不遮挡已观测空地，避免单帧噪点在通道里形成假障碍或闪烁
            code[self.free_seen | (self.odds < 0)] = 2
            code[obs] = 1
            buf = CHARS[code].tobytes()
            side = code.shape[0]
            self._rows = [buf[i*side:(i+1)*side].decode('ascii') for i in range(side)]
        return self._rows

    def grid(self):
        # 返回可变副本交给 inflate 标记缓冲带，避免改动缓存行文本
        return [list(row) for row in self.rows()]
