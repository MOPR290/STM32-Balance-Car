"""Scan-based navigation and simulation. The board independently gates motion output."""
import math
import time
from collections import deque
from controller import (DT, TOLERANCE, V_MAX, W_MAX, DUAL_KHEAD, DUAL_KHEAD_D, bound,
                        clearance, dynamic_window, track, reverse_window, reverse_target)
from heading import HeadingPD
from planner import (N, MID, STEP, OPEN, OBS, walls, example, inflate, astar,
                     cell, crossed, metres, simplify)
from slam import Slam, advance, wrap
from incremental import DStarLite
from mission import Mission
from predictive import Tracker,mpc
from nav_ai import Supervisor, build_view
from escape import assess, choose_target, is_wide, ESC_TARGET_GAP, ESC_ROOM_MIN

# 主动脱困：360° 评估车体周围空间，前方吃紧或四周狭窄时主动驶向可达空地。
# 触发后至少冷却 TIGHT_HOLD 个控制拍，且离上次触发点不足 0.6m 时不重复评估
TIGHT_HOLD  = 15
TIGHT_SLOW  = 4          # 连续 4 拍（0.2s，20Hz 控制）低速逼近才判定为空间不足，过滤过弯瞬时减速
CTRL_DT     = .05        # 实时自主控制周期 20Hz：独立于 7Hz 雷达扫描，直接刷新偏航角速度指令
BLOCKED_HOLD= 3          # 连续 3 拍无可行速度才判定受阻，过滤零速摆动/定位抖动造成的单拍误报
ESC_MEM_TTL = 70         # 触发/失败位置在规划中的回避记忆时长（控制拍）
ESC_DONE    = .16        # 到达脱困空地的判定半径（米）


def laser(pose, closed, box=None):
    """Intersect 360 beams with the simulated world. Never pass truth to the estimator."""
    x,y,a=pose
    rects=[((MID-b-.5)*STEP-x,(MID-t+.5)*STEP-x,(MID-r-.5)*STEP-y,(MID-l+.5)*STEP-y)
           for t,l,b,r in walls(closed)]
    if box:
        bx,by=box
        rects.append((bx-.32-x,bx+.32-x,by-.32-y,by+.32-y))
    scan=[]
    for deg in range(360):
        angle=a-math.radians(deg)
        dx,dy=math.cos(angle),math.sin(angle)
        ix,iy=1/(dx or 1e-14),1/(dy or 1e-14)
        nearest=12.
        for left,right,bottom,top in rects:
            x0,x1=left*ix,right*ix
            y0,y1=bottom*iy,top*iy
            if ix<0:
                x0,x1=x1,x0
            if iy<0:
                y0,y1=y1,y0
            enter=max(x0,y0)
            if 0<enter<=min(x1,y1) and enter<nearest:
                nearest=enter
        if nearest<12:
            scan.append((deg,round(nearest*1000),150))
    return scan


class Navigation:
    def __init__(self, mode='sim', radius=.15, margin=0.):
        if mode not in ('sim','blind','scan') or not (.05<=radius<=.7 and 0<=margin<=.4):
            raise ValueError('参数无效')
        self.mode=mode
        self.limits=(V_MAX,W_MAX)
        self.radius,self.margin=radius,margin
        self.slam=Slam()
        if mode!='scan':
            self.slam.max_mid=MID
        self.truth=(0.,0.,0.)
        self.goal={'sim':[5.7,-5.7],'blind':[1.2,2.4],'scan':None}[mode]
        self.closed=False
        self.box=None
        self.path=[]
        self.velocity=(0.,0.)
        self.feedback=(0.,0.)
        self.history=deque(maxlen=1500)
        self.ticks=self.plans=self.stuck=0
        self.traveled=0.
        self.min_gap=math.inf
        self.status='waiting'
        self.out={}
        self.field=None
        self.grid=None
        self.new_hits=set()
        self.last_index=None
        self.restored=False
        self.mission=Mission()
        self.search=DStarLite()
        self.tracker=Tracker()
        self.heading=HeadingPD()
        self.heading_target=None
        self.heading_w=0.
        self._yaw_delta=None          # 上一拍航向误差 δ，用于差分计算 dδ/dt
        self._yaw_stamp=0.            # 上一拍 δ 的采样时刻（monotonic）
        self._ctrl_stamp=0.        # 上次实时控制刷新时刻（monotonic），用于 20Hz 节流
        self.heading_cmd=0.        # 点动转向的航向角指令（rad），初始 0°
        self.jog_pd=HeadingPD()
        self.jog_error=0.
        self.jog_w=0.
        self.jog_time=None
        self.dt=DT
        self.moving=[]
        self.odom=None
        self.controller='dwa'
        self.planner='astar'
        self.recovery=False
        self.ai=Supervisor()
        self._margin_scale=1.  # 临时放宽余量的比例（1 为正常）
        self._base_grid=None   # 膨胀前的原始栅格，用于放宽余量后重建
        self._wait=0           # 原地等待剩余帧数
        self._escape=None      # 转向脱离的临时小段目标（米）
        self._reverse=None     # 倒车脱困状态：{target, origin, span, reason}
        self._ai_travel=0.     # 上次恢复时的里程，用于判断真实前进后清零重试计数
        self._relax_from=None  # 放宽余量后开始计程的位姿，走出窄道一段距离后恢复余量
        self._supervise_depth=0
        self._tight_tick=-TIGHT_HOLD  # 上次主动避让的控制拍，防止短时间内反复触发
        self._tight_from=[0.,0.]      # 上次主动避让时的位姿，走出一段距离后解除冷却
        self._tight_slow=0            # 连续低速拍数（sim/live 通用）
        self._ctrl_calls=0            # control() 调用次数，sim/live 共用的时间基准
        self._blocked_n=0             # 连续 blocked 拍数（受阻防抖）
        self._escape_run=None         # 进行中的主动脱困任务：{target, origin, score, tick}
        self._escape_mem=[]           # 最近触发空间不足/脱困失败的位置记忆 [(x,y,到期控制拍,强度)]
        self._escape_fails=0          # 连续脱困未奏效次数，用于逐级提高目标标准
        self._last_wide=None          # 最近一次四周宽敞的位姿 [x,y]，脱困时可作为退路
        self.space=None               # 最近一次 360° 空间评估结果，供界面显示
        self._route_marks=[]  # 已串联进当前轨迹的途经点：[(坐标, 路径节点序号), ...]
        self._marks_path=None  # 标记所属的 path 对象；路径被其它分支重建后自动失效
        if mode!='scan':
            self.observe(laser(self.truth,False))

    def stop(self,reason):
        self.velocity=(0.,0.)
        self.feedback=(0.,0.)
        self.status=reason
        self.out={}
        self.heading.reset()
        self.heading_target=None
        self.heading_w=0.
        self._yaw_delta=None
        self._wait=0
        self._escape=None
        self._reverse=None
        self._margin_scale=1.
        self._relax_from=None
        self._blocked_n=0
        self._escape_run=None
        self._tight_slow=0

    def observe(self,points,predicted=None,odom=None,dt=DT,rpm=None):
        loops=self.slam.graph.loops
        self.odom=odom
        self.dt=dt
        recovering=self.slam.recover
        if not self.slam.update(points,predicted,odom,dt,rpm):
            self.stop(self.slam.status)
            self.path=[]
            self.moving=[]
            self.tracker=Tracker()
            return
        pose=self.slam.pose
        if recovering or loops!=self.slam.graph.loops:
            self.tracker=Tracker()
            self.mission.progress.clear()
            self.mission.via=None
            self.ai.reset(keep_alt=True)
        self.moving=self.tracker.update(self.slam.hits,dt)
        if loops!=self.slam.graph.loops:
            self.history=deque((f.pose for f in self.slam.graph.frames[:-1]),maxlen=1500)
            self.path=[]
        self.history.append(pose)
        if self.mode=='sim':
            # Prior walls are known. Additional objects are inserted only when sensed.
            if self.field is None:
                self.prior=example(self.closed)
                self.build([row[:] for row in self.prior])
            new=set()
            for x,y in self.slam.hits:
                r,c=MID-round(x/STEP),MID-round(y/STEP)
                if (2<=r<N-2 and 2<=c<N-2 and
                        all(OBS not in row[c-1:c+2] for row in self.prior[r-1:r+2])):
                    new.add((r,c))
            if new-self.new_hits:
                self.new_hits.update(new)
                grid=[row[:] for row in self.prior]
                for r,c in self.new_hits:
                    grid[r][c]=OBS
                self.build(grid)
        else:
            # 地图变化时重建距离场；原轨迹仍全程可通行则保留轨迹与途经点标记，
            # 不逐帧重规划，途经点切换也就能沿用串联轨迹平滑过弯（见 build(keep)）
            grid=self.slam.grid()
            if self._base_grid is None or grid!=self._base_grid:
                self.build(grid,keep=True)
        self.control()
        self._ctrl_stamp=time.monotonic()
        stalled=self.mission.stalled(pose,self.velocity)
        if (stalled and self.status in ('running','preview') and
                (self.mode!='scan' or getattr(self,'following',False))):
            if self.recovery and self.mission.alternate(self):
                self.velocity=self.out['v'],self.out['w']
            elif self.ai.enabled:
                if not self.supervise('stalled'):
                    self.stop('blocked')
            elif self.recovery:
                self.stop('blocked')

    def build(self,grid,keep=False):
        if keep and self._path_open(grid):
            # 新地图只在别处多看到空地/未知区：轨迹和 _route_marks 继续有效，不重规划
            self._base_grid=[row[:] for row in grid]
            self.field=inflate(grid,self.radius+self.margin*self._margin_scale)
            self.grid=grid
            return
        self._base_grid=[row[:] for row in grid]
        self.field=inflate(grid,self.radius+self.margin*self._margin_scale)
        self.grid=grid
        self.path=[]

    def _path_open(self,grid):
        """原轨迹的每一段是否仍全部落在新地图的可通行格内。"""
        if len(self.path)<2:
            return False
        n=len(grid)
        mid=self.slam.mid
        for a,b in zip(self.path,self.path[1:]):
            try:
                ra,ca=cell(a,mid)
                rb,cb=cell(b,mid)
            except ValueError:
                return False
            if not (0<=ra<n and 0<=ca<n and 0<=rb<n and 0<=cb<n):
                return False
            for i,j in crossed((ra,ca),(rb,cb)):
                if not (0<=i<n and 0<=j<n) or grid[i][j]!=OPEN:
                    return False
        return True

    def route(self,comfort=.35,weight=1.,simplify_comfort=.30,grid=None,field=None,goal_cell=None):
        """按给定代价/简化参数计算到目标的路线（米）；不可规划时返回空列表。"""
        pose=self.slam.pose
        mid=self.slam.mid
        grid=self.grid if grid is None else grid
        field=self.field if field is None else field
        start=cell(pose[:2],mid)
        goal=cell(self.goal,mid) if goal_cell is None else goal_cell
        if not grid or grid[start[0]][start[1]]!=OPEN or grid[goal[0]][goal[1]]!=OPEN:
            return []
        via=cell(self.mission.via,mid) if self.mission.via else None
        if via and grid[via[0]][via[1]]!=OPEN:
            via=None
        if self.planner=='dstar':
            route=self.search.solve(grid,via or start,goal)
        else:
            route=astar(grid,via or start,goal,field,comfort=comfort,weight=weight)[0]
        nodes=simplify(grid,route,field,comfort=simplify_comfort)
        if via and nodes:
            prefix=astar(grid,start,via,field)[0]
            nodes=simplify(grid,prefix,field)[:-1]+nodes if prefix else []
        return [metres(p,mid) for p in nodes]

    def _leg(self,start,goal,comfort,weight,simplify_comfort,grid,field):
        """单段规划：返回简化后的米制节点列表。"""
        if self.planner=='dstar':
            route=self.search.solve(grid,start,goal)
        else:
            route=astar(grid,start,goal,field,comfort=comfort,weight=weight)[0]
        if not route:
            return []
        return [metres(p,self.slam.mid) for p in simplify(grid,route,field,comfort=simplify_comfort)]

    def route_chain(self,comfort=.35,weight=1.,simplify_comfort=.30,grid=None,field=None):
        """把当前目标和队列中的途经点依次串联成一条轨迹。

        返回 (轨迹, 途经点标记)，标记为 [(途经点坐标, 节点序号), ...]；某个途经点被占或
        不可达时只串联到它之前的可达点，剩余途经点留在队列里由后续重新规划处理。
        """
        pose=self.slam.pose
        mid=self.slam.mid
        grid=self.grid if grid is None else grid
        field=self.field if field is None else field
        if not grid or self.goal is None:
            return [],[]
        start=cell(pose[:2],mid)
        if grid[start[0]][start[1]]!=OPEN:
            return [],[]
        n=len(grid)
        targets=[]
        for point in [self.goal]+list(self.mission.queue):
            try:
                q=cell(point,mid)
            except ValueError:
                break
            if not (0<=q[0]<n and 0<=q[1]<n) or grid[q[0]][q[1]]!=OPEN:
                break
            targets.append((list(point),q))
        if not targets:
            return [],[]
        path=[]
        marks=[]
        cur=start
        if self.mission.via:
            try:
                via=cell(self.mission.via,mid)
            except ValueError:
                via=None
            if via and 0<=via[0]<n and 0<=via[1]<n and grid[via[0]][via[1]]==OPEN:
                leg=self._leg(cur,via,comfort,weight,simplify_comfort,grid,field)
                if leg:
                    path=leg
                    cur=via
        for point,q in targets:
            leg=self._leg(cur,q,comfort,weight,simplify_comfort,grid,field)
            if not leg:
                break
            if path and path[-1]==leg[0]:
                leg=leg[1:]
            path.extend(leg)
            marks.append((point,len(path)-1))
            cur=q
        if not marks or len(path)<2:
            return [],[]
        return path,marks

    def _set_path(self,path,marks=None):
        self.path=path or []
        self._route_marks=list(marks) if marks else []
        self._marks_path=self.path

    def _active_marks(self):
        return self._route_marks if self._marks_path is self.path else []

    def _path_progress(self,pose):
        """车体在当前轨迹上的进度：(最近线段序号, 段内投影比例)。"""
        path=self.path
        if len(path)<2:
            return None
        x,y=pose[:2]
        best=math.inf
        found=None
        for i in range(len(path)-1):
            a,b=path[i],path[i+1]
            dx,dy=b[0]-a[0],b[1]-a[1]
            length=dx*dx+dy*dy
            t=0. if length<=1e-12 else max(0.,min(1.,((x-a[0])*dx+(y-a[1])*dy)/length))
            qx,qy=a[0]+t*dx,a[1]+t*dy
            d=(x-qx)*(x-qx)+(y-qy)*(y-qy)
            if d<best:
                best=d
                found=(i,t)
        return found

    def _at_goal(self,pose):
        """当前目标是否已到达：欧氏容差，或串联轨迹上的途经点已被投影进度越过。"""
        if self.goal is None:
            return False
        if math.dist(pose[:2],self.goal)<=TOLERANCE:
            return True
        marks=self._active_marks()
        if not marks or math.dist(marks[0][0],self.goal)>1e-6:
            return False
        index=marks[0][1]
        if index>=len(self.path)-1:
            return False   # 轨迹终点只按欧氏容差判断
        progress=self._path_progress(pose)
        if progress is None:
            return False
        seg,t=progress
        return seg>index or (seg==index and t>0.)

    def compute(self, pose=None, dt=None):
        pose = pose if pose is not None else self.slam.pose
        nearby=[p for p in self.slam.hits if math.dist(pose[:2],p)<1.35]
        # 实时自主模式：控制律 ω = k1·δ + k2·dδ/dt（δ 为期望航向减实际航向），直接下发
        # STM32 陀螺仪偏航环，不再套上位机航向角 PD，也不经 dynamic_window 的候选评分与转向加速度限幅
        direct_yaw=(self.mode=='scan' and getattr(self,'source',None)=='live' and bool(self.path))
        if direct_yaw:
            target=track(pose,self.path,self.feedback[0],self.limits)[0]
            self.heading_target=math.atan2(target[1]-pose[1],target[0]-pose[0])
        args=(pose,self.feedback,self.path,self.field,self.radius,
              self.margin*self._margin_scale,nearby,self.limits,self.moving)
        out=(mpc(*args,pitch=self.odom[2] if self.odom else 0.) if self.controller=='mpc'
             else dynamic_window(*args,command=self.velocity))
        if direct_yaw:
            delta=wrap(self.heading_target-pose[2])
            now=time.monotonic()
            elapsed=now-self._yaw_stamp if dt is None else dt
            rate=0.
            if self._yaw_delta is not None and .02<=elapsed<=.5:
                rate=wrap(delta-self._yaw_delta)/elapsed   # dδ/dt，跨 ±π 时先环绕
            # 只有有效周期才刷新差分基准，避免同一控制拍内的重试把 dt 拉到极小导致微分尖峰
            if self._yaw_delta is None or elapsed>=.02:
                self._yaw_delta=delta
                self._yaw_stamp=now
            wmax=self.limits[1]
            w=bound(DUAL_KHEAD*delta + DUAL_KHEAD_D*rate, -wmax, wmax)
            self.heading.error=delta
            self.heading.rate=rate
            self.heading_w=w
            out['w']=w
            out['reference'][1]=w
        return out

    def control(self):
        self._ctrl_calls+=1
        self.out={}
        if self.slam.status not in ('initial','tracking'):
            self.stop(self.slam.status)
            return
        if self.goal is None and self.mission.explore:
            if not self.mission.advance(self,False):
                self.stop('explored')
                return
        if self.goal is None:
            self.stop('choose')
            return
        pose=self.slam.pose
        mid=self.slam.mid
        while self._at_goal(pose):
            if self.ai.alt_goal:
                # 临时替代目标已到：原目标重新可通行则恢复，否则视为已到最近可达处
                original=list(self.ai.alt_goal)
                self.ai.alt_goal=None
                try:
                    oc=cell(original,mid)
                    reopened=self.grid[oc[0]][oc[1]]==OPEN
                except ValueError:
                    reopened=False
                if reopened and not self.mission.explore and math.dist(pose[:2],original)>TOLERANCE:
                    self.goal=original
                    self.ai.attempts=0
                    self.path=[]
                    continue
            self.ai.attempts=0
            if not self.mission.queue and not self.mission.explore:
                self.stop('arrived')
                return
            merge=False
            if not self.mission.explore and self.mission.queue:
                marks=self._active_marks()
                nxt=list(self.mission.queue[0])
                if (len(marks)>=2 and math.dist(marks[0][0],self.goal)<=1e-6
                        and math.dist(marks[1][0],nxt)<=1e-6):
                    merge=True   # 下一个途经点已在同一条串联轨迹上，继续跟踪剩余路径
            if not self.mission.advance(self,True,keep_path=merge):
                self.stop('explored')
                return
            if merge:
                self._route_marks=self._active_marks()[1:]
        if self._wait>0:
            self._wait-=1
            if self._wait>0:
                self.out=self._hold()
                self.velocity=(0.,0.)
                self.status='preview' if self.mode=='scan' else 'running'
                return
        # 脱困后真实前进了足够距离，清零受阻计数，让下一段路重新允许试错
        if self.ai.attempts and self.traveled-self._ai_travel>.35:
            self.ai.attempts=0
            self._escape_fails=0
        # 清理过期的脱困位置记忆；在四周宽敞处记下退路，供脱困时回退
        if self._escape_mem:
            self._escape_mem=[m for m in self._escape_mem if m[2]>self._ctrl_calls]
        if self.field is not None and is_wide(self.field,pose,self.radius):
            self._last_wide=[round(pose[0],2),round(pose[1],2)]
        # 主动脱困任务执行中：沿脱困路线驶向空地，到达或被堵后解除并继续原目标规划
        if self._escape_run and self._escape_control():
            return
        # 放宽余量穿过窄道后走出一段距离，恢复原来的安全余量（按位姿位移计，倒车同样适用）
        if self._margin_scale<1. and self._relax_from and math.dist(pose[:2],self._relax_from)>1.0:
            self._margin_scale=1.
            self._relax_from=None
            if self._base_grid is not None:
                self.build([row[:] for row in self._base_grid])
        if self._reverse:
            rev=self._reverse
            if (math.dist(pose[:2],rev['target'])<.10 or
                    math.dist(pose[:2],rev['origin'])>rev['span']):
                self._reverse=None
                self.mission.via=None
                self.path=[]
            else:
                out=self._reverse_control(rev)
                if out is None or out['blocked'] or out['v']>.02:
                    self._reverse=None
                    self.path=[]
                else:
                    self.path=[[round(pose[0],2),round(pose[1],2)],list(rev['target'])]
                    self.out=out
                    self.velocity=(out['v'],out['w'])
                    self.status='preview' if self.mode=='scan' else 'running'
                    return
        start,goal=cell(pose[:2],mid),cell(self.goal,mid)
        if self.mission.via and math.dist(self.mission.via,pose[:2])<.17:
            self.mission.via=None
            self.path=[]
        if self.mission.explore and self.grid[goal[0]][goal[1]]!=OPEN:
            if not self.mission.advance(self,True):
                self.stop('explored')
                return
            goal=cell(self.goal,mid)
        if self._escape:
            if math.dist(pose[:2],self._escape)<.14:
                self._escape=None
            else:
                self.path=[list(pose[:2]),list(self._escape)]
        if not self.path and not self._escape:
            if self.grid[start[0]][start[1]]!=OPEN:
                if self.supervise('start'):
                    return
                self.stop('start')
                return
            if self.grid[goal[0]][goal[1]]!=OPEN:
                if self.supervise('goal'):
                    return
                self.stop('goal')
                return
            self.plans+=1
            path,marks=self.route_chain()
            self._set_path(path,marks)
            if len(self.path)<2:
                self._set_path([])
                if self.supervise('unreachable'):
                    return
                self.stop('unreachable')
                return
        if self._tight_guard():
            return
        if len(self.path)<2:
            # 脱困/回退动作失败时可能已清空规划轨迹：先原地保持，下一圈扫描重新规划，
            # 避免无轨迹状态直接送进轨迹跟踪导致 compute() 抛 TypeError、传感器接口持续 400
            self.out=self._hold()
            self.velocity=(0.,0.)
            self.status='preview' if self.mode=='scan' else 'running'
            return
        self.out=self.compute()
        if self.out['blocked']:
            self._blocked_n+=1
            if self._blocked_n<BLOCKED_HOLD and not self.moving:
                # 静态障碍下单拍受阻多为车身零速前后摆动或定位抖动：先原地保持，
                # 连续受阻再判定；动态障碍真实逼近时（self.moving）仍立即等待
                self.out=self._hold()
                self.velocity=(0.,0.)
                self.status='preview' if self.mode=='scan' else 'running'
                return
            self._blocked_n=0
            if self.recovery and self.mission.alternate(self):
                pass
            elif self.supervise('blocked'):
                return
            else:
                self.stop('blocked')
                self.path=[]
                return
        else:
            self._blocked_n=0
        self.velocity=self.out['v'],self.out['w']
        self.status='preview' if self.mode=='scan' else 'running'

    def control_fast(self, now=None):
        """实时自主高频刷新：两次雷达扫描之间用当前偏航角速度外推车头朝向，
        按双向量循迹直接更新陀螺仪角速度指令，不改动 SLAM 位姿与规划状态。"""
        if (self.mode!='scan' or getattr(self,'source',None)!='live' or
                not getattr(self,'following',False) or self.status!='preview' or
                not self.path or self.field is None):
            return False
        now = time.monotonic() if now is None else now
        step = now - self._ctrl_stamp
        if step < CTRL_DT - 1e-6:
            return False
        self._ctrl_stamp = now
        x, y, a = self.slam.pose
        a = wrap(a + self.velocity[1] * min(step, .15))
        out = self.compute((x, y, a), step)
        if not out['blocked']:
            self.velocity = out['v'], out['w']
        return True

    # ---- 本地 AI 监督：受阻后换路试错，而不是第一次失败就停车 ----
    FALLBACK={
        'blocked':('replan','reverse','via_left','via_right','turn_away','wait','relax'),
        'stalled':('replan','reverse','via_left','via_right','turn_away','relax','wait'),
        'unreachable':('replan','relax','reverse'),
        'goal':('replan','relax'),
        'start':('reverse','relax','replan'),
        'tight':('escape','via_left','via_right','replan','turn_away','reverse','relax'),
    }

    def _act_escape(self,reason=None):
        """主动脱困：选可达空地或退路，规划路线并沿其驶出狭窄区域。"""
        if self.field is None or self.grid is None or self.goal is None:
            return False
        pose=self.slam.pose
        mid=self.slam.mid
        avoid=[(m[0],m[1],m[3]) for m in self._escape_mem]
        # 连续脱困失败时提高空地标准，避免在同样狭窄的区域来回打转
        gap_need=ESC_TARGET_GAP+(.05 if self._escape_fails>=2 else 0.)
        room_need=min(.95,ESC_ROOM_MIN+(.15 if self._escape_fails>=2 else 0.))
        pick=choose_target(self.field,self.grid,pose,self.radius,goal=self.goal,
                           avoid=avoid,mid=mid,min_gap=gap_need,min_room=room_need)
        target=pick['target'] if pick else None
        # 附近没有合格空地：退回到最近一次四周宽敞的位姿（已知安全点）
        if target is None and self._last_wide and math.dist(pose[:2],self._last_wide)>.35:
            target=list(self._last_wide)
        if target is None:
            return False
        q=cell(target,mid)
        self.mission.via=None
        self._escape=None
        self._reverse=None
        self._wait=0
        path=self.route(goal_cell=q)
        if len(path)<2:
            path=self.route(goal_cell=q,weight=0.,simplify_comfort=0.)
        if len(path)<2:
            return False
        self._set_path(path)
        out=self.compute()
        if out['blocked'] or abs(out['v'])+abs(out['w'])<=.01:
            self.path=[]
            return False
        self._escape_run=dict(target=[round(target[0],2),round(target[1],2)],
                              origin=[round(pose[0],2),round(pose[1],2)],
                              score=pick['score'] if pick else None,
                              room=pick['room'] if pick else None,
                              tick=self._ctrl_calls)
        self.plans+=1
        self.mission.recoveries+=1
        return self._ai_done(out)

    def _escape_control(self):
        """推进主动脱困任务：返回 True 表示本拍仍由脱困路径接管。"""
        run=self._escape_run
        if not run:
            return False
        pose=self.slam.pose
        if (math.dist(pose[:2],run['target'])<ESC_DONE or
                (len(self.path)>=2 and math.dist(pose[:2],self.path[-1])<ESC_DONE*.75)):
            # 已到空地：解除临时目标并清空路径，继续原目标重新规划
            self._escape_run=None
            self.path=[]
            self._tight_tick=self._ctrl_calls
            self._tight_slow=0
            return False
        out=self.compute()
        if out['blocked'] or abs(out['v'])+abs(out['w'])<=.01:
            # 脱困路线被新障碍堵住：记住该目标并交回监督器换下一动作
            self._escape_fails+=1
            self._escape_mem.append((run['target'][0],run['target'][1],
                                     self._ctrl_calls+ESC_MEM_TTL,1.))
            self._escape_run=None
            self.path=[]
            return False
        self.out=out
        self.velocity=(out['v'],out['w'])
        self.status='preview' if self.mode=='scan' else 'running'
        return True

    def _tight_guard(self):
        """360° 空间评估：前方吃紧或四周狭窄时，提前主动驶向附近空地脱困。

        与受阻恢复的区别：不等 compute() 返回 blocked 或车停死，在还有可行轨迹、
        但余量已经吃紧时触发；判定融合前向通道、四周平均开阔度与最近贴边距离，
        选目标时综合空地净距、周围开阔度、可达路径长度、朝向代价与失败位置记忆。
        """
        if not self.ai.enabled or self.field is None:
            return False
        if (self._escape or self._escape_run or self._reverse or self._wait>0 or
                self.mission.via):
            return False
        if self.mode=='scan' and not getattr(self,'following',False):
            return False
        # 连续低速逼近才判定为空间不足：过滤正常巡航与过弯瞬时减速，又早于 stalled
        self._tight_slow=self._tight_slow+1 if abs(self.velocity[0])<.12 else 0
        if self._tight_slow<TIGHT_SLOW:
            return False
        pose=self.slam.pose
        if (self._ctrl_calls-self._tight_tick<TIGHT_HOLD and
                math.dist(pose[:2],self._tight_from)<.6):
            return False
        space=assess(self.field,pose,self.radius)
        self.space={k:space[k] for k in ('tight','front','gap','room','best','best_offset')}
        if not space['tight']:
            return False
        if self.ai.attempts>=self.ai.MAX_ATTEMPTS:
            return False
        self._tight_tick=self._ctrl_calls
        self._tight_from=[round(pose[0],2),round(pose[1],2)]
        self._tight_slow=0
        # 记住本次触发的位置，脱困选目标时不再往这片狭窄区里钻
        self._escape_mem.append((round(pose[0],2),round(pose[1],2),
                                 self._ctrl_calls+ESC_MEM_TTL,.6))
        return self.supervise('tight')

    def ai_view(self,reason):
        """提取监督模型所需的当前状态视图。"""
        quality=1. if self.slam.status in ('initial','tracking') else 0.
        if self.slam.rms is not None:
            quality=min(quality,max(0.,1.-self.slam.rms/.062))
        if not self.slam.inliers and self.slam.count:
            quality=min(quality,.5)
        return build_view(self.grid,self.field,self.slam.pose,reason=reason,
                          goal=self.goal,path_len=len(self.path),attempts=self.ai.attempts,
                          plans=self.plans,moving=len(self.moving),explore=self.mission.explore,
                          quality=quality,stuck=self.stuck*DT,radius=self.radius)

    def _hold(self):
        pose=self.slam.pose
        return dict(v=0.,w=0.,reference=[0.,0.],target=[pose[0],pose[1]],error=0.,
                    candidates=0,accepted=0,prediction=[],peak_pitch=0.,blocked=False)

    def _ai_done(self,out):
        """记录一次成功恢复：接管当前输出并清空停顿计数。"""
        self.out=out
        self.velocity=out['v'],out['w']
        self.status='preview' if self.mode=='scan' else 'running'
        self.stuck=0
        self.mission.progress.clear()
        return True

    def supervise(self,reason):
        """受阻试错：本地监督模型先给动作，失败后按保守顺序逐个尝试，直到恢复或超出重试上限。"""
        if not self.ai.enabled or (self.mode=='scan' and not getattr(self,'following',False)):
            return False
        if self._supervise_depth>=4:
            return False
        view=self.ai_view(reason)
        decision=self.ai.decide(view)
        order=[decision['action']]
        for action in self.FALLBACK.get(reason,('replan',)):
            if action not in order:
                order.append(action)
        order.append('abort')
        self._supervise_depth+=1
        try:
            for action in order:
                if action=='abort':
                    ok=self._ai_abort(reason)
                    self.ai.record('abort',decision,ok)
                    if ok:
                        return True
                    continue
                if self.ai.attempts>=self.ai.MAX_ATTEMPTS:
                    break
                self.ai.attempts+=1
                self._ai_travel=self.traveled
                if action=='via_left':
                    ok=self._act_via(1)
                elif action=='via_right':
                    ok=self._act_via(-1)
                else:
                    ok=getattr(self,'_act_'+action)(reason)
                self.ai.record(action,decision,ok)
                if ok:
                    if action!=decision['action']:
                        # 模型首选未奏效、回退动作成功：界面显示实际执行的动作
                        self.ai.last=dict(decision,action=action,fallback=True)
                    return True
            ok=self._ai_abort(reason)
            if not ok:
                self.ai.record('abort',decision,False)
            return ok
        finally:
            self._supervise_depth-=1

    def _act_replan(self,reason=None):
        """换代价权重/放宽路径简化后重规划；仍不行时以原目标附近最近可达空地为临时目标。"""
        pose=self.slam.pose
        mid=self.slam.mid
        grid=self.grid
        if not grid:
            return False
        start=cell(pose[:2],mid)
        if grid[start[0]][start[1]]!=OPEN:
            return False
        goal_cell=cell(self.goal,mid)
        if grid[goal_cell[0]][goal_cell[1]]!=OPEN:
            return self._act_alt_goal(goal_cell)
        self._escape=None
        self._reverse=None
        self.plans+=1
        path,marks=self.route_chain(weight=0.,simplify_comfort=0.)
        if len(path)<2:
            path,marks=self.route_chain(comfort=.35,weight=.3,simplify_comfort=.15)
        if len(path)<2:
            return self._act_alt_goal(goal_cell)
        self._set_path(path,marks)
        out=self.compute()
        if out['blocked'] or abs(out['v'])+abs(out['w'])<=.01:
            return False
        return self._ai_done(out)

    def _act_alt_goal(self,goal_cell):
        """目标不可通行或不可达：改停到它附近最近的可达空地，到达后再尝试原目标。"""
        mid=self.slam.mid
        grid=self.grid
        n=len(grid)
        original=list(self.goal)
        self.mission.via=None
        for span in range(1,10):
            ring=[]
            for dr in range(-span,span+1):
                for dc in range(-span,span+1):
                    if max(abs(dr),abs(dc))!=span:
                        continue
                    r,c=goal_cell[0]+dr,goal_cell[1]+dc
                    if 0<=r<n and 0<=c<n and grid[r][c]==OPEN:
                        ring.append((math.hypot(dr,dc),(r,c)))
            for _,candidate in sorted(ring)[:6]:
                path=self.route(goal_cell=candidate)
                if len(path)<2:
                    continue
                self.ai.alt_goal=original
                self.goal=metres(candidate,mid)
                self._escape=None
                self._reverse=None
                self._set_path(path)
                self.plans+=1
                out=self.compute()
                if out['blocked'] or abs(out['v'])+abs(out['w'])<=.01:
                    self.ai.alt_goal=None
                    self.goal=original
                    continue
                return self._ai_done(out)
        self.ai.alt_goal=None
        self.goal=original
        return False

    def _act_relax(self,reason=None):
        """临时取消额外安全余量（保留车体半径），重建距离场后重新规划。"""
        if self.margin<=0 or self._margin_scale==0. or self._base_grid is None:
            return False
        old=self._margin_scale
        self._margin_scale=0.
        self.build([row[:] for row in self._base_grid])
        self._escape=None
        self._reverse=None
        self.plans+=1
        path,marks=self.route_chain()
        if len(path)<2:
            path,marks=self.route_chain(simplify_comfort=0.)
        if len(path)<2:
            self._margin_scale=old
            self.build([row[:] for row in self._base_grid])
            return False
        self._set_path(path,marks)
        out=self.compute()
        if out['blocked'] or abs(out['v'])+abs(out['w'])<=.01:
            self._margin_scale=old
            self.build([row[:] for row in self._base_grid])
            return False
        self._relax_from=list(self.slam.pose[:2])
        return self._ai_done(out)

    def _act_via(self,side):
        """向一侧绕行：在车侧/车后找可通行观察点，经该点绕到目标。"""
        if not self.goal or not self.grid:
            return False
        x,y,a=self.slam.pose
        mid=self.slam.mid
        grid=self.grid
        start=cell((x,y),mid)
        goal=cell(self.goal,mid)
        if grid[start[0]][start[1]]!=OPEN or grid[goal[0]][goal[1]]!=OPEN:
            return False
        old_via=self.mission.via
        for turn in (.8,1.15,1.55,2.0,2.5,2.9):
            b=a+turn*side
            p=(x+.6*math.cos(b),y+.6*math.sin(b))
            if max(map(abs,p))>mid*STEP:
                continue
            q=cell(p,mid)
            if q==start or grid[q[0]][q[1]]!=OPEN:
                continue
            if old_via and math.dist(p,old_via)<.28:
                continue
            if not all(grid[i][j]==OPEN for i,j in crossed(start,q)):
                continue
            route=astar(grid,q,goal,self.field)[0]
            if not route:
                continue
            nodes=simplify(grid,route,self.field)
            path=[metres(start,mid),metres(q,mid)]+[metres(r,mid) for r in nodes[1:]]
            self.mission.via=metres(q,mid)
            self._escape=None
            self._reverse=None
            self._set_path(path)
            out=self.compute()
            if not out['blocked'] and abs(out['v'])+abs(out['w'])>.01:
                self.mission.recoveries+=1
                self.plans+=1
                return self._ai_done(out)
        self.mission.via=old_via
        return False

    def _act_turn_away(self,reason=None):
        """原地转向最空旷的方向并驶出一小段，脱离受阻姿态后下一帧重新规划。"""
        if self.field is None:
            return False
        x,y,a=self.slam.pose
        best=None
        for k in range(8):
            b=a+k*math.pi/4
            clear=min(clearance(self.field,x+.1*j*math.cos(b),y+.1*j*math.sin(b))
                      for j in range(1,6))-self.radius
            if clear<.05:
                continue
            score=clear-.05*math.cos(k*math.pi/4)
            if best is None or score>best[0]:
                best=(score,b,(x+.5*math.cos(b),y+.5*math.sin(b)))
        if best is None:
            return False
        _,_,p=best
        self._escape=[round(p[0],2),round(p[1],2)]
        self._reverse=None
        self.mission.via=None
        self.path=[[round(x,2),round(y,2)],self._escape]
        out=self.compute()
        if out['blocked'] or abs(out['v'])+abs(out['w'])<=.01:
            self._escape=None
            return False
        return self._ai_done(out)

    def _reverse_control(self,rev):
        """按当前位姿与反馈计算倒车控制指令；实时模式下由航向 PD 对准车尾目标方位。"""
        pose=self.slam.pose
        nearby=[p for p in self.slam.hits if math.dist(pose[:2],p)<1.35]
        heading_w=None
        if self.mode=='scan' and getattr(self,'source',None)=='live':
            b=math.atan2(rev['target'][1]-pose[1],rev['target'][0]-pose[0])
            self.heading_target=wrap(b-math.pi)   # 车尾指向目标时的车头朝向
            heading_w=self.heading.update(self.heading_target,pose[2],self.dt)
            self.heading_w=heading_w
        return reverse_window(pose,self.feedback,rev['target'],self.field,self.radius,
                              0.,nearby,self.moving,self.limits,turn_ref=heading_w)

    def _act_reverse(self,reason=None):
        """倒车脱困：向车后较空旷的方向倒出一小段，换取规划空间后再重新寻路。"""
        if self.field is None or self.grid is None:
            return False
        pose=self.slam.pose
        nearby=[p for p in self.slam.hits if math.dist(pose[:2],p)<1.35]
        found=reverse_target(pose,self.grid,self.field,self.slam.mid,self.radius,
                             0.,nearby,self.moving,self.limits)
        if found is None:
            return False
        target,_=found
        self._reverse=dict(target=list(target),origin=[round(pose[0],2),round(pose[1],2)],
                           span=max(.30,math.dist(pose[:2],target)+.18),reason=reason)
        self._escape=None
        self._wait=0
        self.mission.via=None
        self.path=[]
        self.mission.recoveries+=1
        self.plans+=1
        out=self._reverse_control(self._reverse)
        if out is None or out['blocked'] or out['v']>.02:
            self._reverse=None
            self.path=[]
            return False
        return self._ai_done(out)

    def _act_wait(self,reason=None):
        """原地等待新扫描：动态障碍离开或实时雷达更新后通路可能恢复。"""
        if self.mode=='sim' and not self.moving:
            return False   # 静态仿真地图不会因等待而变化
        self._escape=None
        self._reverse=None
        self._wait=12 if self.mode=='sim' else 8
        self.out=self._hold()
        self.velocity=(0.,0.)
        self.status='preview' if self.mode=='scan' else 'running'
        self.stuck=0
        return True

    def _ai_abort(self,reason=None):
        """放弃当前目标：任务队列还有下一个目标就切换，否则交还调用方停车。"""
        if not self.mission.queue:
            return False
        self.ai.aborted+=1
        self.ai.reset()
        self.mission.retries=0
        self.mission.via=None
        self.mission.progress.clear()
        self._escape=None
        self._reverse=None
        self._relax_from=None
        self._wait=0
        self._margin_scale=1.
        self.goal=self.mission.queue.pop(0)
        self.path=[]
        self.control()
        return self.status in ('running','preview')

    def step(self):
        if self.mode=='scan' or self.status!='running':
            return
        v,w=self.velocity
        self.feedback=(v,w)
        self.truth=advance(self.truth,v,w,DT)
        self.ticks+=1
        self.traveled+=v*DT
        # Slightly biased simulated odometry seeds ICP, but does not determine the pose.
        predicted=advance(self.slam.pose,v*1.018,w*.99,DT)
        scan=laser(self.truth,self.closed,self.box)
        gap=min((p[1] for p in scan),default=0)/1000-self.radius
        self.min_gap=min(self.min_gap,gap)
        if gap<0:
            self.stop('collision')
            return
        self.observe(scan,predicted if self.mode=='sim' else None)
        self.stuck=self.stuck+1 if abs(v)<.015 else 0
        if self.stuck>45 and self.status=='running':
            if not self.supervise('stalled'):
                self.stop('blocked')

    def _ai_clear(self):
        """新目标/切换策略时清空监督器的瞬态状态与临时放宽的余量。"""
        self.ai.reset()
        self._escape=None
        self._reverse=None
        self._relax_from=None
        self._wait=0
        self._margin_scale=1.
        self._tight_tick=-TIGHT_HOLD
        self._tight_slow=0
        self._blocked_n=0
        self._escape_run=None
        self._escape_mem=[]
        self._escape_fails=0
        self._last_wide=None
        self.space=None

    def change(self,action,value):
        self.stuck=0
        if action=='strategy':
            if value['planner'] not in ('astar','dstar') or value['controller'] not in ('dwa','mpc'):
                raise ValueError('未知算法')
            self.planner=value['planner']
            self.controller=value['controller']
            self.recovery=value.get('recovery') is True
            if 'ai' in value:
                self.ai.enabled=bool(value['ai'])
            self.mission.via=None
            self._ai_clear()
            self.path=[]
            self.control()
            return
        if action in ('explore','append','clear','home'):
            if self.slam.status not in ('initial','tracking'):
                raise ValueError('等待定位')
            if action=='append':
                q=cell(value,self.slam.mid)
                if len(self.mission.queue)>=32 or self.grid[q[0]][q[1]]!=OPEN:
                    raise ValueError('请选通行空地，最多追加 32 个目标')
                if self.goal is None or self.status=='arrived' or self.mission.explore:
                    self.goal=metres(q,self.slam.mid)
                    self.mission=Mission()
                    self._ai_clear()
                else:
                    self.mission.queue.append(metres(q,self.slam.mid))
            else:
                if action=='explore' and self.mode=='sim':
                    raise ValueError('请先切到无底图仿真或雷达建图')
                self.mission=Mission()
                self.goal=[0.,0.] if action=='home' else None
                self.mission.explore=action=='explore'
                self._ai_clear()
            self.path=[]
            self.control()
            return
        if action=='goal':
            self.goal=metres(cell(value,self.slam.mid),self.slam.mid)
            self.mission=Mission()
            self._ai_clear()
            self.path=[]
            self.control()
        elif action=='gate' and self.mode=='sim':
            if not self.closed and 1.5<self.truth[0]<2.9 and -3.2<self.truth[1]<-.4:
                raise ValueError('模拟车在门区，请驶离后再关门')
            self.closed=not self.closed
            self.field=None
            self.new_hits.clear()
            self.observe(laser(self.truth,self.closed,self.box))
        elif action=='box' and self.mode=='sim':
            box=metres(cell(value)) if value is not None else None
            if box and (math.dist(box,self.truth[:2])<self.radius+self.margin+.8 or
                        self.prior[cell(box)[0]][cell(box)[1]]!=OPEN):
                raise ValueError('请放在离车辆更远的空地')
            self.box=box
            self.new_hits.clear()
            self.field=None
            self.observe(laser(self.truth,self.closed,self.box))
        else:
            raise ValueError('无效操作')

    def jog_step(self, direction):
        """点动左/右转按一次：航向角指令加/减 45°（逆时针为正）。"""
        self.heading_cmd=wrap(self.heading_cmd+(math.pi/4 if direction=='L' else -math.pi/4))
        self.jog_pd.reset()
        self.jog_error=0.
        self.jog_w=0.
        return self.heading_cmd

    def jog_heading(self, dt):
        """用激光雷达真实车头朝向做航向 PD，输出 Z 轴角速度指令（rad/s）。"""
        self.jog_w=self.jog_pd.update(self.heading_cmd,self.slam.pose[2],dt)
        self.jog_error=self.jog_pd.error
        return self.jog_w

    def read_scan(self,index,points,odom=None,dt=DT,rpm=None):
        if self.mode!='scan' or not isinstance(points,list) or len(points)>8192:
            raise ValueError('无效扫描')
        if self.last_index is not None and index<=self.last_index:
            self.stop('sequence')
            self.slam.status='sequence'
            self.path=[]
            return
        self.last_index=index
        self.feedback=(min(self.limits[0],max(-self.limits[0],odom[0])),
                       min(self.limits[1],max(-self.limits[1],odom[1]))) if odom else self.velocity
        # 蓝牙遥测中断没有里程计时，用已下发的速度指令做一步预测作为 ICP 初值，
        # 避免转弯时从上一帧位姿硬匹配导致定位丢失（地图仍在时继续导航）
        predicted=None if odom else advance(self.slam.pose,*self.feedback,dt)
        self.observe(points,predicted,odom=odom,dt=dt,rpm=rpm)

    def state(self):
        particles=self.slam.amcl
        auto=getattr(self,'following',False) and self.heading_target is not None
        return dict(status=self.status,pose=self.slam.pose,goal=self.goal,path=self.path,
                    mission=self.mission.state(),moving=self.moving,odom=self.odom,
                    strategy=dict(planner=self.planner,controller=self.controller,recovery=self.recovery,
                                  ai=self.ai.enabled,relaxed=self._margin_scale<1.,waiting=self._wait>0,
                                  reversing=self._reverse is not None,
                                  escaping=self._escape_run is not None,
                                  escape_target=self._escape_run['target'] if self._escape_run else None,
                                  repairs=self.search.repairs,expanded=self.search.expanded,
                                  particles=len(particles.particles) if particles else 0,
                                  fused=self.slam.fused,deskew=self.slam.compensated),
                    ai=self.ai.state(),
                    map_info=dict(frames=len(self.slam.graph.frames),loops=self.slam.graph.loops,
                                  correction=self.slam.graph.correction,restored=self.restored,
                                  quality=self.slam.quality,localized=self.slam.status in ('initial','tracking'),
                                  distance=self.slam.graph.frames[-1].distance if self.slam.graph.frames else 0),
                    mode=self.mode,radius=self.radius,margin=self.margin,resolution=STEP,space=self.space,
                    heading=dict(target=self.heading_target if auto else self.heading_cmd,
                                 cmd=self.heading_cmd,
                                 error=self.heading.error if auto else self.jog_error,
                                 rate=self.heading.rate if auto else self.jog_pd.rate,
                                 w=self.heading_w if auto else self.jog_w,
                                 kp=self.heading.kp,kd=self.heading.kd,
                                 mode='auto' if auto else 'jog'),
                    history=list(self.history),control=self.out,velocity=self.velocity,
                    closed=self.closed,box=self.box,steps=self.ticks,plans=self.plans,
                    traveled=self.traveled,frames=self.slam.count,rms=self.slam.rms,
                    inliers=self.slam.inliers,tracking=self.slam.status,
                    grid=[''.join(row) for row in self.grid] if self.grid else [],
                    occupancy=list(self.slam.rows()),
                    position_error=math.dist(self.truth[:2],self.slam.pose[:2]) if self.mode!='scan' else None,
                    goal_distance=math.dist(self.goal,self.slam.pose[:2]) if self.goal else None,
                    min_gap=self.min_gap if math.isfinite(self.min_gap) else None)
