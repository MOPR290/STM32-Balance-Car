"""Compact obstacle tracking and finite-horizon control for a balanced base."""
import math
from collections import deque
from controller import ACCEL, TURN_ACCEL, DT, track, bound, clearance, projection
from slam import advance


def clusters(hits):
    groups=[]
    for p in hits:
        if not groups or math.dist(groups[-1][-1],p)>.17:
            groups.append([])
        groups[-1].append(p)
    if len(groups)>1 and math.dist(groups[0][0],groups[-1][-1])<.17:
        groups[0]=groups.pop()+groups[0]
    for group in groups:
        if len(group)<4:
            continue
        x,y=(sum(values)/len(group) for values in zip(*group))
        r=max(math.hypot(u-x,v-y) for u,v in group)
        if .045<=r<=.62:
            yield x,y,r+.045,group


class Tracker:
    """One-to-one nearest prediction association, alpha-beta velocity estimates."""
    def __init__(self):
        self.items=[]
        self.references=deque(maxlen=4)

    def update(self,hits,dt):
        seen=[]
        if not .03<=dt<=.45:
            self.items=[]
            self.references.clear()
        # A partial view of a wall slides along the wall even when the wall is static.
        # Require displaced surface samples, not just a shifted cluster centroid.
        for x,y,r,group in clusters(hits):
            if len(self.references)>=3:
                old=self.references[0]
                overlap=sum((round(a*25),round(b*25)) in old for a,b in group)
                if overlap>=.55*len(group):
                    continue
            seen.append((x,y,r))
            if len(seen)==64:
                break
        self.references.append({(round(x*25)+i,round(y*25)+j) for x,y in hits
                                for i in (-1,0,1) for j in (-1,0,1)})
        prev=self.items
        self.items=[]
        pairs=[]
        for i,(x,y,r,v,w,n,miss) in enumerate(prev):
            for j,(a,b,size) in enumerate(seen):
                error=math.hypot(a-x-dt*v,b-y-dt*w)
                if error<min(.45,.08+1.6*dt) and abs(size-r)<.14:
                    pairs.append((error+abs(size-r),i,j))
        used,matched=set(),set()
        for _,i,j in sorted(pairs):
            if i in used or j in matched:
                continue
            used.add(i)
            matched.add(j)
            x,y,r,v,w,n,_=prev[i]
            a,b,size=seen[j]
            dx,dy=a-x-v*dt,b-y-w*dt
            self.items.append((a-.2*dx,b-.2*dy,size,v+.32*dx/dt,w+.32*dy/dt,n+1,0))
        for i,(x,y,r,v,w,n,miss) in enumerate(prev):
            if i not in used and n>=3 and miss<2:
                self.items.append((x+dt*v,y+dt*w,r,v,w,n,miss+1))
        self.items.extend((*det,0.,0.,1,0) for j,det in enumerate(seen) if j not in matched)
        return [(x,y,r,v,w) for x,y,r,v,w,n,_ in self.items if n>=3 and .15<math.hypot(v,w)<2.5]


def pendulum(theta,rate,accel,dt=DT,height=.22):
    """Inverted pendulum with an approximate closed-loop pitch servo."""
    step=dt/5
    for _ in range(5):
        rate+=step*((9.81*math.sin(theta)-accel*math.cos(theta))/height-135*theta-16*rate)
        theta+=step*rate
    return theta,rate


def mpc(pose,current,path,field,radius,margin,nearby,limits,moving=(),pitch=0.,turn_ref=None):
    """Two-block direct shooting. Apply only the first velocity, re-solve at every scan."""
    if len(path) < 2:
        return dict(v=0., w=0., reference=[0., 0.], target=list(pose[:2]), error=0.,
                    candidates=0, accepted=0, prediction=[], peak_pitch=0., blocked=True)
    target,_,error,rv,rw=track(pose,path,current[0],limits)
    vmax,wmax=limits
    if turn_ref is not None:
        rw=bound(turn_ref,-wmax,wmax)
    choice=None
    best=math.inf
    # 与 dynamic_window 相同：起点已在安全余量内时只要求不继续恶化，
    # 过滤零速摆动/定位抖动导致的净距在 margin 边缘来回穿越
    x0,y0=pose[:2]
    start_gap=clearance(field,x0,y0)-radius
    for a,b in nearby:
        start_gap=min(start_gap,math.hypot(a-x0,b-y0)-radius)
    floor=min(margin,start_gap)
    tested=accepted=0
    for dv,dw in ((0,0),(-.09,0),(-.3,0),(0,.44),(0,-.44),(-.12,.8),(-.12,-.8)):
        for tv,tw in ((0,0),(-.15,0),(0,.42),(0,-.42)):
            tested+=1
            trajectory=[]
            state=pose
            v,w=current
            angle,rate=math.radians(pitch),0.
            cost=peak=0.
            # 与 dynamic_window 一致：前向视野须覆盖满速制动过程（1.0 m/s 需 25 拍减速），
            # 原来 21 拍内刹不到零的候选全部被否决，MPC 只能以 0.04 m/s 蠕动、每几拍停顿。
            for k in range(40):
                if k in (0,4):
                    if k==0:
                        u,z=rv+dv,rw+dw
                    else:
                        *_,u,z=track(state,path,v,limits)
                        u,z=u+tv,z+tw
                    u,z=bound(u,0,vmax),bound(z,-wmax,wmax)
                if k>=10:
                    u=z=0.
                prev=v
                v+=bound(u-v,-ACCEL*DT,ACCEL*DT)
                w+=bound(z-w,-TURN_ACCEL*DT,TURN_ACCEL*DT)
                if k==0:
                    first=(v,w)
                angle,rate=pendulum(angle,rate,(v-prev)/DT)
                peak=max(peak,abs(angle))
                if peak>math.radians(9) or abs(v*w)>.75:
                    break
                state=advance(state,v,w,DT)
                x,y=state[:2]
                gap=clearance(field,x,y)-radius
                for a,b in nearby:
                    gap=min(gap,math.hypot(a-x,b-y)-radius)
                t=DT*(1+k)
                for a,b,size,vx,vy in moving:
                    gap=min(gap,math.hypot(a+t*vx-x,b+t*vy-y)-size-radius-.06*t)
                if gap<floor+abs(v)*DT/2:
                    break
                trajectory.append((x,y))
                if k<10:
                    deviation=min(math.dist((x,y),projection((x,y),a,b)) for a,b in zip(path,path[1:]))
                    cost+=(1.2*deviation**2+.65*(v-rv)**2+.13*(w-rw)**2+
                           2*angle**2+.13*math.dist((x,y),target)+max(0,margin+.12-gap))
                elif abs(v)+abs(w)<1e-6:
                    accepted+=1
                    if cost<best:
                        best=cost
                        choice=(*first,trajectory,math.degrees(peak))
                    break
    if choice is None:
        # 所有运动候选都被否决时，若原地保持不使净距继续恶化（贴近障碍、零速摆动），
        # 给出原地保持而不是 blocked，避免摆动半个周期就反复报“没有可行速度”
        hold=[(x0,y0)]
        ok=start_gap>=floor-1e-9
        for k in range(1,20):
            t=DT*(1+k)
            for a,b,size,vx,vy in moving:
                if math.hypot(a+t*vx-x0,b+t*vy-y0)-size-radius-.06*t<floor:
                    ok=False
                    break
            if not ok:
                break
            hold.append((x0,y0))
        if ok:
            choice=(0.,0.,hold,0.)
    v,w,prediction,tilt=choice or (0.,0.,[],None)
    return dict(v=v,w=w,reference=[rv,rw],target=target,error=error,candidates=tested,
                accepted=accepted,prediction=prediction,peak_pitch=tilt,blocked=choice is None)
