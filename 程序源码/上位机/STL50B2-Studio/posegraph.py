"""SE(2) keyframe graph, full-heading place retrieval and geometric verification."""
import math
from dataclasses import dataclass

BINS = 72
MAX_FRAMES = 1800


def wrap(a):
    return math.atan2(math.sin(a),math.cos(a))


def compose(p, d):
    c,s = math.cos(p[2]),math.sin(p[2])
    return p[0]+c*d[0]-s*d[1], p[1]+s*d[0]+c*d[1], wrap(p[2]+d[2])


def relative(a,b):
    c,s = math.cos(a[2]),math.sin(a[2])
    x,y=b[0]-a[0],b[1]-a[1]
    return c*x+s*y,c*y-s*x,wrap(b[2]-a[2])


def signature(scan):
    buckets=[[] for _ in range(BINS)]
    for x,y in scan:
        buckets[round(math.atan2(y,x)*BINS/math.tau)%BINS].append(math.hypot(x,y))
    return [sorted(b)[len(b)//2] if b else 0 for b in buckets]


@dataclass
class Frame:
    pose: tuple
    scan: list
    distance: float

    def __post_init__(self):
        self.key=signature(self.scan)
        self.ranges=sorted(self.key)


def _dot(a,b):
    return sum(x*y for x,y in zip(a,b))


def optimize(poses,edges,iterations=7):
    """Gauss-Newton on local-frame relative poses. Anchor node 0, solve sparse normal equations by PCG."""
    size=3*len(poses)
    for _ in range(iterations):
        rows=[]
        rhs=[0.]*size
        diag=[1e-7]*size
        for i,j,z,weight in edges:
            x,y,t=relative(poses[i],poses[j])
            c,s=math.cos(poses[i][2]),math.sin(poses[i][2])
            indices=(3*i,3*i+1,3*i+2,3*j,3*j+1,3*j+2)
            for jac,error,k in (((-c,-s,y,c,s,0),x-z[0],1),
                                ((s,-c,-x,-s,c,0),y-z[1],1),
                                ((0,0,-1,0,0,1),wrap(t-z[2]),4)):
                row=[(p,a) for p,a in zip(indices,jac) if p>=3 and a]
                w=weight*k
                rows.append((row,w))
                for p,a in row:
                    rhs[p]-=w*a*error
                    diag[p]+=w*a*a
        delta=[0.]*size
        r=rhs
        d=[v/h for v,h in zip(r,diag)]
        rr=_dot(r,d)
        for _ in range(min(size,350)):
            if rr<1e-15:
                break
            ad=[1e-7*v for v in d]
            for row,w in rows:
                v=w*sum(a*d[p] for p,a in row)
                for p,a in row:
                    ad[p]+=v*a
            alpha=rr/max(1e-24,_dot(d,ad))
            delta=[a+alpha*b for a,b in zip(delta,d)]
            r=[a-alpha*b for a,b in zip(r,ad)]
            z=[a/b for a,b in zip(r,diag)]
            old,rr=rr,_dot(r,z)
            d=[a+rr/old*b for a,b in zip(z,d)]
        for i in range(1,len(poses)):
            x,y,a=poses[i]
            dx,dy,da=delta[i*3:i*3+3]
            poses[i]=(x+dx,y+dy,wrap(a+da))
        if max(map(abs,delta))<1e-5:
            break
    return poses


def _match(reference, scan, yaw):
    # Independent reference, never use the live map to confirm a revisit.
    from slam import Slam
    ref=Slam()
    ref.integrate(reference)
    if len(ref.lines)<14:
        return None
    occupied={(round(x*8),round(y*8)) for x,y in reference}
    cloud=scan[::max(1,len(scan)//64)]
    best=(0,0.,0.,yaw)
    for angle in (yaw,yaw-.045,yaw+.045):
        c,s=math.cos(angle)*8,math.sin(angle)*8
        data=[(round(c*x-s*y),round(s*x+c*y)) for x,y in cloud]
        for u in range(-4,5):
            for v in range(-4,5):
                hits=sum((x+u,y+v) in occupied for x,y in data)
                if hits>best[0]:
                    best=hits,u/8,v/8,angle
    if best[0]<len(cloud)*.23:
        return None
    estimate=ref.align(scan,best[1:])
    if estimate is None or ref.rms>.045 or math.hypot(*estimate[:2])>.72:
        return None
    fraction=ref.inliers/len(scan[::max(1,len(scan)//120)])
    if fraction<.63:
        return None
    return fraction-ref.rms*2,estimate


class Graph:
    def __init__(self):
        self.frames=[]
        self.edges=[]
        self.loops=0
        self.last_loop=-100
        self.correction=0.

    def locate(self,scan,loop=False):
        if not self.frames or len(scan)<40:
            return None
        sig=signature(scan)
        if sum(bool(r) for r in sig)<42:
            return None
        ordered=sorted(sig)
        candidates=[]
        for i,f in enumerate(self.frames):
            if loop and self.frames[-1].distance-f.distance<6.:
                continue
            cost=sum(min(1.,abs(a-b)) for a,b in zip(f.ranges,ordered))/BINS
            if cost<.42:
                candidates.append((cost,i))
        scores=[]
        for _,i in sorted(candidates)[:16]:
            key=self.frames[i].key*2
            errors=[]
            for shift in range(BINS):
                cost=sum(min(1.,abs(v-key[k+shift])) for k,v in enumerate(sig))/BINS
                errors.append(cost)
            for shift,e in enumerate(errors):
                if e<.46 and e<=errors[shift-1] and e<errors[(shift+1)%BINS]:
                    scores.append((e,i,shift*math.tau/BINS))
        valid=[]
        for _,i,yaw in sorted(scores)[:9]:
            matched=_match(self.frames[i].scan,scan,yaw)
            if matched:
                quality,d=matched
                valid.append((quality,i,d,compose(self.frames[i].pose,d)))
        if not valid:
            return None
        valid.sort(reverse=True)
        quality,i,delta,pose=valid[0]
        for q,_,_,other in valid[1:]:
            if q>=quality-.075 and (math.dist(other[:2],pose[:2])>.32 or abs(wrap(other[2]-pose[2]))>.19):
                return None
        return i,delta,pose,quality

    def add(self,pose,scan,anchor=None):
        n=len(self.frames)
        distance=0.
        if n:
            prev=self.frames[-1]
            motion=relative(prev.pose,pose)
            length=math.hypot(*motion[:2])
            if not anchor and length<.36 and abs(motion[2])<.35:
                return False
            if n>=MAX_FRAMES:
                return False
            if anchor:
                self.edges.append((anchor[0],n,anchor[1],4.))
            else:
                self.edges.append((n-1,n,motion,1.))
            distance=prev.distance+(0. if anchor else length)
        self.frames.append(Frame(pose,scan,distance))
        if anchor or distance<6. or n-self.last_loop<10:
            return False
        match=self.locate(scan,True)
        if not match:
            return False
        i,d,fixed,_=match
        if math.dist(pose[:2],fixed[:2])>min(4.,.5+.08*distance) or abs(wrap(fixed[2]-pose[2]))>.45:
            return False
        self.edges.append((i,n,d,8.))
        updated=optimize([f.pose for f in self.frames],self.edges)
        self.correction=math.dist(updated[-1][:2],pose[:2])
        for frame,p in zip(self.frames,updated):
            frame.pose=p
        self.last_loop=n
        self.loops+=1
        return True
