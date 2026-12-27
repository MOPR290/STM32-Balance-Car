"""SE(2) EKF, motion compensation and adaptive Monte Carlo tracking on a saved occupancy map."""
import math
import random
import numpy as np
from posegraph import compose,relative,wrap
from planner import STEP


def motion(v,w,dt):
    half=w*dt*.5
    ds=v*dt*(math.sin(half)/half if half else 1.)
    return ds*math.cos(half),ds*math.sin(half),2*half


def deskew(points,v,w,rpm):
    """Express a clockwise rotating scan at the last ray's time (constant body twist)."""
    if not rpm or not 180<=rpm<=1200 or not points:
        return points
    out=[]
    for deg,mm,conf in points:
        if not 0<=deg<=360 or not 0<=mm<=65535:
            raise ValueError('雷达点越界')
        if not mm:
            continue
        a=-math.radians(deg)
        t=(deg/360.-1.)*60/rpm
        x,y,_=compose(motion(v,w,t),(mm*.001*math.cos(a),mm*.001*math.sin(a),0))
        out.append([(-math.degrees(math.atan2(y,x)))%360,min(65535,round(1000*math.hypot(x,y))),conf])
    return out


class PoseEKF:
    def __init__(self):
        self.p=[[.0004,0.,0.],[0.,.0004,0.],[0.,0.,.0001]]

    def predict(self,pose,odom,dt):
        x,y,a=pose
        predicted=compose(pose,motion(odom[0],odom[1],dt))
        f=((1,0,y-predicted[1]),(0,1,predicted[0]-x),(0,0,1))
        q=(.001,.001,.00045)
        self.p=[[sum(f[i][k]*self.p[k][l]*f[j][l] for k in range(3) for l in range(3))+
                 (dt*q[i] if i==j else 0.) for j in range(3)] for i in range(3)]
        return predicted

    def correct(self,prior,scan,rms):
        # Sequential scalar updates for diagonal scan measurement noise.
        x=list(prior)
        sigma=max(.003,min(.035,rms or .003))
        for k,r in enumerate((sigma**2,sigma**2,(sigma*.45)**2)):
            p=self.p
            gain=[row[k]/(p[k][k]+r) for row in p]
            e=scan[k]-x[k]
            if k==2:
                e=wrap(e)
            x=[a+g*e for a,g in zip(x,gain)]
            self.p=[[p[i][j]-gain[i]*p[k][j] for j in range(3)] for i in range(3)]
        x[2]=wrap(x[2])
        return tuple(x)


class AdaptiveMCL:
    """Local AMCL with a frozen likelihood field and KLD-limited resampling."""
    def __init__(self,odds):
        self.rng=random.Random(137)
        self.mid=len(odds)//2
        self.field={}
        kernel=[(i,j,math.exp(-.5*(i*i+j*j))) for i in range(-2,3) for j in range(-2,3)]
        for r,c in np.argwhere(np.asarray(odds)>0):
            for i,j,w in kernel:
                at=(int(r)+i,int(c)+j)
                self.field[at]=max(w,self.field.get(at,0))
        self.particles=[]
        self.center=None
        self.score=0.

    def update(self,predicted,scan):
        gauss=self.rng.gauss
        if not self.particles:
            self.particles=[(predicted[0]+gauss(0,.065),predicted[1]+gauss(0,.065),
                             wrap(predicted[2]+gauss(0,.038))) for _ in range(176)]
            self.center=predicted
        delta=relative(self.center,predicted)
        beams=scan[::max(1,len(scan)//40)]
        sample=[]
        weights=[]
        for particle in self.particles:
            x,y,a=compose(particle,delta)
            x+=gauss(0,.014)
            y+=gauss(0,.014)
            a=wrap(a+gauss(0,.009))
            c,s=math.cos(a),math.sin(a)
            likelihood=sum(self.field.get((self.mid-round((x+c*u-s*v)/STEP),
                                           self.mid-round((y+s*u+c*v)/STEP)),0.)
                           for u,v in beams)/max(1,len(beams))
            weights.append((likelihood+.02)**10)
            sample.append((x,y,a))
        self.score=max(weights)**.1-.02
        if self.score<.36:
            self.particles=[]
            return predicted
        total=sum(weights)
        x,y=[sum(p[k]*w for p,w in zip(sample,weights))/total for k in (0,1)]
        a=math.atan2(sum(math.sin(p[2])*w for p,w in zip(sample,weights)),
                     sum(math.cos(p[2])*w for p,w in zip(sample,weights)))
        self.center=(x,y,a)
        # KLD sampling with 99% normal quantile and bounded particle budget.
        occupied=set()
        updated=[]
        target=64
        for p in self.rng.choices(sample,weights=weights,k=240):
            updated.append(p)
            occupied.add((round(p[0]/.07),round(p[1]/.07),round(p[2]/.045)))
            k=len(occupied)-1
            if k:
                target=max(64,math.ceil(k/.30*(1-2/(9*k)+2.326*math.sqrt(2/(9*k)))**3))
            if len(updated)>=target:
                break
        self.particles=updated
        if math.hypot(x-predicted[0],y-predicted[1])>.13 or abs(wrap(a-predicted[2]))>.09:
            self.particles=[]
            return predicted
        return self.center
