"""Frontier selection, saved patrol queues and bounded local route recovery."""
from collections import deque
import math

from planner import OPEN, UNKNOWN, STEP, astar, cell, metres, simplify, crossed


def frontier(grid,occupancy,start,clearance,visited):
    """Choose a reachable observation point inside known free space near the unknown fringe."""
    n=len(grid)
    if grid[start[0]][start[1]]!=OPEN:
        return None
    directions=((1,0),(-1,0),(0,1),(0,-1))
    # Cast short rays from boundary cells back into known space to find safe staging cells.
    distance=math.ceil(clearance/STEP)+2
    votes={}
    for i,row in enumerate(occupancy):
        for j,value in enumerate(row):
            if value!=OPEN:
                continue
            for di,dj in directions:
                x,y=i-di,j-dj
                if not (0<=x<n and 0<=y<n and occupancy[x][y]==UNKNOWN):
                    continue
                for d in range(1,distance+4):
                    x,y=i+di*d,j+dj*d
                    if not (0<=x<n and 0<=y<n and occupancy[x][y]==OPEN):
                        break
                    if d>=distance and grid[x][y]==OPEN:
                        votes[x,y]=votes.get((x,y),0)+1
                        break
    if not votes:
        return None
    queue=deque([(start,0)])
    seen={start}
    best=None
    while queue:
        p,cost=queue.popleft()
        i,j=p
        if p in votes and cost>=5 and all(math.dist(p,v)>5 for v in visited):
            gain=sum(votes.get((i+a,j+b),0) for a in range(-4,5) for b in range(-4,5))
            candidate=(cost-2*min(16,gain),p)
            if gain>=3 and (not best or candidate<best):
                best=candidate
        for di,dj in directions:
            q=i+di,j+dj
            if (0<=q[0]<n and 0<=q[1]<n and q not in seen and grid[q[0]][q[1]]==OPEN):
                seen.add(q)
                queue.append((q,cost+1))
    return best[1] if best else None


class Mission:
    def __init__(self):
        self.queue=[]
        self.completed=0
        self.explore=False
        self.visited=[]
        self.retries=0
        self.recoveries=0
        self.via=None
        self.progress=deque(maxlen=32)

    def advance(self,nav,arrived,keep_path=False):
        if arrived:
            self.completed+=1
            if self.explore:
                self.visited.append(nav.goal)
            self.retries=0
            self.via=None
            self.progress.clear()
        if self.explore:
            s=nav.slam
            p=frontier(nav.grid,s.grid(),cell(s.pose[:2],s.mid),nav.radius+nav.margin,
                       [cell(x,s.mid) for x in self.visited[-64:]])
            nav.goal=metres(p,s.mid) if p else None
            self.explore=bool(p)
            keep_path=False
        elif self.queue:
            nav.goal=self.queue.pop(0)
        else:
            return False
        if not keep_path:
            nav.path=[]
        return bool(nav.goal)

    def stalled(self,pose,velocity):
        self.progress.append((pose,velocity))
        return (len(self.progress)==self.progress.maxlen and
                max(math.dist(p[:2],pose[:2]) for p,_ in self.progress)<.045 and
                max(abs(math.sin(p[2]-pose[2])) for p,_ in self.progress)<.18 and
                any(abs(v)+abs(w)>.01 for _,(v,w) in self.progress))

    def alternate(self,nav):
        """Try two distinct observation waypoints. No blind reversing or forced motor commands."""
        if self.retries>=2 or not nav.goal:
            return False
        x,y,a=nav.slam.pose
        mid=nav.slam.mid
        start=cell((x,y),mid)
        goal=cell(nav.goal,mid)
        for side in (1,-1):
            for turn in (1.1,1.8,2.4):
                b=a+turn*side
                p=(x+.65*math.cos(b),y+.65*math.sin(b))
                if max(map(abs,p))>mid*STEP or (self.via and math.dist(p,self.via)<.45):
                    continue
                q=cell(p,mid)
                if not all(nav.grid[i][j]==OPEN for i,j in crossed(start,q)):
                    continue
                route,_=astar(nav.grid,q,goal,nav.field)
                if not route:
                    continue
                via=metres(q,mid)
                nav.path=[metres(start,mid),via]+[metres(r,mid) for r in simplify(nav.grid,route,nav.field)[1:]]
                out=nav.compute()
                if not out['blocked'] and abs(out['v'])+abs(out['w'])>.01:
                    self.retries+=1
                    self.recoveries+=1
                    self.via=via
                    self.progress.clear()
                    nav.out=out
                    return True
        return False

    def state(self):
        return dict(queue=self.queue,completed=self.completed,explore=self.explore,visited=self.visited[-64:],
                    recoveries=self.recoveries,via=self.via)
