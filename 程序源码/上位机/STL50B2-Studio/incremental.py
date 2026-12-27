"""D* Lite with lazy heap removal, 8-connected octile metric and corner clearance."""
import heapq
import math
from planner import MOVES, OPEN


def distance(a,b):
    x,y=abs(a[0]-b[0]),abs(a[1]-b[1])
    return max(x,y)+.4142135623730951*min(x,y)


class DStarLite:
    def __init__(self):
        self.goal=None
        self.n=0
        self.reset_count=self.repairs=self.expanded=0

    def _key(self,p):
        v=min(self.g.get(p,math.inf),self.rhs.get(p,math.inf))
        return round(v+distance(self.start,p)+self.km,9),round(v,9)

    def _neighbors(self,p):
        r,c=p
        for dr,dc,w in MOVES:
            x,y=r+dr,c+dc
            if (0<=x<self.n and 0<=y<self.n and self.grid[x][y]==OPEN
                    and (not dr or not dc or self.grid[x][c]==self.grid[r][y]==OPEN)):
                yield (x,y),w

    def _update(self,p):
        if p!=self.goal:
            best=math.inf
            if self.grid[p[0]][p[1]]==OPEN:
                for q,w in self._neighbors(p):
                    best=min(best,self.g.get(q,math.inf)+w)
            if best==math.inf:
                self.rhs.pop(p,None)
            else:
                self.rhs[p]=best
        self.queued.pop(p,None)
        if self.rhs.get(p,math.inf)!=self.g.get(p,math.inf):
            k=self._key(p)
            self.queued[p]=k
            heapq.heappush(self.heap,(k,p))

    def solve(self,grid,start,goal):
        n=len(grid)
        if grid[start[0]][start[1]]!=OPEN or grid[goal[0]][goal[1]]!=OPEN:
            return []
        rows=[''.join(r) for r in grid]
        if self.goal!=goal or self.n!=n:
            self.start,self.goal,self.n,self.grid=start,goal,n,rows
            self.reset_count+=1
            self.km=0.
            self.g,self.rhs,self.queued,self.heap={},{goal:0.},{},[]
            self._update(goal)
        else:
            self.km+=distance(self.start,start)
            self.start=start
            old,self.grid=self.grid,rows
            touched=set()
            for r,(a,b) in enumerate(zip(old,rows)):
                if a==b:
                    continue
                for c,(x,y) in enumerate(zip(a,b)):
                    if (x==OPEN)!=(y==OPEN):
                        for i in range(max(0,r-1),min(n,r+2)):
                            for j in range(max(0,c-1),min(n,c+2)):
                                touched.add((i,j))
            if touched:
                self.repairs+=1
            for p in touched:
                self._update(p)
            if len(self.heap)>4*len(self.queued)+128:
                self.heap=[(k,p) for p,k in self.queued.items()]
                heapq.heapify(self.heap)
        self.expanded=0
        while self.heap:
            if self.heap[0][0]>=self._key(start) and self.rhs.get(start)==self.g.get(start):
                break
            key,u=heapq.heappop(self.heap)
            if self.queued.get(u)!=key:
                continue
            del self.queued[u]
            self.expanded+=1
            if key<self._key(u):
                self._update(u)
                continue
            if self.g.get(u,math.inf)>self.rhs.get(u,math.inf):
                self.g[u]=self.rhs[u]
            else:
                self.g.pop(u,None)
                self._update(u)
            for p,_ in self._neighbors(u):
                self._update(p)
        if start not in self.g:
            return []
        path=[start]
        while path[-1]!=goal:
            p=path[-1]
            _,next_cell=min(((w+self.g.get(q,math.inf),q) for q,w in self._neighbors(p)),
                            default=(math.inf,None))
            if self.g.get(next_cell,math.inf)>=self.g.get(p,math.inf):
                return []
            path.append(next_cell)
        return path
