"""Versioned, atomic, local map archives. Never persist output enablement."""
import hashlib
import json
import math
import os
from pathlib import Path
import tempfile
import re
import zlib
import numpy as np

from autonomy import Navigation, laser
from planner import MID, STEP, cell
from posegraph import Frame, MAX_FRAMES
from slam import Slam, CONFIRM_OBS, CONFIRM_MAX
from fusion import AdaptiveMCL

SCHEMA='stl50b2-atlas-v2'
TILED='stl50b2-atlas-v3'
TILE=64


def atomic(path, content):
    path.parent.mkdir(parents=True,exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=path.parent,delete=False) as f:
        f.write(content)
        f.flush()
        os.fsync(f.fileno())
    try:
        os.replace(f.name,path)
    finally:
        Path(f.name).unlink(missing_ok=True)


def vector(values, length, limit):
    if (not isinstance(values,list) or len(values)!=length or
            not all(isinstance(v,(float,int)) and abs(v)<=limit for v in values)):
        raise ValueError('地图内坐标无效')
    return tuple(values)


def snapshot(nav,source):
    s=nav.slam
    if not s.graph.frames or s.recover or s.status not in ('initial','tracking'):
        raise ValueError('等待有效定位后再保存地图')
    return dict(schema=SCHEMA,mode=nav.mode,source=source,resolution=STEP,
                radius=nav.radius,margin=nav.margin,goal=nav.goal,closed=nav.closed,box=nav.box,
                frames=[[f.pose,f.scan,f.distance] for f in s.graph.frames],
                edges=s.graph.edges,loops=s.graph.loops,
                odds=np.where(s.confirm>=CONFIRM_OBS,s.odds,np.minimum(s.odds,0)).tolist(),
                queue=nav.mission.queue,planner=nav.planner,controller=nav.controller)


def restore(data):
    if data['schema']!=SCHEMA or data['resolution']!=STEP:
        raise ValueError('地图版本或格距不支持')
    source=data['source']
    mode=data['mode']
    if (mode=='scan' and source not in ('live','file','default')) or (mode!='scan' and source!='sim'):
        raise ValueError('地图来源不匹配')
    nav=Navigation(mode,data['radius'],data['margin'])
    s=nav.slam=Slam()
    n=len(data['odds'])
    if (n<161 or n%2==0 or n>801 or (mode!='scan' and n!=161) or
            any(len(row)!=n or any(type(v)!=int or not -8<=v<=12 for v in row) for row in data['odds'])):
        raise ValueError('地图栅格不正确')
    s.mid=n//2
    if mode!='scan':
        s.max_mid=MID
    if not 1<=len(data['frames'])<=MAX_FRAMES or len(data['edges'])>2*MAX_FRAMES:
        raise ValueError('地图关键帧数量异常')
    for pose,scan,distance in data['frames']:
        if not 24<=len(scan)<=8192 or not 0<=distance<100000:
            raise ValueError('关键帧数据无效')
        pose=vector(pose,3,41)
        cell(pose[:2],s.mid)
        points=[vector(p,2,66) for p in scan]
        s.graph.frames.append(Frame(pose,points,distance))
    for i,j,z,w in data['edges']:
        if not (type(i)==type(j)==int and 0<=i<j<len(s.graph.frames) and w in (1,4,8)):
            raise ValueError('位姿图边异常')
        s.graph.edges.append((i,j,vector(z,3,85),w))
    s.graph.loops=sum(w==8 for _,_,_,w in s.graph.edges)
    s.rebuild()
    s.odds=np.asarray(data['odds'],dtype=np.int16)
    s.confirm=np.where(s.odds>0, CONFIRM_MAX, 0).astype(np.int16)
    s.free_seen=s.odds<0
    s._rows=None
    s.mid=n//2
    s.amcl=AdaptiveMCL(s.odds)
    if data.get('planner')=='dstar':
        nav.planner='dstar'
    if data.get('controller')=='mpc':
        nav.controller='mpc'
    if len(data.get('queue',[]))>32:
        raise ValueError('任务过多')
    for q in data.get('queue',[]):
        cell(vector(q,2,40),s.mid)
        nav.mission.queue.append(q)
    nav.goal=data['goal']
    if nav.goal is not None:
        cell(vector(nav.goal,2,40),s.mid)
    nav.closed=bool(data['closed'])
    nav.box=vector(data['box'],2,8) if data['box'] else None
    s.pose=(0.,0.,0.)
    s.hits=[]
    s.recover=True
    s.status='unlocalized'
    nav.restored=True
    nav.history.clear()
    nav.new_hits.clear()
    nav.field=nav.grid=None
    nav.path=[]
    nav.plans=0
    nav.stop('unlocalized')
    if mode!='scan':
        nav.observe(laser(nav.truth,nav.closed,nav.box))
    return nav


class MapStore:
    def __init__(self,root):
        self.root=Path(root)
        self.path=self.root/'current.json'
        self.backup=self.root/'previous.json'

    def zone_path(self,name):
        if not isinstance(name,str) or not re.fullmatch(r'[A-Za-z0-9_一-鿿-]{1,28}',name):
            raise ValueError('分区名请用 1 到 28 个汉字、字母、数字、横线或下划线')
        return self.root/'zones'/('zone-'+name+'.json')

    def zones(self):
        return sorted(p.stem[5:] for p in (self.root/'zones').glob('zone-*.json'))

    def pack(self,data):
        odds=data.pop('odds')
        n=len(odds)
        data.update(schema=TILED,side=n,tiles=[])
        for i in range(0,n,TILE):
            for j in range(0,n,TILE):
                raw=bytes(v+8 for row in odds[i:i+TILE] for v in row[j:j+TILE])
                if raw.count(8)==len(raw):
                    continue
                digest=hashlib.sha256(raw).hexdigest()
                path=self.root/'tiles'/digest
                packed=zlib.compress(raw)
                if not path.exists() or path.read_bytes()!=packed:
                    atomic(path,packed)
                data['tiles'].append([i,j,digest])

    def unpack(self,data):
        n=data['side']
        if type(n)!=int or not 161<=n<=801 or len(data['tiles'])>169:
            raise ValueError('地图范围错误')
        odds=[[0]*n for _ in range(n)]
        seen=set()
        for i,j,key in data['tiles']:
            if (type(i)!=int or type(j)!=int or not 0<=i<n or not 0<=j<n or i%TILE or j%TILE or
                    (i,j) in seen or not re.fullmatch('[a-f0-9]{64}',key)):
                raise ValueError('地图瓦片索引错误')
            seen.add((i,j))
            h,w=min(TILE,n-i),min(TILE,n-j)
            stream=zlib.decompressobj()
            try:
                raw=stream.decompress((self.root/'tiles'/key).read_bytes(),h*w+1)
            except zlib.error as exc:
                raise ValueError('地图瓦片损坏') from exc
            if not stream.eof or len(raw)!=h*w or hashlib.sha256(raw).hexdigest()!=key:
                raise ValueError('地图瓦片校验失败')
            for k in range(h):
                odds[i+k][j:j+w]=[v-8 for v in raw[k*w:(k+1)*w]]
        data.update(schema=SCHEMA,odds=odds)

    def save(self,nav,source,recording=None,zone=None):
        target=self.zone_path(zone) if zone else None
        data=snapshot(nav,source)
        if source=='file':
            if not recording:
                raise ValueError('缺少原始回放文件')
            name,raw=recording
            key=hashlib.sha256(raw).hexdigest()+Path(name).suffix.lower()
            atomic(self.root/key,raw)
            data['recording']=key
        self.pack(data)
        nav.tile_count=len(data['tiles'])
        raw=json.dumps(data,allow_nan=False,separators=(',',':')).encode()
        if target:
            atomic(target,raw)
        if self.path.is_file():
            atomic(self.backup,self.path.read_bytes())
        atomic(self.path,raw)

    def read(self,previous=False,zone=None):
        path=self.zone_path(zone) if zone else self.backup if previous else self.path
        data=json.loads(path.read_bytes())
        if data['schema']==TILED:
            self.unpack(data)
        nav=restore(data)
        recording=None
        if data['source']=='file':
            name=data['recording']
            stem,ext=os.path.splitext(name)
            if (len(stem)!=64 or any(c not in '0123456789abcdef' for c in stem)
                    or ext not in ('.json','.jsonl','.bin')):
                raise ValueError('无效的回放索引')
            raw=(self.root/name).read_bytes()
            if hashlib.sha256(raw).hexdigest()!=stem:
                raise ValueError('回放文件不匹配')
            recording=(name,raw)
        return nav,data['source'],recording
