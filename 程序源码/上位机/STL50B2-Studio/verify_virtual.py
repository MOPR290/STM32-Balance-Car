"""Launch two isolated WSL2 processes, verify cold restart, virtual drive and automatic stop."""
from contextlib import contextmanager
import json
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import urllib.request


@contextmanager
def virtual(directory):
    args=[sys.executable,'-B','app.py','--demo','--virtual-board','--port','0']
    with subprocess.Popen(args,cwd=directory,stdout=subprocess.PIPE,text=True) as proc:
        try:
            url=re.search(r'http://127\.0\.0\.1:\d+/',proc.stdout.readline())[0]

            def query(action=None,**params):
                req=url+'api/meta'
                if action:
                    body=json.dumps(dict(action=action,**params)).encode()
                    req=urllib.request.Request(url+'api/navigation',data=body,headers={'X-Lidar-Plan':'1'})
                with urllib.request.urlopen(req,timeout=4) as resp:
                    return json.load(resp)

            yield query
        finally:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=5)


def verify():
    with tempfile.TemporaryDirectory(prefix='巡迹 复验 ') as tmp:
        for path in Path(__file__).parent.glob('*.py'):
            shutil.copyfile(path,Path(tmp)/path.name)
        with virtual(tmp) as query:
            assert not query()['restore']
            key=query('new',mode='scan',source='live')['session']
            time.sleep(.65)
            query('sensor',session=key)
            query('strategy',session=key,value=dict(planner='dstar',controller='mpc'))
            nav=query('goal',session=key,value=[.5,0])
            assert nav['status']=='preview'
            query('save',session=key,zone='复验')
            print('已保存分区与目标',nav['goal'])
        with virtual(tmp) as query:
            assert query()['restore']
            key=query('restore')['session']
            time.sleep(.65)
            nav=query('sensor',session=key)
            assert nav['status']=='preview' and nav['map_info']['restored']
            assert nav['strategy']['particles'] and nav['strategy']['controller']=='mpc'
            assert not nav['board']['armed'] and nav['board']['axes']==[0,0]
            print('已重定位，输出锁定',nav['pose'])
            lease=query('drive',session=key,command='arm',pin='000000')['lease']
            deadline=time.monotonic()+12
            try:
                while time.monotonic()<deadline:
                    nav=query('sensor',session=key)
                    if nav['status']!='preview':
                        break
                    query('drive',session=key,command='auto',lease=lease)
                    time.sleep(.055)
                assert nav['status']=='arrived',nav['status']
                time.sleep(.32)
                result=query('sensor',session=key)
                assert result['board']['axes']==[0,0] and not result['board']['armed']
                assert result['strategy']['fused']
                print('已到达并自动停止',result['pose'],result['board']['axes'])
            finally:
                query('drive',session=key,command='halt')


if __name__=='__main__':
    verify()
