"""运行期短时异常记录：环形缓冲 + /api/diag 读取，用来捕捉一闪而过的报错和状态抖动。"""
import threading
import time
from collections import deque

_LOCK = threading.Lock()
_EVENTS = deque(maxlen=6000)
_LAST = {}


def log(kind, message, **data):
    with _LOCK:
        _EVENTS.append((time.time(), kind, str(message)[:160], data))


def edge(key, value, kind, message, **data):
    """只在值变化时记录，避免高频轮询刷屏。"""
    with _LOCK:
        old = _LAST.get(key, object())
        if old == value:
            return
        _LAST[key] = value
        _EVENTS.append((time.time(), kind, str(message)[:160], data))


def read(since=0., limit=1000):
    with _LOCK:
        out = [dict(t=round(t, 3), kind=k, message=m, **d)
               for t, k, m, d in _EVENTS if t >= since]
    return out[-limit:]
