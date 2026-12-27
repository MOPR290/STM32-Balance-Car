#!/usr/bin/env python3
"""上位机自主探索监控：选择“自主探索”任务，实时监测并诊断引发导航停止的异常。

依赖已启动的上位机服务（app.py，默认 http://127.0.0.1:8790）。
优先复用页面正在运行的实时导航会话；没有可用会话时自动新建。

用法：
  python -B tools/nav_monitor.py                 # 附着实时会话并选择自主探索
  python -B tools/nav_monitor.py --new           # 强制新建实时会话
  python -B tools/nav_monitor.py --new --mode blind --duration 10   # 无硬件盲图仿真自测
  python -B tools/nav_monitor.py --interval 0.1 --stall-timeout 8

说明：Ctrl+C 只结束监控与日志，不会停车，也不会撤销已选择的导航任务。
"""
import argparse
import datetime
import json
import math
import pathlib
import sys
import time
import urllib.error
import urllib.request

ROOT = pathlib.Path(__file__).resolve().parent.parent
DEFAULT_URL = 'http://127.0.0.1:8790'
ACTIVE = ('running', 'preview')
NORMAL_STOP = {
    'explored': '自主探索完成：当前没有可达的探索点',
    'choose': '尚未设置导航目标（等待选择任务或点击空地）',
    'arrived': '已到达目标',
}
ABNORMAL = {
    'blocked': '没有可行速度 / 连续受阻，导航已停止',
    'collision': '仿真碰撞：车体净距小于 0',
    'start': '起点不可通行 / 车体周围空间不足',
    'goal': '目标被障碍或未观测区覆盖',
    'unreachable': '找不到可通行路线',
    'lost': '定位丢失：扫描与地图匹配失败',
    'sparse': '有效雷达点不足，无法匹配',
    'unlocalized': '未找到唯一匹配，等待重定位',
    'sequence': '扫描序号回退',
    'stale': '雷达数据陈旧 / 遥测中断',
    'error': '导航异常',
}
SLAM_BAD = ('lost', 'sparse', 'unlocalized', 'stale', 'sequence')


class ApiError(RuntimeError):
    pass


def now_iso():
    return datetime.datetime.now().strftime('%Y-%m-%dT%H:%M:%S.%f')[:-3]


def http_json(base, path, payload=None, timeout=5.):
    headers = {'X-Lidar-Plan': '1'}
    body = None
    if payload is not None:
        body = json.dumps(payload, ensure_ascii=False).encode('utf-8')
        headers['Content-Type'] = 'application/json'
    req = urllib.request.Request(base + path, data=body, headers=headers,
                                 method='POST' if payload is not None else 'GET')
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            raw = resp.read()
    except urllib.error.HTTPError as exc:
        raw = exc.read()
        try:
            msg = json.loads(raw.decode('utf-8')).get('error')
        except Exception:
            msg = None
        raise ApiError(msg or ('HTTP %d' % exc.code)) from None
    data = json.loads(raw.decode('utf-8'))
    if isinstance(data, dict) and data.get('error'):
        raise ApiError(str(data['error']))
    return data


def list_sessions(base, timeout=5.):
    data = http_json(base, '/api/sessions', timeout=timeout)
    return data if isinstance(data, list) else []


def fetch_diag(base, since, timeout=5.):
    try:
        data = http_json(base, '/api/diag?since=%.3f&limit=200' % since, timeout=timeout)
    except Exception:
        return [], since
    events = data.get('events') or []
    if events:
        since = max(float(e.get('t', 0.)) for e in events)
    return events, since


def compact_state(state):
    """提取诊断快照，去掉栅格/历史轨迹等大字段。"""
    ai = state.get('ai') or {}
    control = state.get('control') or {}
    strategy = state.get('strategy') or {}
    mission = state.get('mission') or {}
    pose = state.get('pose') or [0., 0., 0.]
    path = state.get('path') or []
    return dict(
        status=state.get('status'), tracking=state.get('tracking'),
        localized=(state.get('map_info') or {}).get('localized'),
        pose=[round(float(v), 3) for v in pose[:3]],
        goal=state.get('goal'), goal_distance=state.get('goal_distance'),
        velocity=state.get('velocity'), frames=state.get('frames'),
        steps=state.get('steps'), plans=state.get('plans'),
        traveled=state.get('traveled'), rms=state.get('rms'),
        inliers=state.get('inliers'), path_len=len(path),
        moving=len(state.get('moving') or []),
        strategy=strategy, mission=mission, space=state.get('space'),
        ai=dict(action=ai.get('action'), reason=ai.get('reason'),
                source=ai.get('source'), confidence=ai.get('confidence'),
                fallback=ai.get('fallback'), attempts=ai.get('attempts'),
                max_attempts=ai.get('max_attempts'), alt_goal=ai.get('alt_goal'),
                aborted=ai.get('aborted'),
                history=(ai.get('history') or [])[-8:]),
        control={k: control.get(k) for k in
                 ('v', 'w', 'reference', 'target', 'error', 'candidates',
                  'accepted', 'blocked')},
    )


def diagnose(state):
    """把状态字段翻译成可执行的异常原因清单。"""
    notes = []
    status = state.get('status')
    if status in ABNORMAL:
        notes.append('停止原因：' + ABNORMAL[status])
    elif status in NORMAL_STOP:
        notes.append(NORMAL_STOP[status])
    else:
        notes.append('当前导航状态：' + str(status))

    tracking = state.get('tracking')
    map_info = state.get('map_info') or {}
    if tracking not in ('initial', 'tracking'):
        notes.append('定位器状态异常：' + str(tracking) +
                     ('（地图未定位，等待恢复）' if not map_info.get('localized') else ''))
    rms = state.get('rms')
    inliers = state.get('inliers')
    if rms is not None and rms > .06:
        notes.append('ICP 均方根误差偏大：%.1f mm' % (rms * 1000))
    if inliers == 0 and state.get('frames', 0) > 0:
        notes.append('当前扫描匹配内点数为 0')

    ai = state.get('ai') or {}
    if ai.get('action') or ai.get('attempts'):
        notes.append('本地监督：最近动作 %s（原因 %s，来源 %s，置信度 %s），已试错 %s/%s' % (
            ai.get('action'), ai.get('reason'), ai.get('source'),
            ai.get('confidence'), ai.get('attempts'), ai.get('max_attempts')))
        failed = [h for h in (ai.get('history') or []) if not h.get('ok')]
        if failed:
            notes.append('最近失败动作：' + '、'.join(
                '%s(%s)' % (h.get('action'), h.get('reason')) for h in failed[-4:]))
        if ai.get('attempts') and ai.get('max_attempts') and \
                ai['attempts'] >= ai['max_attempts']:
            notes.append('试错次数已达上限，监督器将放弃当前目标')

    strategy = state.get('strategy') or {}
    if strategy.get('escaping'):
        notes.append('主动脱困执行中：目标 %s' % (strategy.get('escape_target'),))
    if strategy.get('reversing'):
        notes.append('倒车脱困中')
    if strategy.get('relaxed'):
        notes.append('已临时放宽安全余量')
    if strategy.get('waiting'):
        notes.append('原地等待新扫描')

    control = state.get('control') or {}
    if control.get('blocked'):
        notes.append('DWA/MPC 无可行速度：候选 %s 条，通过 %s 条' % (
            control.get('candidates'), control.get('accepted')))
    if control.get('v') is not None and control.get('w') is not None:
        if abs(control.get('v', 0.)) < .01 and abs(control.get('w', 0.)) < .01:
            notes.append('控制输出为 0（原地保持/停车）')

    space = state.get('space')
    if isinstance(space, dict) and space.get('tight'):
        notes.append('空间评估不足：前向 %.2fm，周围开阔度 %s，最佳方向 %.2fm' % (
            float(space.get('front') or 0.), space.get('room'),
            float(space.get('best') or 0.)))

    mission = state.get('mission') or {}
    if status == 'explored':
        notes.append('自主探索结束：已访问 %d 个观察点' % len(mission.get('visited') or []))
    elif mission.get('explore') and state.get('goal') is None:
        notes.append('自主探索任务进行中：当前无目标，等待选择下一个可达观察点')
    path = state.get('path') or []
    if status in ('blocked', 'collision', 'start', 'unreachable', 'goal') and len(path) <= 1:
        notes.append('当前规划轨迹为空（无可用路径）')

    goal_distance = state.get('goal_distance')
    pose = state.get('pose') or [0., 0., 0.]
    if goal_distance is not None:
        notes.append('距目标 %.2f m，当前位置 (%.2f, %.2f) m' % (
            goal_distance, pose[0], pose[1]))
    if state.get('moving'):
        notes.append('检测到 %d 个动态障碍' % len(state['moving']))
    return notes


class Reporter:
    def __init__(self, log_path):
        self.log_path = pathlib.Path(log_path)
        self.log = self.log_path.open('a', encoding='utf-8')
        self.events = 0
        self.last_console = {}
        self.counts = {}

    def write(self, record):
        self.log.write(json.dumps(record, ensure_ascii=False) + '\n')
        self.log.flush()
        self.events += 1
        self.counts[record['kind']] = self.counts.get(record['kind'], 0) + 1

    def alert(self, base, kind, severity, title, state, args, extra=None,
              http_timeout=5.):
        ts = now_iso()
        diag_events = []
        if severity != 'info':
            diag_events, self.diag_cursor = fetch_diag(
                base, getattr(self, 'diag_cursor', time.time() - 5.), http_timeout)
            diag_events = diag_events[-20:]
        record = dict(time=ts, t=round(time.time(), 3), kind=kind, severity=severity,
                      title=title, session=args.session,
                      diagnosis=diagnose(state), snapshot=compact_state(state),
                      extra=extra or {}, server_diag=diag_events)
        self.write(record)
        key = (kind, title)
        now = time.monotonic()
        cool = args.alert_cooldown
        repeated = now - self.last_console.get(key, -1e9) < cool
        self.last_console[key] = now
        tag = {'error': '异常', 'warning': '警告', 'info': '信息'}.get(severity, severity)
        if repeated:
            print('[%s] [%s·重复] %s（完整记录已写入日志）' % (ts[11:], tag, title),
                  flush=True)
            return record
        print('\n[%s] [%s] %s' % (ts, tag, title), flush=True)
        for line in record['diagnosis']:
            print('  · ' + line, flush=True)
        snap = record['snapshot']
        print('  状态=%s | 定位=%s | 帧=%s | AI=%s 试错%s/%s | 路径=%s | 动态障碍=%s' % (
            snap['status'], snap['tracking'], snap['frames'], snap['ai']['action'],
            snap['ai']['attempts'], snap['ai']['max_attempts'], snap['path_len'],
            snap['moving']), flush=True)
        if snap['ai']['history']:
            tail = ' '.join('%s:%s' % ('✓' if h.get('ok') else '✗', h.get('action'))
                            for h in snap['ai']['history'][-6:])
            print('  AI 动作轨迹: ' + tail, flush=True)
        if diag_events:
            print('  服务端最近诊断: ' + '; '.join(
                str(e.get('message'))[:60] for e in diag_events[-4:]), flush=True)
        return record

    def close(self):
        self.log.close()


def pick_session(items):
    """优先选择实时扫描会话，其次盲图；跳过不可探索的 sim 会话。"""
    candidates = [it for it in items if it.get('mode') in ('scan', 'blind')]
    if not candidates:
        return None

    def rank(it):
        st = it.get('state') or {}
        mission = st.get('mission') or {}
        live = it.get('source') == 'live'
        return (0 if live else 1,
                0 if mission.get('explore') else 1,
                0 if st.get('status') in ACTIVE else 1)

    best = None
    best_key = None
    for it in reversed(candidates):   # 同等条件下优先最近创建/使用的会话
        key = rank(it)
        if best is None or key < best_key:
            best, best_key = it, key
    return best


def create_session(base, args, timeout):
    mode = args.mode
    if mode == 'scan':
        link = http_json(base, '/api/connect', timeout=timeout)
        if not link.get('connected'):
            raise SystemExit(
                '移动控制/雷达链路未连接（connected=false），无法启动实时自主探索。\n'
                '请先在页面完成串口/蓝牙连接，或使用 --new --mode blind 做无硬件仿真监测。')
        payload = dict(action='new', mode='scan', radius=args.radius,
                       margin=args.margin, source='live')
    else:
        payload = dict(action='new', mode='blind', radius=args.radius,
                       margin=args.margin)
    resp = http_json(base, '/api/navigation', payload, timeout=timeout)
    return resp['session'], resp, resp.get('source', 'sim' if mode != 'scan' else 'live')


def get_snapshot(base, session, timeout):
    for item in list_sessions(base, timeout):
        if item.get('session') == session:
            return item.get('state'), item.get('source'), item.get('mode')
    raise ApiError('会话已结束或不存在，请重新运行脚本')


def step_state(base, session, source, mode, args):
    """推进一次实时会话并取回状态；文件回放/无 tick 时用只读快照。"""
    if args.no_tick or mode not in ('scan', 'blind'):
        return get_snapshot(base, session, args.timeout)
    if mode == 'scan' and source == 'live':
        return http_json(base, '/api/navigation',
                         dict(session=session, action='sensor'), args.timeout)
    if mode == 'blind':
        return http_json(base, '/api/navigation',
                         dict(session=session, action='step', count=1), args.timeout)
    return get_snapshot(base, session, args.timeout)


def parse_args():
    parser = argparse.ArgumentParser(
        description='选择“自主探索”任务并实时监测引发导航停止的异常',
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    parser.add_argument('--url', default=DEFAULT_URL, help='上位机服务地址')
    parser.add_argument('--session', help='指定要监测的会话 ID（默认自动发现或新建）')
    parser.add_argument('--new', action='store_true', help='强制新建会话而不是复用现有会话')
    parser.add_argument('--mode', choices=('scan', 'blind'), default='scan',
                        help='新建会话模式：实时雷达建图或盲图仿真')
    parser.add_argument('--radius', type=float, default=.15, help='车体半径（米）')
    parser.add_argument('--margin', type=float, default=0., help='额外安全余量（米）')
    parser.add_argument('--interval', type=float, default=.1, help='轮询/推进周期（秒）')
    parser.add_argument('--timeout', type=float, default=5., help='HTTP 超时（秒）')
    parser.add_argument('--stall-timeout', type=float, default=10.,
                        help='运行中持续无位移多久判为原地停滞（秒）')
    parser.add_argument('--stale-timeout', type=float, default=5.,
                        help='扫描帧长时间不增长判为采集停滞（秒）')
    parser.add_argument('--alert-cooldown', type=float, default=2.,
                        help='同类告警控制台重复打印冷却（秒；日志始终完整记录）')
    parser.add_argument('--heartbeat', type=float, default=5.,
                        help='正常心跳行间隔（秒，0 为关闭）')
    parser.add_argument('--duration', type=float, default=0.,
                        help='监测时长（秒），0 表示一直运行')
    parser.add_argument('--no-tick', action='store_true',
                        help='只读监测，不向会话发送 sensor/step')
    parser.add_argument('--log-dir', default=str(ROOT / 'monitor_logs'),
                        help='JSONL 日志目录')
    return parser.parse_args()


def main():
    args = parse_args()
    base = args.url.rstrip('/')
    log_dir = pathlib.Path(args.log_dir)
    log_dir.mkdir(parents=True, exist_ok=True)
    label = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    log_path = log_dir / ('nav_monitor_%s.jsonl' % label)
    reporter = Reporter(log_path)
    reporter.diag_cursor = time.time() - 5.
    state = None

    try:
        try:
            link = http_json(base, '/api/connect', timeout=args.timeout)
            items = list_sessions(base, args.timeout)
        except (urllib.error.URLError, TimeoutError, OSError,
                urllib.error.HTTPError, ApiError, ValueError) as exc:
            print('无法连接上位机 %s：%s' % (base, exc))
            print('请先启动 app.py（例如：python -B app.py --port 8790）后重试。')
            return 1

        print('=' * 64)
        print('上位机自主探索监控  %s' % base)
        print('链路: board=%s connected=%s mode=%s bt=%s bridge=%s' % (
            link.get('board'), link.get('connected'), link.get('mode'),
            link.get('bt_connected'), link.get('bridge_port')))
        print('日志: %s' % log_path)

        if args.session:
            found = next((it for it in items if it.get('session') == args.session), None)
            if not found:
                print('指定的会话不存在：%s' % args.session)
                return 1
            session, state = args.session, found['state']
            source, mode = found.get('source'), found.get('mode')
            origin = '指定会话'
        else:
            chosen = None if args.new else pick_session(items)
            if chosen:
                session, state = chosen['session'], chosen['state']
                source, mode = chosen.get('source'), chosen.get('mode')
                origin = '复用现有会话'
            else:
                session, state, source = create_session(base, args, args.timeout)
                mode = args.mode
                origin = '新建会话'
                print('已新建 %s 会话 %s' % (mode, session))

        args.session = session
        print('会话: %s（%s，mode=%s，source=%s）' % (session, origin, mode, source))
        if mode == 'scan' and source != 'live' and not args.no_tick:
            print('提示: 当前为文件/默认回放会话，脚本无法喂入扫描，仅做只读状态监测。')
            args.no_tick = True

        mission = state.get('mission') or {}
        if not mission.get('explore'):
            if mode == 'sim':
                print('该会话为纯仿真模式，不能选择自主探索；请加 --new 新建实时或盲图会话。')
                return 1
            deadline = time.monotonic() + 15.
            while True:
                try:
                    state = http_json(base, '/api/navigation',
                                      dict(session=session, action='explore', value=None),
                                      args.timeout)
                    print('任务: 已选择「自主探索」')
                    break
                except ApiError as exc:
                    text = str(exc)
                    if '定位' in text and not args.no_tick and time.monotonic() < deadline:
                        # 新建实时扫描会话需先喂入若干帧完成初始化/定位
                        try:
                            state = step_state(base, session, source, mode, args)
                        except (urllib.error.URLError, TimeoutError, OSError, ApiError):
                            pass
                        time.sleep(.05)
                        continue
                    print('选择自主探索失败：%s' % text)
                    if '定位' in text:
                        print('提示: 实时雷达需先有足够扫描完成定位（当前 tracking=%s）；'
                              '请确认雷达在线后重试。' % (state.get('tracking')
                                                          if isinstance(state, dict) else '?'))
                    return 1
        else:
            print('任务: 当前已是「自主探索」')
        print('提示: Ctrl+C 只结束监控，不会停车或改变导航任务。')
        print('=' * 64)

        reporter.write(dict(time=now_iso(), t=round(time.time(), 3),
                            kind='monitor_start', severity='info',
                            title='开始监测自主探索', session=session,
                            link=link, mode=mode, source=source,
                            snapshot=compact_state(state), diagnosis=diagnose(state)))

        prev_status = None
        prev_slam = None
        prev_frames = None
        start_mono = time.monotonic()
        if not isinstance(state, dict):
            state = dict(status='waiting', tracking='', frames=0, pose=[0., 0., 0.],
                         mission={}, ai={}, strategy={}, control={})
        last_frames_t = start_mono
        last_progress_t = start_mono
        last_heartbeat = 0.
        pose_ref = (state.get('pose') or [0., 0., 0.])[:2]
        traveled_ref = state.get('traveled') or 0.
        stale_episode = False
        stall_episode = False
        ai_exhausted = False
        api_fails = 0
        api_err_n = 0
        api_err_text = None
        api_err_t = 0.
        stopped_by_user = False

        while True:
            tick_t0 = time.monotonic()
            try:
                state = step_state(base, session, source, mode, args)
                prev_fail = api_fails
                api_fails = 0
                api_err_n = 0
                api_err_text = None
                if prev_fail and prev_fail > 1:
                    print('[%s] 上位机连接已恢复' % now_iso()[11:], flush=True)
            except (urllib.error.URLError, TimeoutError, OSError,
                    urllib.error.HTTPError) as exc:
                api_fails += 1
                if api_fails == 1 or api_fails % 10 == 0:
                    title = '与上位机通信失败：%s' % exc
                    reporter.alert(base, 'api_error', 'error', title, state,
                                   args, extra=dict(fails=api_fails))
                    print('[%s] %s（第 %d 次重试）' % (now_iso()[11:], title, api_fails),
                          flush=True)
                if args.duration and time.monotonic() - start_mono >= args.duration:
                    break
                time.sleep(max(.05, args.interval))
                continue
            except ApiError as exc:
                text = str(exc)
                dead = '会话' in text and ('结束' in text or '不存在' in text)
                api_err_n += 1 if not dead else 0
                now_mono = time.monotonic()
                # 同一错误按冷却写入/打印，避免接口持续 400 时每 0.1s 刷屏
                repeat = (api_err_text == text and
                          now_mono - api_err_t < args.alert_cooldown * 5)
                if dead:
                    reporter.write(dict(time=now_iso(), t=round(time.time(), 3),
                                        kind='api_error', severity='error',
                                        title='导航接口错误：' + text, session=session,
                                        diagnosis=[text]))
                    print('[%s] 导航接口错误：%s' % (now_iso()[11:], text), flush=True)
                    return 2
                if not repeat:
                    api_err_t, api_err_text = now_mono, text
                    reporter.write(dict(time=now_iso(), t=round(time.time(), 3),
                                        kind='api_error', severity='error',
                                        title='导航接口错误：' + text, session=session,
                                        diagnosis=[text],
                                        extra=dict(repeats=api_err_n)))
                    print('[%s] 导航接口错误：%s' % (now_iso()[11:], text), flush=True)
                if args.duration and now_mono - start_mono >= args.duration:
                    if api_err_n:
                        print('[%s] 导航接口持续报错：%s（共 %d 次），结束监测' % (
                            now_iso()[11:], text, api_err_n), flush=True)
                    break
                time.sleep(max(.1, args.interval))
                continue

            now_mono = time.monotonic()
            if not isinstance(state, dict):
                state = {}
            status = state.get('status')
            tracking = state.get('tracking')
            frames = state.get('frames') or 0
            pose = state.get('pose') or [0., 0., 0.]
            mission = state.get('mission') or {}
            ai = state.get('ai') or {}
            pose_now = pose[:2]
            status_changed = False
            if status != prev_status:
                status_changed = True
                if status in ABNORMAL:
                    reporter.alert(
                        base, 'navigation_stop', 'error',
                        '导航停止：%s — %s' % (status, ABNORMAL[status]),
                        state, args, extra=dict(from_status=prev_status))
                elif status in NORMAL_STOP:
                    reporter.alert(
                        base, 'navigation_end', 'info',
                        '导航结束：%s — %s' % (status, NORMAL_STOP[status]),
                        state, args, extra=dict(from_status=prev_status))
                elif prev_status in ABNORMAL or prev_status in SLAM_BAD:
                    print('[%s] 导航已恢复：%s -> %s' % (
                        now_iso()[11:], prev_status, status), flush=True)
                prev_status = status

            if tracking != prev_slam:
                if tracking in SLAM_BAD and not status_changed:
                    reporter.alert(base, 'slam_abnormal', 'error',
                                   '定位异常：%s' % tracking, state, args,
                                   extra=dict(from_tracking=prev_slam))
                prev_slam = tracking

            # 扫描帧停滞检测（仅实时会话，需脚本在推进）
            if not args.no_tick and mode == 'scan' and source == 'live':
                if prev_frames is not None and frames > prev_frames:
                    last_frames_t = now_mono
                    if stale_episode:
                        stale_episode = False
                        print('[%s] 扫描帧已恢复：frames=%s' % (
                            now_iso()[11:], frames), flush=True)
                if (now_mono - last_frames_t >= args.stale_timeout and
                        not stale_episode):
                    stale_episode = True
                    reporter.alert(base, 'scan_stale', 'error',
                                   '扫描采集停滞：%.1f s 内处理帧数未增加' % (
                                       now_mono - last_frames_t),
                                   state, args, extra=dict(frames=frames))
            prev_frames = frames

            # 运行中无位移检测（要求扫描帧仍在流动，否则由 scan_stale 报告根因）
            traveled = state.get('traveled') or 0.
            if status == 'running':
                moved = math.dist(pose_now, pose_ref) >= .15
                moved = moved or (traveled - traveled_ref >= .15)
                if moved:
                    pose_ref, traveled_ref = pose_now, traveled
                    last_progress_t = now_mono
                    if stall_episode:
                        stall_episode = False
                        print('[%s] 车体恢复移动：traveled=%.2f m' % (
                            now_iso()[11:], traveled), flush=True)
                elif (now_mono - last_progress_t >= args.stall_timeout and
                        now_mono - last_frames_t < args.stale_timeout and
                        not stall_episode):
                    stall_episode = True
                    reporter.alert(base, 'stall', 'warning',
                                   '疑似原地停滞：运行中 %.1f s 车体未前进' % (
                                       now_mono - last_progress_t),
                                   state, args, extra=dict(traveled=traveled))
            else:
                pose_ref, traveled_ref = pose_now, traveled
                last_progress_t = now_mono
                stall_episode = False

            attempts = ai.get('attempts') or 0
            max_attempts = ai.get('max_attempts') or 6
            if attempts >= max_attempts and not ai_exhausted:
                ai_exhausted = True
                reporter.alert(base, 'ai_exhausted', 'warning',
                               '本地监督试错次数达上限（%d/%d）' % (attempts, max_attempts),
                               state, args)
            elif attempts < max_attempts:
                ai_exhausted = False

            if args.heartbeat and now_mono - last_heartbeat >= args.heartbeat:
                last_heartbeat = now_mono
                goal_distance = state.get('goal_distance')
                print('[%s] status=%s 定位=%s pos=(%.2f,%.2f) 距目标=%s 帧=%s '
                      '路径=%s AI=%s 试错=%s/%s 脱困=%s' % (
                          now_iso()[11:19], status, tracking, pose_now[0], pose_now[1],
                          '—' if goal_distance is None else '%.2f' % goal_distance,
                          frames, len(state.get('path') or []),
                          ai.get('action') or '—', attempts, max_attempts,
                          (state.get('strategy') or {}).get('escaping', False)),
                      flush=True)

            if args.duration and time.monotonic() - start_mono >= args.duration:
                break
            time.sleep(max(0., args.interval - (time.monotonic() - tick_t0)))
    except KeyboardInterrupt:
        stopped_by_user = True
        print('\n已停止监控（导航任务与车体状态保持不变）。', flush=True)
    finally:
        try:
            reporter.write(dict(time=now_iso(), t=round(time.time(), 3),
                                kind='monitor_stop', severity='info',
                                title='结束监测', session=getattr(args, 'session', None),
                                counts=reporter.counts, events=reporter.events))
        except Exception:
            pass
        reporter.close()
        print('日志已保存：%s（共 %d 条记录）' % (log_path, reporter.events))
    return 0


if __name__ == '__main__':
    sys.exit(main())
