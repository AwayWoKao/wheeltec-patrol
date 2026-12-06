"""工位叫车调度：计数达到阈值 → 生成叫车作业 → 复用巡逻任务的导航链路。

与既有 PatrolRuntime 的关系
--------------------------
PatrolRuntime 已经实现了“先到先得、不打断”的任务队列和完整的 Nav2 目标
生命周期。工位叫车不另起一套导航代码，而是把一次叫车包装成单点任务，
并以 await_ack=True 提交：

    runtime.start(mission, await_ack=True)
      → 'started' 立即出发 / 'queued' 排在已有任务后面（不打断）
      → 到达停车点后 runtime 进入 'holding'，不会按停留时间自动离开
      → 工位点击“已完成”→ runtime.complete_hold() → 该任务收尾，
        队列里的下一个任务自动接替
      → 作业关闭时把参与工位的计数清零

同一个停车点被多个工位共用时，后到的同点请求会并入同一次行程，一次到站
服务所有相关工位；每个参与工位都要各自点一次“已完成”，全部确认后车辆才走。

线程模型
--------
- HTTP 线程：只修改本对象的状态（计数、请求、确认、模式），全部在锁内完成；
  绝不直接调用 runtime，也不直接调 store 之外的速度敏感接口。
- ROS 线程：PatrolNode._tick() 每 100 ms 调用 tick(runtime, submit)，
  由它负责真正的派发（runtime.start）、状态对账、收尾清零和撤回。
"""
import threading
import time
from copy import deepcopy

from .stations import StationError, public_station

TERMINAL_PHASES = ('done', 'aborted', 'failed')
MERGEABLE_PHASES = ('queued', 'navigating', 'arrived')
MAX_JOB_HISTORY = 60
# PatrolRuntime 的终态：此时 snapshot()['mission'] 仍保留上一个任务，
# 不能据此认为该任务还在执行，否则被取消的作业会永远卡住。
TERMINAL_RUNTIME_STATES = ('idle', 'completed', 'cancelled', 'error')
# 作业中止/失败后，自动模式的重试保护窗口（避免导航反复失败时刷屏）
RETRY_GUARD_SECONDS = 20.0

PHASE_LABELS = {
    'queued': '排队等待小车',
    'navigating': '小车前往中',
    'arrived': '小车已到达，请取放物品后点击“已完成”',
    'done': '已完成',
    'aborted': '已中止',
    'failed': '发起失败',
}


class StationScheduler(object):
    def __init__(self, store, active_map_id, point_provider,
                 clock=None, logger=None, hold_timeout=900.0):
        self._store = store
        self._active_map_id = active_map_id
        self._points = point_provider
        self._clock = clock or time.time
        self._logger = logger
        # 到站保持超时（秒）：工位一直不点“已完成”时，不能让车永久占着。
        # 0 表示不超时（旧行为，不推荐）。
        self._hold_timeout = float(hold_timeout or 0.0)
        self._lock = threading.RLock()
        self._jobs = []
        self._sequence = 0
        self._runtime_view = {}
        self._last_auto = {}
        self._last_abort = {}
        self._ticks = 0

    # ------------------------------------------------------------------
    # 内部工具
    # ------------------------------------------------------------------

    def set_active_map(self, map_id):
        """活动地图跟随栈环境切换（停车点索引会按新地图重建）。"""
        with self._lock:
            if self._active_map_id == map_id:
                return
            self._active_map_id = str(map_id)
            self._log('station scheduler 活动地图切换为 ' + str(map_id))

    def _log(self, message):
        if self._logger is not None:
            try:
                self._logger.info(message)
            except Exception:
                pass

    def _now(self):
        return self._clock()

    def _point_index(self):
        try:
            return self._points() or {}
        except Exception:
            return {}

    def _station_name(self, station_id):
        station = self._store.get(station_id)
        return station['name'] if station else station_id

    def _active_mission_id(self, snapshot=None):
        """当前真正在执行的任务 ID；运行时处于终态时没有任务在执行。"""
        view = self._runtime_view if snapshot is None else snapshot
        if view.get('status') in TERMINAL_RUNTIME_STATES:
            return None
        return (view.get('mission') or {}).get('id')

    def _auto_blocked(self, station_id, station, now):
        """自动模式是否处于冷却/重试保护期。"""
        cooldown = float(station.get('cooldown_seconds') or 0)
        last = self._last_auto.get(station_id)
        if last is not None and cooldown > 0 and now - last < cooldown:
            return True
        last_abort = self._last_abort.get(station_id)
        if last_abort is not None and now - last_abort < RETRY_GUARD_SECONDS:
            return True
        return False

    def _active_jobs(self, station_id=None):
        return [
            job for job in self._jobs
            if job['phase'] not in TERMINAL_PHASES
            and (station_id is None or station_id in job['stations'])
        ]

    def _prune(self):
        while len(self._jobs) > MAX_JOB_HISTORY:
            for index, job in enumerate(self._jobs):
                if job['phase'] in TERMINAL_PHASES:
                    self._jobs.pop(index)
                    break
            else:
                self._jobs.pop(0)

    def _job_view(self, job):
        view = deepcopy(job)
        view['station_names'] = [
            self._station_name(station_id) for station_id in job['stations']]
        return view

    def _create_job(self, station_id, point_id, source):
        point = self._point_index().get(point_id)
        if point is None:
            raise StationError('停车点不存在或已被删除，请联系管理员重新绑定')
        self._sequence += 1
        now = self._now()
        job = {
            'id': 'job-' + str(self._sequence),
            'mission_id': 'station-job-' + str(self._sequence),
            'mission_name': '工位叫车 ' + self._station_name(station_id)
                            + ' → ' + (point.get('label') or point.get('name') or point_id),
            'point_id': point_id,
            'point_name': point.get('label') or point.get('name') or point_id,
            'point': deepcopy(point),
            'stations': [station_id],
            'sources': {station_id: source},
            'acks': {station_id: False},
            'phase': 'queued',
            'message': '已请求小车，排队中',
            'submitted': False,
            'cancel_requested': False,
            # True = 管理端取消（连导航一起撤）；False = 工位端撤回想（车已上路时只提示）
            'force_cancel': False,
            'notice': '',
            'notice_at': None,
            'manual_complete': False,
            'created_at': now,
            'submitted_at': None,
            'arrived_at': None,
            'finished_at': None,
            'result': None,
        }
        self._jobs.append(job)
        self._prune()
        self._log(
            'station request: ' + self._station_name(station_id)
            + ' -> ' + job['point_name'] + ' (' + source + ')')
        return job

    def _find_mergeable(self, point_id):
        for job in reversed(self._jobs):
            if job['point_id'] == point_id and job['phase'] in MERGEABLE_PHASES:
                return job
        return None

    def _enqueue(self, station_id, point_id, source):
        job = self._find_mergeable(point_id)
        if job is None:
            job = self._create_job(station_id, point_id, source)
        elif station_id not in job['stations']:
            job['stations'].append(station_id)
            job['acks'][station_id] = False
            job['sources'][station_id] = source
            self._log(
                'station merged into visit ' + job['id'] + ': '
                + self._station_name(station_id))
        return job

    def _finish_job(self, job, phase, message, reset_counts=True):
        if job['phase'] in TERMINAL_PHASES:
            return
        job['phase'] = phase
        job['message'] = message
        job['finished_at'] = self._now()
        job['result'] = phase
        if phase in ('aborted', 'failed'):
            # 记录中止时间：自动模式据此做重试保护，避免失败后立刻反复重发
            for station_id in job['stations']:
                self._last_abort[station_id] = job['finished_at']
        if reset_counts and phase == 'done':
            for station_id in job['stations']:
                try:
                    self._store.reset_counts(station_id)
                except StationError:
                    pass
        self._log('job ' + job['id'] + ' -> ' + phase + ': ' + message)

    def cancel_all_for_user(self):
        """操作员取消任务：中止全部活动工位作业，并清零对应工位计数，防止自动重发。"""
        with self._lock:
            now = self._now()
            aborted = 0
            for job in self._jobs:
                if job["phase"] in TERMINAL_PHASES:
                    continue
                job["phase"] = "aborted"
                job["result"] = "aborted"
                job["message"] = "管理员取消全部任务"
                job["finished_at"] = now
                aborted += 1
                for station_id in job["stations"]:
                    self._last_abort[station_id] = now
                    try:
                        self._store.reset_counts(station_id)
                    except StationError:
                        pass
            if aborted:
                self._log('all jobs cancelled by operator (%d)' % aborted)

    def _apply_cancel(self, job, runtime):
        job['cancel_requested'] = False
        if job['phase'] in TERMINAL_PHASES:
            return
        if not job['submitted']:
            for station_id in job['stations']:
                job['acks'][station_id] = False
            self._finish_job(job, 'aborted', '工位已撤回请求', reset_counts=False)
            return
        active_id = self._active_mission_id()
        if active_id == job['mission_id']:
            # 车已在前往途中（或已在点上等待确认）。这里**不能**只把作业标成终态：
            # 导航还在继续，车照样开到停车点；工位任务 await_ack=True 会让运行时
            # 停在点上等确认，而 acknowledge()/force_complete() 都只认非终态作业，
            # 于是没有任何入口能放行 —— 车永久占住队列（2026-09-28 修的 bug）。
            if job.get('force_cancel'):
                qr_target = runtime.pickup_qr_target()
                # 管理端取消：连导航一起撤掉，车停下、队列继续。到站保持也一并
                # 解除（cancel() 会清 holding），所以这也是"卡在点上"的逃生口。
                try:
                    if qr_target is not None:
                        runtime.cancel_qr_hold(qr_target)
                    else:
                        runtime.cancel()
                except RuntimeError as error:
                    self._finish_job(
                        job, 'aborted', str(error), reset_counts=False)
                    return
                self._finish_job(
                    job, 'aborted', '管理员已取消（车已停止前往）',
                    reset_counts=False)
                return qr_target is not None
            # 工位端撤回：车已上路，只提示，保留作业为进行中，让正常的到达/确认
            # 链路继续可用（工位端界面本来也不允许对已派发作业点撤回）。
            job['notice'] = '小车已在前往途中，无法撤回；如需提前结束请用「强制完成」'
            job['notice_at'] = self._now()
            self._log('cancel refused (already active): ' + job['id'])
            return
        dropped = runtime.drop_queued(job['mission_id'])
        self._finish_job(
            job, 'aborted',
            '工位已撤回请求' if dropped else '任务已不在队列中',
            reset_counts=False)

    def _dispatch(self, job, submit):
        # map_id 用调度器当前的活动地图，它由 patrol_node 通过 set_active_map 同步。
        # 换图的一致性由 patrol_node 保证：stack_start 在有任务进行中时直接拒绝，
        # 并且会向 ROS 线程投一条 sync_map 命令，_tick() 先执行命令再跑本调度器，
        # 所以这里下发的任务一定已经用上新地图（不存在 5 秒旧图窗口）。
        mission = {
            'id': job['mission_id'],
            'name': job['mission_name'],
            'map_id': self._active_map_id,
            'repeat': 1,
            'points': [deepcopy(job['point'])],
        }
        try:
            outcome = submit(mission, True)
        except Exception as error:
            self._finish_job(
                job, 'failed', '无法发起导航: ' + str(error), reset_counts=False)
            return
        job['submitted'] = True
        job['submitted_at'] = self._now()
        job['phase'] = 'queued' if outcome == 'queued' else 'navigating'
        job['message'] = PHASE_LABELS[job['phase']]

    def _evaluate_auto(self):
        try:
            stations = self._store.stations()
        except StationError:
            return
        index = self._point_index()
        now = self._now()
        for station in stations:
            if station.get('mode') != 'auto':
                continue
            if self._active_jobs(station['id']):
                continue
            if self._auto_blocked(station['id'], station, now):
                continue
            for point_id in self._store.ready_points(station, index):
                self._last_auto[station['id']] = now
                try:
                    self._enqueue(station['id'], point_id, 'auto')
                except StationError as error:
                    self._log('auto request skipped: ' + str(error))

    # ------------------------------------------------------------------
    # HTTP 线程接口
    # ------------------------------------------------------------------

    def adjust_count(self, station_id, item_id, delta):
        item = self._store.adjust_count(station_id, item_id, int(delta))
        with self._lock:
            self._evaluate_auto_for(station_id)
        return item

    def set_count(self, station_id, item_id, count):
        item = self._store.set_count(station_id, item_id, count)
        with self._lock:
            self._evaluate_auto_for(station_id)
        return item

    def _evaluate_auto_for(self, station_id):
        station = self._store.get(station_id)
        if station is None or station.get('mode') != 'auto':
            return
        if self._active_jobs(station_id):
            return
        now = self._now()
        if self._auto_blocked(station_id, station, now):
            return
        index = self._point_index()
        for point_id in self._store.ready_points(station, index):
            self._last_auto[station_id] = now
            try:
                self._enqueue(station_id, point_id, 'auto')
            except StationError as error:
                self._log('auto request skipped: ' + str(error))

    def reset_counts(self, station_id):
        return self._store.reset_counts(station_id)

    def set_mode(self, station_id, mode):
        station = self._store.set_mode(station_id, mode)
        if station['mode'] == 'auto':
            with self._lock:
                self._evaluate_auto_for(station_id)
        return public_station(station)

    def request_navigation(self, station_id, point_id=None):
        """工位手动呼叫小车（手动模式的显性提示，或随时主动呼叫）。"""
        with self._lock:
            station = self._store.get(station_id)
            if station is None:
                raise StationError('工位不存在')
            if self._active_jobs(station_id):
                raise StationError('本工位已有叫车任务在进行中')
            index = self._point_index()
            candidates = []
            if point_id:
                point_id = str(point_id).strip()
                if point_id not in station['point_ids']:
                    raise StationError('该停车点不属于本工位')
                candidates = [point_id]
            else:
                candidates = self._store.ready_points(station, index)
                if not candidates:
                    if not station['point_ids']:
                        raise StationError('本工位还没有绑定停车点，请联系管理员')
                    candidates = [station['point_ids'][0]]
            if not candidates:
                raise StationError('没有可用的停车点')
            for target in candidates:
                self._enqueue(station_id, target, 'manual')
            return [
                self._job_view(job) for job in self._active_jobs(station_id)]

    def cancel_request(self, station_id, job_id=None):
        with self._lock:
            for job in self._active_jobs(station_id):
                if job_id and job['id'] != job_id:
                    continue
                job['cancel_requested'] = True
                return self._job_view(job)
        raise StationError('当前没有可撤回的叫车请求')

    def acknowledge(self, station_id, job_id=None):
        """工位点击“已完成”。"""
        with self._lock:
            for job in self._active_jobs(station_id):
                if job_id and job['id'] != job_id:
                    continue
                if job['phase'] != 'arrived':
                    raise StationError('小车尚未到达，暂时不能确认')
                job['acks'][station_id] = True
                return self._job_view(job)
        raise StationError('当前没有等待确认的叫车任务')

    def force_complete(self, job_id, pickup_target=None):
        with self._lock:
            for job in self._jobs:
                if job['id'] == job_id and job['phase'] not in TERMINAL_PHASES:
                    if pickup_target and job['mission_id'] == pickup_target[0]:
                        raise StationError('等待物资二维码核验，不能强制完成')
                    job['manual_complete'] = True
                    return self._job_view(job)
        raise StationError('作业不存在或已结束')

    def admin_cancel(self, job_id):
        with self._lock:
            for job in self._jobs:
                if job['id'] == job_id and job['phase'] not in TERMINAL_PHASES:
                    job['cancel_requested'] = True
                    # 管理端取消：车已上路时连导航一起撤掉（工位端撤回不会这么做）
                    job['force_cancel'] = True
                    return self._job_view(job)
        raise StationError('作业不存在或已结束')

    def station_state(self, station_id):
        """工位端页面所需的全部状态；station_id 只来自会话。"""
        with self._lock:
            station = self._store.get(station_id)
            if station is None:
                raise StationError('工位不存在')
            index = self._point_index()
            ready = self._store.ready_points(station, index)
            jobs = self._active_jobs(station_id)
            job = jobs[0] if jobs else None
            qr_target = self._runtime_view.get('pickup_qr_target')
            qr_waiting = bool(job and qr_target and job['mission_id'] == qr_target[0])
            if job is None:
                phase = 'ready' if ready else 'idle'
            else:
                phase = {
                    'queued': 'queued',
                    'navigating': 'heading',
                    'arrived': 'arrived',
                }.get(job['phase'], 'queued')
            position = None
            if job is not None:
                pending = self._active_jobs()
                for order, item in enumerate(pending, start=1):
                    if item['id'] == job['id']:
                        position = order
                        break
                # 前面还有一趟**普通巡逻任务**在跑时，实际排队位置要往后挪一位：
                # 原来只数工位作业，工位会看到"排队第 1 位"而其实前面还有一趟巡逻。
                active_id = self._active_mission_id(self._runtime_view)
                station_ids = {item['mission_id'] for item in pending}
                if position is not None and active_id and active_id not in station_ids:
                    position += 1
            # 共用停车点：别的工位叫的车已经停在本工位也能用的点上
            shared = None
            for other in self._active_jobs():
                if other['phase'] != 'arrived':
                    continue
                if station_id in other['stations']:
                    continue
                if other['point_id'] in station['point_ids']:
                    shared = {
                        'job_id': other['id'],
                        'point_name': other['point_name'],
                        'station_names': [
                            self._station_name(sid) for sid in other['stations']],
                    }
                    break
            return {
                'station': public_station(station),
                'points': [
                    {
                        'id': point_id,
                        'name': index[point_id].get('name', point_id),
                        'label': index[point_id].get('label', ''),
                    }
                    for point_id in station['point_ids'] if point_id in index
                ],
                'items': deepcopy(station['items']),
                'total': sum(item['count'] for item in station['items']),
                'phase': phase,
                'ready_points': [
                    {
                        'id': point_id,
                        'name': index[point_id].get('name', point_id),
                        'label': index[point_id].get('label', ''),
                    }
                    for point_id in ready if point_id in index
                ],
                'job': self._job_view(job) if job else None,
                'queue_position': position,
                'shared_notice': shared,
                'hold_timeout_seconds': None if qr_waiting else (self._hold_timeout or None),
                'hold_remaining_seconds': (
                    max(0.0, self._hold_timeout - (self._now() - job['arrived_at']))
                    if (job and job['phase'] == 'arrived'
                        and job.get('arrived_at') is not None
                        and self._hold_timeout > 0 and not qr_waiting) else None),
                'can_ack': bool(job and job['phase'] == 'arrived' and not qr_waiting),
                'can_cancel': bool(
                    job and not job['submitted'] and not job.get('cancel_requested')),
                'server_time': self._now(),
            }

    def admin_snapshot(self):
        with self._lock:
            index = self._point_index()
            stations = []
            for station in self._store.stations():
                jobs = self._active_jobs(station['id'])
                view = public_station(station)
                view['total'] = sum(
                    item['count'] for item in station['items'])
                view['ready_points'] = self._store.ready_points(station, index)
                view['active_job'] = self._job_view(jobs[0]) if jobs else None
                view['point_names'] = [
                    index[point_id].get('label') or index[point_id].get('name', point_id)
                    for point_id in station['point_ids'] if point_id in index
                ]
                stations.append(view)
            return {
                'stations': stations,
                'jobs': [self._job_view(job) for job in self._jobs[-30:]],
                'active_jobs': [
                    self._job_view(job) for job in self._active_jobs()],
            }

    # ------------------------------------------------------------------
    # ROS 线程接口
    # ------------------------------------------------------------------

    def tick(self, runtime, submit, verified_pickup=None):
        with self._lock:
            qr_cancelled = False
            now = self._now()
            snapshot = runtime.snapshot()
            qr_target = runtime.pickup_qr_target()
            self._runtime_view = {
                'status': snapshot.get('status'),
                'message': snapshot.get('message'),
                'holding': bool(snapshot.get('holding')),
                'mission': snapshot.get('mission'),
                'current_point': snapshot.get('current_point'),
                'queue': snapshot.get('queue'),
                'pickup_qr_target': qr_target,
            }
            active_id = self._active_mission_id(self._runtime_view)
            queued_ids = {
                entry['id'] for entry in snapshot.get('queue', [])}
            holding = bool(snapshot.get('holding'))

            # 1) 与实际导航状态对账
            for job in self._jobs:
                if job['phase'] in TERMINAL_PHASES or not job['submitted']:
                    continue
                if active_id == job['mission_id']:
                    if holding:
                        if job['phase'] != 'arrived':
                            job['arrived_at'] = now
                        job['phase'] = 'arrived'
                        job['message'] = (
                            '等待物资二维码核验' if qr_target and qr_target[0] == job['mission_id']
                            else PHASE_LABELS['arrived'])
                    else:
                        job['phase'] = 'navigating'
                        job['message'] = PHASE_LABELS['navigating']
                elif job['mission_id'] in queued_ids:
                    job['phase'] = 'queued'
                    job['message'] = PHASE_LABELS['queued']
                else:
                    self._finish_job(
                        job, 'aborted',
                        '叫车任务已被取消或中断，计数未清零',
                        reset_counts=False)

            # 2) 工位确认后放行；一直没人确认则超时放行，避免永久占车
            for job in list(self._jobs):
                if job['phase'] != 'arrived':
                    continue
                if qr_target and qr_target[0] == job['mission_id']:
                    if job['cancel_requested'] and job['force_cancel']:
                        qr_cancelled = bool(self._apply_cancel(job, runtime))
                    elif qr_target == verified_pickup and runtime.complete_pickup_qr(qr_target):
                        self._finish_job(job, 'done', '物资二维码核验通过，计数已清零')
                    continue
                acked = bool(job.get('manual_complete')) or all(job['acks'].values())
                timed_out = (
                    self._hold_timeout > 0
                    and job.get('arrived_at') is not None
                    and now - job['arrived_at'] > self._hold_timeout)
                if not acked and not timed_out:
                    continue
                try:
                    runtime.complete_hold(
                        '工位已确认完成' if acked else '到站确认超时，小车先离开')
                except RuntimeError as error:
                    self._finish_job(
                        job, 'aborted', str(error), reset_counts=False)
                    continue
                if acked:
                    self._finish_job(
                        job, 'done', '工位已确认完成，计数已清零', reset_counts=True)
                else:
                    # 超时：**不清零**计数（货可能没被取走），作业置中止让队列
                    # 与前端的"已有任务在进行中"约束一起松开，工位可以重新叫车。
                    self._log('hold timeout (%.0f s): %s'
                              % (self._hold_timeout, job['id']))
                    self._finish_job(
                        job, 'aborted',
                        '等待工位确认超时（%.0f 秒），小车已离开，计数未清零'
                        % self._hold_timeout,
                        reset_counts=False)

            # 3) 撤回
            for job in self._jobs:
                if job.get('cancel_requested'):
                    self._apply_cancel(job, runtime)

            # 4) 派发尚未提交的作业（先到先得，由 runtime 排队）
            for job in self._jobs:
                if job['phase'] == 'queued' and not job['submitted']:
                    self._dispatch(job, submit)

            # 5) auto 模式兜底扫描（节流，避免每 100 ms 全量遍历）
            self._ticks += 1
            if self._ticks % 5 == 0:
                self._evaluate_auto()
            return qr_cancelled

    def runtime_view(self):
        with self._lock:
            return deepcopy(self._runtime_view)
