import time
from collections import deque
from copy import deepcopy


TERMINAL_STATES = {'idle', 'completed', 'cancelled', 'error'}
ACTIVE_STATES = {
    'running', 'navigating', 'waiting', 'pausing', 'cancelling', 'paused',
    # 工位任务已到站、正在等待工位点击“已完成”确认
    'holding',
}


class PatrolRuntime:
    def __init__(self, clock=None):
        self._clock = clock or time.monotonic
        self.mission = None
        self.current_index = 0
        self.cycles_completed = 0
        self.status = 'idle'
        self.message = '等待任务'
        self.updated_at = time.time()
        self.dwell_deadline = None
        self.paused_dwell_remaining = None
        self.epoch = 0
        self.goal_sequence = 0
        self.goal_token = None
        self.goal_pending = False
        self.goal_active = False
        self.pending_operation = None
        # 先到先得 FIFO 任务队列：当前任务忙时，新任务入队等待。
        # 每个条目形如 {'mission': dict, 'await_ack': bool}；await_ack 表示
        # “工位任务”：到站后不自动结束，必须等工位点击“已完成”才继续。
        self._pending_missions = deque()
        # 到站保持状态：await_ack 是本任务是否启用保持，
        # holding 表示当前正停在该点等待确认。
        self.await_ack = False
        self.holding = False
        self.paused_holding = False

    def _touch(self, status=None, message=None):
        if status is not None:
            self.status = status
        if message is not None:
            self.message = message
        self.updated_at = time.time()

    def snapshot(self):
        point = None
        if self.mission and self.mission['points']:
            point = deepcopy(self.mission['points'][self.current_index])
        dwell_remaining = None
        if self.dwell_deadline is not None:
            dwell_remaining = max(0.0, self.dwell_deadline - self._clock())
        return {
            'status': self.status,
            'message': self.message,
            'mission': deepcopy(self.mission),
            'current_index': self.current_index,
            'current_point': point,
            'cycles_completed': self.cycles_completed,
            'dwell_remaining': dwell_remaining,
            'updated_at': self.updated_at,
            'queue': [
                {
                    'id': entry['mission']['id'],
                    'name': entry['mission']['name'],
                    'point_count': len(entry['mission']['points']),
                    'await_ack': bool(entry['await_ack']),
                }
                for entry in self._pending_missions
            ],
            # 工位任务：已到站、正在等待工位确认
            'holding': self.holding,
            'await_ack': self.await_ack,
        }

    def start(self, mission, await_ack=False):
        """先到先得：空闲则立即开始（返回 'started'）；忙则入队（返回 'queued'）。

        await_ack=True 用于工位任务：到达停车点后进入 'holding' 状态，
        直到 complete_hold() 被调用（工位点击“已完成”或管理员强制完成）。
        """
        if self.status in ACTIVE_STATES or self.goal_token is not None:
            self._pending_missions.append({
                'mission': deepcopy(mission),
                'await_ack': bool(await_ack),
            })
            return 'queued'
        self._begin_mission(mission, await_ack)
        return 'started'

    def _begin_mission(self, mission, await_ack=False):
        self.epoch += 1
        self.await_ack = bool(await_ack)
        self.holding = False
        self.paused_holding = False
        self.mission = deepcopy(mission)
        self.current_index = 0
        self.cycles_completed = 0
        self.dwell_deadline = None
        self.paused_dwell_remaining = None
        self.goal_token = None
        self.goal_pending = False
        self.goal_active = False
        self.pending_operation = None
        self._touch('running', f'任务已载入，共 {len(mission["points"])} 个停车点')

    def _maybe_start_next(self):
        """当前任务结束后按 FIFO 启动队列中的下一个任务。"""
        if self._pending_missions:
            entry = self._pending_missions.popleft()
            self._begin_mission(entry['mission'], entry.get('await_ack', False))
            return True
        return False

    def drop_queued(self, mission_id):
        """把某个**尚未开始执行**的任务从队列里摘掉（工位撤回请求用）。

        返回 True 表示确实摘到并移除。只动队列，**不会**影响正在执行的任务：
        已在路上的必须走 cancel()，否则导航会继续跑（工位撤回的"已在途中"
        分支由调度器负责拒绝，见 station_scheduler._apply_cancel）。

        2026-09-28 之前这个方法是**缺失**的 —— station_scheduler 一直在调用
        runtime.drop_queued()，于是工位撤回会抛 AttributeError 被上层吞掉，
        表现为"点了撤回但车以后还是会来"。
        """
        target = str(mission_id or '')
        if not target:
            return False
        remaining = deque(
            entry for entry in self._pending_missions
            if str((entry.get('mission') or {}).get('id')) != target)
        if len(remaining) == len(self._pending_missions):
            return False
        self._pending_missions = remaining
        return True

    def complete_hold(self, message='工位已确认完成'):
        """工位点击“已完成”（或管理员强制完成）：结束到站保持并继续。

        返回 True 表示确实结束了当前保持；没有等待中的保持时抛错。
        """
        if not self.holding:
            raise RuntimeError('There is no arrival waiting for confirmation')
        if self.pickup_qr_target() is not None:
            raise RuntimeError('等待物资二维码核验，不能直接完成')
        return self._complete_hold(message)

    def pickup_qr_target(self):
        if not self.holding or self.mission is None:
            return None
        if self.mission.get('patrol_qr'):
            point = self.mission['points'][self.current_index]
            expected = point.get('label') or point['name']
            return self.mission['id'], expected, self.epoch, self.goal_sequence
        expected = self.mission.get('pickup_qr_expected')
        return (self.mission['id'], expected) if expected else None

    def complete_pickup_qr(self, target):
        if self.status != 'holding' or target is None or self.pickup_qr_target() != target:
            return False
        if self.dwell_deadline is not None and self._clock() < self.dwell_deadline:
            return False
        return self._complete_hold('物资二维码核验通过')

    def _complete_hold(self, message):
        self.holding = False
        self.paused_holding = False
        self._advance(message)
        return True

    def pause(self):
        if self.status == 'holding':
            # 等工位确认期间暂停：不涉及导航目标，只挂起等待
            self.paused_holding = True
            self._touch('paused', '任务已暂停（等待工位确认）')
            return False
        if self.status not in {'running', 'navigating', 'waiting'}:
            raise RuntimeError('There is no active mission to pause')
        if self.status == 'waiting':
            self.paused_dwell_remaining = max(
                0.0, (self.dwell_deadline or self._clock()) - self._clock()
            )
            self.dwell_deadline = None
            self._touch('paused', '任务已暂停')
            return False
        if self.goal_token is not None:
            self.pending_operation = 'pause'
            self._touch('pausing', '正在暂停当前导航')
            return self.goal_active
        self._touch('paused', '任务已暂停')
        return False

    def resume(self):
        if self.status != 'paused':
            raise RuntimeError('Mission is not paused')
        if self.paused_holding:
            self.paused_holding = False
            message = ('已到达，等待二维码核验' if self.pickup_qr_target()
                       else '已到达，等待工位确认完成')
            self._touch('holding', message)
            return
        if self.paused_dwell_remaining is not None:
            remaining = self.paused_dwell_remaining
            self.paused_dwell_remaining = None
            if remaining > 0:
                self.dwell_deadline = self._clock() + remaining
                self._touch('waiting', f'继续停留，剩余 {remaining:.1f} 秒')
                return
            self._advance('停留结束')
            return
        self._touch('running', '任务继续')

    def skip(self):
        if not self.mission or self.status in TERMINAL_STATES:
            raise RuntimeError('There is no active point to skip')
        if self.mission.get('pickup_qr_expected') or self.mission.get('patrol_qr'):
            raise RuntimeError('此任务需要二维码核验，不能跳过')
        if self.goal_token is not None:
            self.pending_operation = 'skip'
            self._touch('cancelling', '正在跳过当前停车点')
            return self.goal_active
        was_paused = self.status == 'paused'
        self.dwell_deadline = None
        self.paused_dwell_remaining = None
        self._advance('已跳过停车点', paused=was_paused)
        return False

    def cancel(self, clear_queue=False):
        if not clear_queue and self.pickup_qr_target() is not None:
            raise RuntimeError('正在等待二维码核验；如需中止，请取消当前任务')
        return self._cancel(clear_queue)

    def cancel_qr_hold(self, target):
        """Explicitly abandon one held visit without treating it as verified."""
        if target is None or self.pickup_qr_target() != target:
            raise RuntimeError('等待二维码核验的任务已变更')
        return self._cancel(clear_queue=False)

    def _cancel(self, clear_queue):
        if not self.mission or self.status in TERMINAL_STATES:
            raise RuntimeError('There is no active mission to cancel')
        self.dwell_deadline = None
        self.paused_dwell_remaining = None
        self.holding = False
        self.paused_holding = False
        self.await_ack = False
        if clear_queue:
            # 操作员取消：连同排队中的任务一起清掉，避免取消后立刻开始下一单
            self._pending_missions.clear()
        if self.goal_token is not None:
            self.pending_operation = 'cancel'
            self._touch('cancelling', '正在取消任务')
            return True
        self._touch('cancelled', '任务已取消')
        self._maybe_start_next()
        return False

    def is_idle(self):
        """没有在飞目标、没有排队任务，且已到终态。"""
        return (self.goal_token is None
                and not self._pending_missions
                and self.status in TERMINAL_STATES)

    def ready_for_goal(self):
        return bool(
            self.mission
            and self.status == 'running'
            and self.goal_token is None
        )

    def begin_goal(self):
        if not self.ready_for_goal():
            raise RuntimeError('Runtime is not ready to send a goal')
        self.goal_sequence += 1
        token = (self.epoch, self.goal_sequence)
        self.goal_token = token
        self.goal_pending = True
        point = deepcopy(self.mission['points'][self.current_index])
        self._touch('navigating', f'前往 {point["name"]}')
        return token, point

    def goal_response(self, token, accepted):
        if token != self.goal_token:
            return {
                'stale': True,
                'track_result': bool(accepted),
                'cancel_goal': bool(accepted),
            }
        self.goal_pending = False
        if not accepted:
            self.goal_token = None
            operation = self.pending_operation
            self.pending_operation = None
            if operation:
                self._finish_operation(operation)
            else:
                self._touch('error', 'Nav2 拒绝了导航目标')
                self._maybe_start_next()
            return {'stale': False, 'track_result': False, 'cancel_goal': False}
        self.goal_active = True
        return {
            'stale': False,
            'track_result': True,
            'cancel_goal': self.pending_operation is not None,
        }

    def goal_response_error(self, token, error):
        if token != self.goal_token:
            return
        self.goal_pending = False
        self.goal_active = False
        self.goal_token = None
        operation = self.pending_operation
        self.pending_operation = None
        if operation:
            self._finish_operation(operation)
        else:
            self._touch('error', f'发送导航目标失败: {error}')
            self._maybe_start_next()

    def goal_result(self, token, succeeded, status_code=None, note=''):
        if token != self.goal_token:
            return False
        self.goal_pending = False
        self.goal_active = False
        self.goal_token = None
        operation = self.pending_operation
        self.pending_operation = None
        if operation:
            self._finish_operation(operation)
            return True
        if succeeded:
            suffix = f'（{note}）' if note else ''
            if self.await_ack:
                # 工位任务：停在点上等工位确认，不按停留时间自动离开
                self.holding = True
                self._touch('holding', '已到达，等待工位确认完成' + suffix)
                return True
            wait_seconds = self.mission['points'][self.current_index]['wait_seconds']
            if self.mission.get('patrol_qr'):
                self.holding = True
                self.dwell_deadline = self._clock() + wait_seconds
                self._touch('holding', '已到达，等待二维码核验' + suffix)
                return True
            if wait_seconds > 0:
                self.dwell_deadline = self._clock() + wait_seconds
                self._touch('waiting', f'已到达，停留 {wait_seconds:g} 秒' + suffix)
            else:
                self._advance('已到达停车点' + suffix)
        else:
            parts = []
            if status_code is not None:
                parts.append(f'Nav2 状态码 {status_code}')
            if note:
                parts.append(str(note))
            detail = ('，' + '，'.join(parts)) if parts else ''
            self._touch('error', f'导航失败{detail}')
            self._maybe_start_next()
        return True

    def goal_result_error(self, token, error):
        if token != self.goal_token:
            return False
        self.goal_pending = False
        self.goal_active = False
        self.goal_token = None
        operation = self.pending_operation
        self.pending_operation = None
        if operation:
            self._finish_operation(operation)
        else:
            self._touch('error', f'读取导航结果失败: {error}')
            self._maybe_start_next()
        return True

    def cancel_settle(self):
        """没有可取消的导航句柄时，本地把取消结算干净，避免卡在 cancelling。"""
        self.goal_pending = False
        self.goal_active = False
        self.goal_token = None
        operation = self.pending_operation
        self.pending_operation = None
        if operation:
            self._finish_operation(operation)
        else:
            self._touch('cancelled', '任务已取消')
            self._maybe_start_next()

    def cancel_request_failed(self, token, error):
        if token == self.goal_token and self.pending_operation:
            self.pending_operation = None
            self._touch('error', f'取消导航目标失败: {error}')

    def tick(self):
        if self.status != 'waiting' or self.dwell_deadline is None:
            return
        if self._clock() >= self.dwell_deadline:
            self.dwell_deadline = None
            self._advance('停留结束')

    def _finish_operation(self, operation):
        if operation == 'pause':
            self._touch('paused', '任务已暂停')
        elif operation == 'skip':
            self._advance('已跳过停车点')
        elif operation == 'cancel':
            self._touch('cancelled', '任务已取消')
            self._maybe_start_next()
        else:
            self._touch('error', '未知的导航控制操作')

    def _advance(self, message, paused=False):
        self.dwell_deadline = None
        self.holding = False
        self.paused_holding = False
        self.current_index += 1
        if self.current_index < len(self.mission['points']):
            self._touch('paused' if paused else 'running', message)
            return
        self.cycles_completed += 1
        repeat = self.mission['repeat']
        if repeat == -1 or self.cycles_completed < repeat:
            self.current_index = 0
            status = 'paused' if paused else 'running'
            self._touch(status, f'第 {self.cycles_completed} 轮完成')
        else:
            self.current_index = len(self.mission['points']) - 1
            self._touch('completed', f'任务完成，共 {self.cycles_completed} 轮')
            self._maybe_start_next()
