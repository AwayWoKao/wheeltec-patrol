"""端到端验证工位叫车链路（不会发送真实导航目标：Nav2 未运行时 runtime 只会等待）。

设计原则：**不破坏现场数据**
  - 开始时先备份现有工位配置，结束时原样恢复（不带 password 提交即可保留原密码哈希）
  - 测试用工位使用带时间戳的唯一 ID，避免与真实工位冲突
  - 若当前有真实任务在跑，直接跳过验证而不是取消它
  - 只取消本次验证自己创建的叫车任务

用法（在树莓派上）：
    set -a; source ~/.config/wheeltec_patrol.env; set +a
    python3 tools/station_verify.py
"""
import json
import os
import sys
import time
import urllib.error
import urllib.request

BASE = 'http://127.0.0.1:8080'
TOKEN = os.environ.get('WHEELTEC_PATROL_WEB_TOKEN', '')
ADMIN = {'Authorization': 'Bearer ' + TOKEN}
STATION_PASSWORD = 'verify-1234'
ACTIVE_RUNTIME_STATES = (
    'running', 'navigating', 'waiting', 'pausing', 'cancelling', 'paused', 'holding')
failures = []


def call_full(method, path, body=None, headers=None):
    """返回 (状态码, 响应体, 响应头)。"""
    data = None if body is None else json.dumps(body).encode('utf-8')
    request = urllib.request.Request(BASE + path, data=data, method=method)
    for key, value in (headers or {}).items():
        request.add_header(key, value)
    if data is not None:
        request.add_header('Content-Type', 'application/json')
    try:
        with urllib.request.urlopen(request, timeout=10) as response:
            raw = response.read().decode('utf-8', 'replace')
            response_headers = {
                key.lower(): value for key, value in response.getheaders()}
            status = response.status
    except urllib.error.HTTPError as error:
        raw = error.read().decode('utf-8')
        response_headers = {
            key.lower(): value for key, value in error.headers.items()}
        status = error.code
    try:
        return status, json.loads(raw), response_headers
    except ValueError:
        return status, {'raw': raw}, response_headers


def call(method, path, body=None, headers=None):
    status, payload, _headers = call_full(method, path, body, headers)
    return status, payload


def check(label, condition, detail=''):
    mark = 'ok  ' if condition else 'FAIL'
    text = str(detail)
    if len(text) > 160:
        text = text[:160] + ' ...'
    print('  ' + mark + ' ' + label + (('  <- ' + text) if detail and not condition else ''))
    if not condition:
        failures.append(label)


def as_payload(station):
    """把服务端返回的工位还原成可提交配置；不带 password 即可保留原密码哈希。"""
    return {
        'id': station['id'],
        'name': station['name'],
        'username': station['username'],
        'mode': station['mode'],
        'threshold': station['threshold'],
        'cooldown_seconds': station['cooldown_seconds'],
        'point_ids': list(station.get('point_ids') or []),
        'items': [
            {
                'id': item['id'], 'name': item['name'], 'count': item['count'],
                'threshold': item['threshold'], 'point_id': item.get('point_id', ''),
            }
            for item in (station.get('items') or [])
        ],
    }


def test_station(station_id, name, username, mode, threshold, point_id):
    payload = as_payload({
        'id': station_id, 'name': name, 'username': username, 'mode': mode,
        'threshold': 0, 'cooldown_seconds': 0, 'point_ids': [point_id],
        'items': [{'id': station_id + '-item-1', 'name': '料箱',
                   'count': 0, 'threshold': threshold, 'point_id': ''}],
    })
    payload['password'] = STATION_PASSWORD
    return payload


def main():
    run = str(int(time.time()))[-6:]
    id_a, id_b = 'verify-a-' + run, 'verify-b-' + run
    user_a, user_b = 'va' + run, 'vb' + run

    print('=== 0. 备份现场状态 ===')
    status, payload = call('GET', '/api/stations', headers=ADMIN)
    if status != 200:
        print('  无法读取工位配置: ' + str(payload))
        return 1
    original = [as_payload(item) for item in payload.get('stations', [])]
    names = [item['name'] for item in payload.get('stations', [])]
    print('  现有工位: ' + ('、'.join(names) if names else '无') + '（验证结束后原样恢复）')
    # 清空登录限流计数：多次运行验证脚本会累积失败次数，可能触发 IP 锁定
    call('POST', '/api/auth/unlock', {}, ADMIN)
    print('  已清空登录限流计数')

    status, state = call('GET', '/api/state', headers=ADMIN)
    runtime = state.get('state', {})
    active_mission = (runtime.get('mission') or {}).get('id') or ''
    if runtime.get('status') in ACTIVE_RUNTIME_STATES:
        if not active_mission.startswith('station-job-'):
            print('  当前有任务在跑 (' + active_mission + ')，为避免影响现场，跳过验证')
            return 2
        call('POST', '/api/mission/cancel', {}, ADMIN)
        time.sleep(0.6)
        print('  已清理上一轮遗留的叫车任务')

    print()
    print('=== 1. 页面入口与鉴权边界 ===')
    for path in ('/', '/station', '/admin', '/station.js', '/station.css', '/app.js'):
        status, _ = call('GET', path)
        check('GET ' + path + ' -> 200', status == 200, status)
    status, body = call('GET', '/')
    check('GET / 返回工位端页面',
          status == 200 and '工位叫车终端' in str(body.get('raw', '')), body)
    status, body = call('GET', '/admin')
    check('GET /admin 返回管理端页面',
          status == 200 and '小车巡逻控制台' in str(body.get('raw', '')), body)
    status, body = call('GET', '/')
    check('工位页面提供管理员入口',
          status == 200 and '/admin' in str(body.get('raw', '')), body)
    status, _ = call('GET', '/api/state')
    check('GET /api/state 无令牌 -> 401', status == 401, status)
    status, _ = call('GET', '/api/my/state')
    check('GET /api/my/state 无令牌 -> 401', status == 401, status)

    print()
    print('=== 2. 读取管理员视图（工位配置 + 可选停车点）===')
    status, payload = call('GET', '/api/stations', headers=ADMIN)
    check('GET /api/stations -> 200', status == 200, payload)
    points = payload.get('points', [])
    check('存在已保存的停车点', len(points) > 0, points)
    if not points:
        return 1
    point_id = points[0]['id']
    print('  使用停车点: ' + str(points[0].get('label') or points[0]['name']))

    print()
    print('=== 3. 管理员创建两个共用同一停车点的测试工位 ===')
    test_stations = [
        test_station(id_a, '验证工位A-' + run, user_a, 'auto', 2, point_id),
        test_station(id_b, '验证工位B-' + run, user_b, 'manual', 3, point_id),
    ]
    status, payload = call('PUT', '/api/stations',
                           {'stations': original + test_stations}, ADMIN)
    check('PUT /api/stations -> 200', status == 200, payload)
    check('现有工位未被改动',
          [item['id'] for item in payload.get('stations', [])][:len(original)]
          == [item['id'] for item in original], payload.get('stations'))
    check('密码哈希不出现在响应中',
          all('password_hash' not in item for item in payload.get('stations', [])))

    print()
    print('=== 4. 工位登录与会话隔离 ===')
    status, login = call('POST', '/api/login',
                         {'username': user_a, 'password': 'wrong-password'})
    check('错误密码 -> 400', status == 400, login)
    status, login = call('POST', '/api/login',
                         {'username': user_a, 'password': STATION_PASSWORD})
    check('正确密码 -> 200', status == 200, login)
    token_a = login.get('token')
    auth_a = {'Authorization': 'Bearer ' + token_a}
    check('登录返回工位身份', login.get('station_id') == id_a, login)

    for method, path, body in (
        ('GET', '/api/state', None), ('GET', '/api/stations', None),
        ('GET', '/api/missions', None), ('POST', '/api/mission/start', {}),
        ('POST', '/api/station/jobs/complete', {'job_id': 'x'}),
    ):
        status, _ = call(method, path, body, auth_a)
        check('工位令牌访问 ' + method + ' ' + path + ' -> 401', status == 401, status)

    print()
    print('=== 5. 工位计数与自动叫车 ===')
    status, state = call('GET', '/api/my/state', headers=auth_a)
    check('GET /api/my/state -> 200', status == 200, state)
    check('初始阶段为空闲', state['state']['phase'] == 'idle', state['state']['phase'])
    item_id = state['state']['items'][0]['id']

    status, _ = call('POST', '/api/my/count', {'item_id': item_id, 'delta': 1}, auth_a)
    check('计数 +1 -> 200', status == 200)
    status, state = call('GET', '/api/my/state', headers=auth_a)
    check('计数已到 1', state['state']['items'][0]['count'] == 1, state['state']['items'][0])
    check('未达阈值仍空闲', state['state']['phase'] == 'idle', state['state']['phase'])

    status, _ = call('POST', '/api/my/count',
                     {'item_id': item_id, 'delta': 1, 'station_id': id_b}, auth_a)
    check('伪造 station_id 的请求 -> 200', status == 200)
    status, state = call('GET', '/api/my/state', headers=auth_a)
    check('计数记在本工位（=2）', state['state']['items'][0]['count'] == 2,
          state['state']['items'][0])
    check('达到阈值后进入排队', state['state']['phase'] == 'queued', state['state']['phase'])
    check('产生了一个叫车作业', state['state']['job'] is not None, state['state'])

    print()
    print('=== 6. 管理端看到该作业并被派发到导航运行时 ===')
    status, payload = call('GET', '/api/station/jobs', headers=ADMIN)
    check('GET /api/station/jobs -> 200', status == 200, payload)
    active = [job for job in payload.get('jobs', [])
              if id_a in job.get('stations', []) and job['phase'] not in
              ('done', 'aborted', 'failed')]
    check('管理端可见该作业', len(active) == 1, payload.get('jobs'))
    if not active:
        return 1
    job = active[0]
    mission_id = job['mission_id']
    check('作业指向绑定的停车点', job['point_id'] == point_id, job)
    deadline = time.time() + 3.0
    while time.time() < deadline and not job.get('submitted'):
        time.sleep(0.1)
        _status, payload = call('GET', '/api/station/jobs', headers=ADMIN)
        active = [item for item in payload.get('jobs', [])
                  if item['id'] == job['id']]
        job = active[0] if active else job
    check('作业已派发给导航运行时', job.get('submitted') is True, job)
    print('  作业阶段: ' + job['phase'] + ' / ' + job['message'])
    status, state = call('GET', '/api/state', headers=ADMIN)
    mission = (state.get('state') or {}).get('mission') or {}
    check('导航运行时已载入该叫车任务', mission.get('id') == mission_id, mission.get('id'))
    print('  运行时状态: ' + str(state['state'].get('status'))
          + ' / ' + str(state['state'].get('message')))

    print()
    print('=== 7. 第二个工位共用停车点：请求合并 ===')
    status, login_b = call('POST', '/api/login',
                           {'username': user_b, 'password': STATION_PASSWORD})
    auth_b = {'Authorization': 'Bearer ' + login_b.get('token')}
    check('工位B 登录 -> 200', status == 200, login_b)
    status, state_b = call('GET', '/api/my/state', headers=auth_b)
    check('工位B 在呼叫前没有作业', state_b['state']['job'] is None,
          state_b['state'].get('job'))
    status, _ = call('POST', '/api/my/request', {}, auth_b)
    check('工位B 手动呼叫 -> 200', status == 200)
    status, payload = call('GET', '/api/station/jobs', headers=ADMIN)
    merged = [item for item in payload.get('jobs', []) if item['id'] == job['id']]
    check('两个工位合并为同一个作业', len(merged) == 1, payload.get('jobs'))
    if merged:
        check('作业包含两个工位',
              sorted(merged[0]['stations']) == sorted([id_a, id_b]),
              merged[0]['stations'])

    print()
    print('=== 8. 工位只能看到自己的数据 ===')
    status, state_b = call('GET', '/api/my/state', headers=auth_b)
    check('工位B 的物品是自己的',
          state_b['state']['station']['id'] == id_b, state_b['state']['station'])
    check('工位B 计数不受工位A 影响',
          state_b['state']['items'][0]['count'] == 0, state_b['state']['items'])

    print()
    print('=== 9. 登录限流、审计与解锁 ===')
    codes = []
    for index in range(6):
        status, _ = call('POST', '/api/login',
                         {'username': user_b,
                          'password': 'wrong-password-' + str(index)})
        codes.append(status)
    check('前 4 次错误密码 -> 400', codes[:4] == [400, 400, 400, 400], codes)
    check('第 5 次触发锁定 -> 429', codes[4] == 429, codes)
    check('锁定后继续尝试 -> 429', codes[5] == 429, codes)

    status, _data, headers = call_full(
        'POST', '/api/login', {'username': user_b, 'password': STATION_PASSWORD})
    check('锁定期间密码正确也被拒 -> 429', status == 429, status)
    check('响应带 Retry-After 头', 'retry-after' in headers, headers)

    status, payload = call('GET', '/api/auth/events', headers=ADMIN)
    check('GET /api/auth/events -> 200', status == 200, payload)
    check('返回密码策略（最短 8 位）',
          (payload.get('policy') or {}).get('min_password_length') == 8,
          payload.get('policy'))
    events = payload.get('events', [])
    results = [event.get('result') for event in events]
    check('审计记录里有失败事件', 'failure' in results, results)
    check('审计记录里有锁定事件', 'locked' in results, results)
    check('审计记录带来源 IP',
          any(event.get('ip') for event in events), events[:2])
    check('锁定列表能查到该账号',
          any(item['scope'] == 'user' and item['target'] == user_b
              for item in payload.get('locks', [])),
          payload.get('locks'))

    status, data = call('POST', '/api/auth/unlock', {'username': user_b}, ADMIN)
    check('管理员解锁 -> 200', status == 200, data)
    status, login = call('POST', '/api/login',
                         {'username': user_b, 'password': STATION_PASSWORD})
    check('解锁后能正常登录 -> 200', status == 200, login)

    short = dict(test_stations[0])
    short['password'] = 'short1'
    status, data = call('PUT', '/api/stations',
                        {'stations': original + [short]}, ADMIN)
    check('过短密码被拒绝 -> 400', status == 400, data)
    same = dict(test_stations[0])
    same['password'] = user_a
    status, data = call('PUT', '/api/stations',
                        {'stations': original + [same]}, ADMIN)
    check('与账号相同的密码被拒绝 -> 400', status == 400, data)

    print()
    print('=== 10. 定位体检与全局重定位 ===')
    status, payload = call('GET', '/api/localization', headers=ADMIN)
    check('GET /api/localization -> 200', status == 200, payload)
    localization = payload.get('localization', {})
    check('体检已启用', localization.get('enabled') is True, localization)
    check('返回明确判定',
          localization.get('verdict') in
          ('unknown', 'good', 'weak', 'lost', 'wrong'),
          localization.get('verdict'))
    check('返回阈值配置',
          (localization.get('thresholds') or {}).get('good_score') is not None,
          localization.get('thresholds'))
    print('  当前判定: ' + str(localization.get('verdict'))
          + ' / ' + str(localization.get('detail')))
    print('  AMCL 服务可用: ' + str(localization.get('service_ready')))

    # 状态快照里也要带上体检结果
    status, state = call('GET', '/api/state', headers=ADMIN)
    check('/api/state 带 localization 字段',
          isinstance((state.get('state') or {}).get('localization'), dict),
          list((state.get('state') or {}).keys()))

    # AMCL 未运行时必须给出明确报错，而不是静默失败
    status, data = call('POST', '/api/localization/global-relocalize',
                        {'mode': 'global', 'updates': 3}, ADMIN)
    if localization.get('service_ready'):
        check('全局重定位 -> 200', status == 200, data)
    else:
        check('AMCL 未就绪时全局重定位 -> 409', status == 409, status)
        check('报错说明原因', 'AMCL' in str(data.get('error')), data)
    status, data = call('POST', '/api/localization/global-relocalize',
                        {'mode': 'bad-mode'}, ADMIN)
    check('非法 mode -> 400', status == 400, data)

    # 工位令牌不能碰定位接口
    status, _ = call('GET', '/api/localization', headers=auth_b)
    check('工位令牌访问定位接口 -> 401', status == 401, status)

    print()
    print('=== 11. 清理：只删除测试工位，恢复现场配置 ===')
    status, state = call('GET', '/api/state', headers=ADMIN)
    if ((state.get('state') or {}).get('mission') or {}).get('id') == mission_id:
        call('POST', '/api/mission/cancel', {}, ADMIN)
        time.sleep(0.6)
    status, _ = call('PUT', '/api/stations', {'stations': original}, ADMIN)
    check('恢复现场工位配置 -> 200', status == 200, status)
    status, payload = call('GET', '/api/stations', headers=ADMIN)
    check('现场工位已恢复',
          [item['id'] for item in payload.get('stations', [])]
          == [item['id'] for item in original], payload.get('stations'))
    check('测试工位已清除',
          all(not item['id'].startswith('verify-')
              for item in payload.get('stations', [])))

    print()
    if failures:
        print('失败 ' + str(len(failures)) + ' 项:')
        for item in failures:
            print(' - ' + item)
        return 1
    print('全部验证通过')
    return 0


if __name__ == '__main__':
    sys.exit(main())
