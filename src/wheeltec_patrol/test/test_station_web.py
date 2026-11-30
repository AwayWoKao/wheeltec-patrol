"""Web 角色隔离测试：管理端与工位端的接口边界（不依赖 ROS）。"""
import http.client
import json
import tempfile
import threading
from pathlib import Path

from wheeltec_patrol.auth import (
    AuthenticationFailed, LoginThrottled, SessionStore)
from wheeltec_patrol.map_store import MapStore
from wheeltec_patrol.web_server import PatrolHttpServer, PatrolRequestHandler

ADMIN_TOKEN = '0123456789abcdef'
CREDENTIALS = ('gongwei1', 'gongwei-1234')


class Controller(object):
    """只实现 Web 层用到的接口，用来验证路由与角色边界。"""

    def __init__(self):
        self.sessions = SessionStore()
        self.station_ids_seen = []
        self.count_calls = []
        self.saved_stations = None
        self.login_calls = []
        self.unlocked = None
        self.relocalized = None

    def log_http(self, _message):
        pass

    def snapshot(self):
        return {'status': 'idle'}

    def stack_status(self, _payload=None):
        return {'mode': 'idle'}

    # --- 工位端 ---

    def station_login(self, username, password, client_ip=''):
        self.login_calls.append((username, client_ip))
        if username == 'locked':
            raise LoginThrottled('登录失败次数过多，请在 120 秒后重试', 120)
        if (username, password) != CREDENTIALS:
            raise AuthenticationFailed('账号或密码错误')
        token, expires_at = self.sessions.create('station', 'station-1')
        return {
            'token': token, 'role': 'station',
            'station_id': 'station-1', 'station_name': '工位1',
            'expires_at': expires_at,
        }

    def resolve_session(self, token):
        return self.sessions.resolve(token)

    def revoke_session(self, token):
        return {'revoked': self.sessions.revoke(token)}

    def station_state(self, station_id):
        self.station_ids_seen.append(station_id)
        return {'station': {'id': station_id, 'name': '工位1'}, 'phase': 'idle'}

    def station_adjust_count(self, station_id, payload):
        self.station_ids_seen.append(station_id)
        self.count_calls.append((station_id, payload))
        return {'item': {'id': payload.get('item_id'), 'count': 1}}

    def station_request(self, station_id, payload):
        self.station_ids_seen.append(station_id)
        return {'jobs': []}

    # --- 管理端 ---

    def localization_status(self, _payload=None):
        return {
            'enabled': True, 'verdict': 'lost', 'label': '定位丢失',
            'detail': '激光与地图严重不符，定位很可能已经错了',
            'score': 0.12, 'hits': 12, 'considered': 100,
            'age_seconds': 0.4, 'service_ready': True,
        }

    def relocalize(self, payload):
        self.relocalized = payload
        return {'mode': (payload or {}).get('mode'), 'requested_updates': 10}

    def auth_snapshot(self, _payload=None):
        return {
            'events': [{'at': 1.0, 'result': 'failure', 'username': 'oKaShi',
                        'ip': '10.0.0.5', 'detail': '账号或密码错误'}],
            'locks': [{'scope': 'user', 'target': 'oKaShi',
                       'remaining_seconds': 60, 'lock_level': 1}],
            'policy': {'min_password_length': 8, 'max_failures': 5},
        }

    def unlock_login(self, payload):
        self.unlocked = payload
        return {'cleared': 2}

    def stations_snapshot(self, _payload=None):
        return {'stations': [{'id': 'station-1', 'name': '工位1'}], 'jobs': []}

    def save_stations(self, payload):
        self.saved_stations = payload
        return {'stations': []}


def start_server(directory):
    root = Path(directory)
    (root / 'index.html').write_text('admin', encoding='utf-8')
    (root / 'station.html').write_text('station', encoding='utf-8')
    controller = Controller()
    server = PatrolHttpServer(
        ('127.0.0.1', 0), PatrolRequestHandler, controller,
        MapStore(root), root, token=ADMIN_TOKEN)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    return server, thread, controller


def call_full(server, method, path, body=None, token=None):
    """返回 (状态码, 解析后的响应体, 响应头)。"""
    headers = {}
    payload = None
    if body is not None:
        payload = json.dumps(body).encode('utf-8')
        headers['Content-Type'] = 'application/json'
    if token:
        headers['Authorization'] = 'Bearer ' + token
    connection = http.client.HTTPConnection(
        '127.0.0.1', server.server_port, timeout=3)
    connection.request(method, path, body=payload, headers=headers)
    response = connection.getresponse()
    data = response.read()
    response_headers = {key.lower(): value for key, value in response.getheaders()}
    connection.close()
    try:
        return response.status, json.loads(data), response_headers
    except ValueError:
        return response.status, data, response_headers


def call(server, method, path, body=None, token=None, raw=False):
    status, parsed, _headers = call_full(server, method, path, body, token)
    return status, parsed


def _with_server(test):
    with tempfile.TemporaryDirectory() as directory:
        server, thread, controller = start_server(directory)
        try:
            test(server, controller)
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=2)


def test_default_entry_is_station_and_admin_is_separate():
    """默认首页是工位端；管理端放在 /admin，由工位页面的管理员入口进入。"""
    def run(server, _controller):
        for path in ('/', '/station', '/station/', '/station.html'):
            status, data = call(server, 'GET', path, raw=True)
            assert status == 200, path
            assert data == b'station', path + ' 应该返回工位端页面'
        for path in ('/admin', '/admin/', '/admin.html', '/index.html'):
            status, data = call(server, 'GET', path, raw=True)
            assert status == 200, path
            assert data == b'admin', path + ' 应该返回管理端页面'
    _with_server(run)


def test_station_page_links_to_admin_entry():
    """工位页面必须提供管理员入口。"""
    with tempfile.TemporaryDirectory() as directory:
        root = Path(directory)
        (root / 'index.html').write_text('admin', encoding='utf-8')
        (root / 'station.html').write_text(
            '<a class="admin-entry" href="/admin">管理员入口</a>', encoding='utf-8')
        controller = Controller()
        server = PatrolHttpServer(
            ('127.0.0.1', 0), PatrolRequestHandler, controller,
            MapStore(root), root, token=ADMIN_TOKEN)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            status, data = call(server, 'GET', '/', raw=True)
            assert status == 200
            assert b'href="/admin"' in data
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=2)


def test_station_api_requires_login():
    def run(server, _controller):
        status, _ = call(server, 'GET', '/api/my/state')
        assert status == 401
        status, _ = call(
            server, 'POST', '/api/my/count', {'item_id': 'item-1', 'delta': 1})
        assert status == 401
    _with_server(run)


def test_login_rejects_bad_credentials():
    def run(server, _controller):
        status, data = call(
            server, 'POST', '/api/login',
            {'username': 'gongwei1', 'password': 'wrong'})
        # 凭据不对是 401（未认证），不是 400（请求格式不对）：
        # 工位上看到 400 会误以为参数写错了。
        assert status == 401, status
        assert '错误' in data['error']
        # 请求本身不合法（没填账号）仍然是 400
        status, data = call(server, 'POST', '/api/login', {'username': ''})
        assert status == 400, status
        # 凭据错误与"被限流"必须是两种语义
        status, _ = call(
            server, 'POST', '/api/login',
            {'username': 'locked', 'password': 'whatever'})
        assert status == 429, status
    _with_server(run)


def test_station_session_is_scoped_to_its_own_station():
    def run(server, controller):
        status, data = call(
            server, 'POST', '/api/login',
            {'username': CREDENTIALS[0], 'password': CREDENTIALS[1]})
        assert status == 200
        token = data['token']

        status, state = call(server, 'GET', '/api/my/state', token=token)
        assert status == 200
        assert state['state']['station']['id'] == 'station-1'

        # 客户端伪造 station_id 必须被忽略：服务端只认会话里的工位
        status, _ = call(
            server, 'POST', '/api/my/count',
            {'item_id': 'item-1', 'delta': 1, 'station_id': 'station-9'},
            token=token)
        assert status == 200
        assert controller.count_calls[-1][0] == 'station-1'
        assert all(sid == 'station-1' for sid in controller.station_ids_seen)
    _with_server(run)


def test_station_token_cannot_reach_admin_api():
    def run(server, _controller):
        _status, data = call(
            server, 'POST', '/api/login',
            {'username': CREDENTIALS[0], 'password': CREDENTIALS[1]})
        token = data['token']
        for method, path, body in (
            ('GET', '/api/state', None),
            ('GET', '/api/stations', None),
            ('GET', '/api/missions', None),
            ('POST', '/api/mission/start', {}),
            ('PUT', '/api/stations', {'stations': []}),
            ('POST', '/api/station/jobs/complete', {'job_id': 'job-1'}),
        ):
            status, _ = call(server, method, path, body, token=token)
            assert status == 401, method + ' ' + path + ' -> ' + str(status)
    _with_server(run)


def test_admin_token_cannot_use_station_api():
    """管理端令牌没有工位身份，工位接口必须拒绝它。"""
    def run(server, _controller):
        status, _ = call(server, 'GET', '/api/my/state', token=ADMIN_TOKEN)
        assert status == 401
    _with_server(run)


def test_admin_token_still_reaches_admin_api():
    def run(server, controller):
        status, data = call(server, 'GET', '/api/state', token=ADMIN_TOKEN)
        assert status == 200
        status, data = call(server, 'GET', '/api/stations', token=ADMIN_TOKEN)
        assert status == 200
        assert data['stations'][0]['id'] == 'station-1'
        status, _ = call(
            server, 'PUT', '/api/stations', {'stations': []}, token=ADMIN_TOKEN)
        assert status == 200
        assert controller.saved_stations == {'stations': []}
    _with_server(run)


def test_logout_invalidates_session():
    def run(server, _controller):
        _status, data = call(
            server, 'POST', '/api/login',
            {'username': CREDENTIALS[0], 'password': CREDENTIALS[1]})
        token = data['token']
        status, _ = call(server, 'POST', '/api/logout', {}, token=token)
        assert status == 200
        status, _ = call(server, 'GET', '/api/my/state', token=token)
        assert status == 401
    _with_server(run)


def test_login_rate_limit_returns_429():
    """登录被限流时必须返回 429 并带 Retry-After。"""
    def run(server, _controller):
        status, data, headers = call_full(
            server, 'POST', '/api/login',
            {'username': 'locked', 'password': 'whatever-password'})
        assert status == 429, status
        assert headers.get('retry-after') == '120', headers
        assert '重试' in data['error'], data
    _with_server(run)


def test_login_passes_client_ip_to_controller():
    """限流需要来源 IP，必须由 HTTP 层传下去。"""
    def run(server, controller):
        call(server, 'POST', '/api/login',
             {'username': CREDENTIALS[0], 'password': CREDENTIALS[1]})
        assert controller.login_calls == [(CREDENTIALS[0], '127.0.0.1')], \
            controller.login_calls
    _with_server(run)


def test_auth_endpoints_are_admin_only():
    def run(server, controller):
        assert call(server, 'GET', '/api/auth/events')[0] == 401
        assert call(server, 'POST', '/api/auth/unlock', {'username': 'x'})[0] == 401

        _status, login = call(server, 'POST', '/api/login',
                              {'username': CREDENTIALS[0],
                               'password': CREDENTIALS[1]})
        token = login['token']
        assert call(server, 'GET', '/api/auth/events', token=token)[0] == 401
        assert call(server, 'POST', '/api/auth/unlock',
                    {'username': 'x'}, token=token)[0] == 401

        status, data = call(server, 'GET', '/api/auth/events', token=ADMIN_TOKEN)
        assert status == 200, data
        assert data['events'][0]['username'] == 'oKaShi'
        assert data['locks'][0]['target'] == 'oKaShi'
        assert data['policy']['min_password_length'] == 8

        status, data = call(server, 'POST', '/api/auth/unlock',
                            {'username': 'oKaShi'}, token=ADMIN_TOKEN)
        assert status == 200, data
        assert data['cleared'] == 2
        assert controller.unlocked == {'username': 'oKaShi'}
    _with_server(run)


def test_localization_endpoints_are_admin_only():
    def run(server, controller):
        assert call(server, 'GET', '/api/localization')[0] == 401
        assert call(server, 'POST', '/api/localization/global-relocalize',
                    {'mode': 'global'})[0] == 401

        _status, login = call(server, 'POST', '/api/login',
                              {'username': CREDENTIALS[0],
                               'password': CREDENTIALS[1]})
        token = login['token']
        assert call(server, 'GET', '/api/localization', token=token)[0] == 401
        assert call(server, 'POST', '/api/localization/global-relocalize',
                    {'mode': 'global'}, token=token)[0] == 401

        status, data = call(server, 'GET', '/api/localization', token=ADMIN_TOKEN)
        assert status == 200, data
        assert data['localization']['verdict'] == 'lost'
        assert data['localization']['service_ready'] is True

        status, data = call(
            server, 'POST', '/api/localization/global-relocalize',
            {'mode': 'global', 'updates': 10}, token=ADMIN_TOKEN)
        assert status == 200, data
        assert controller.relocalized == {'mode': 'global', 'updates': 10}
    _with_server(run)


def test_missing_token_config_keeps_local_admin_open():
    """未配置管理员令牌时（本机开发）保持既有放行行为。"""
    with tempfile.TemporaryDirectory() as directory:
        root = Path(directory)
        (root / 'index.html').write_text('admin', encoding='utf-8')
        (root / 'station.html').write_text('station', encoding='utf-8')
        controller = Controller()
        server = PatrolHttpServer(
            ('127.0.0.1', 0), PatrolRequestHandler, controller,
            MapStore(root), root, token='')
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            status, _ = call(server, 'GET', '/api/state')
            assert status == 200
            # 但工位接口仍然要求登录
            status, _ = call(server, 'GET', '/api/my/state')
            assert status == 401
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=2)
