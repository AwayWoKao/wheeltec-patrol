import http.client
import json
import math
import threading
import time

from gdut_patrol.map_store import MapStore
from gdut_patrol.web_server import PatrolHttpServer, PatrolRequestHandler
from gdut_patrol.patrol_node import (
    _normalize_yaw, _INITIAL_POSE_COVARIANCE, _amcl_status,
)
from gdut_patrol.pickup_qr import PickupQrSettings


# ─────────────────────────── HTTP mock tests ───────────────────────────


class Controller:
    def __init__(self):
        self.started = 0
        self.last_initial_pose = None
        self.relocalization_started = 0
        self.relocalization_aborted = 0
        self.relocalization_refusal = None

    def log_http(self, _message):
        pass

    def snapshot(self):
        return {
            'status': 'idle',
            'amcl': {'status': 'disconnected', 'age_seconds': None},
        }

    def start_mission(self, _payload):
        self.started += 1
        return None

    def pause_mission(self, _payload):
        return None

    def resume_mission(self, _payload):
        return None

    def skip_point(self, _payload):
        return None

    def cancel_mission(self, _payload):
        return None

    def set_initial_pose(self, payload):
        self.last_initial_pose = payload
        return {'x': payload['x'], 'y': payload['y'], 'yaw': payload['yaw']}

    # ── 全局重定位流程（搜索后端）──

    def relocalization_status(self, _payload=None):
        return {'enabled': True, 'state': 'idle', 'active': False}

    def start_relocalization(self, payload):
        if self.relocalization_refusal:
            raise RuntimeError(self.relocalization_refusal)
        self.relocalization_started += 1
        self.last_relocalization_payload = payload
        return {'relocalization': {'state': 'rotate', 'active': True}}

    def abort_relocalization(self, _payload=None):
        self.relocalization_aborted += 1
        return {'relocalization': {'state': 'idle', 'active': False}}


def start_server(tmp_path, token='0123456789abcdef'):
    (tmp_path / 'index.html').write_text('ok', encoding='utf-8')
    controller = Controller()
    server = PatrolHttpServer(
        ('127.0.0.1', 0),
        PatrolRequestHandler,
        controller,
        MapStore(tmp_path),
        tmp_path,
        token=token,
    )
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    return server, thread, controller


def request(server, method, path, body=None, headers=None):
    conn = http.client.HTTPConnection('127.0.0.1', server.server_port, timeout=2)
    conn.request(method, path, body=body, headers=headers or {})
    response = conn.getresponse()
    data = response.read()
    conn.close()
    return response.status, data


# ── 1. Token auth tests ──

def test_api_rejects_missing_token(tmp_path):
    server, thread, _ = start_server(tmp_path)
    try:
        status, _ = request(server, 'GET', '/api/state')
        assert status == 401
    finally:
        server.shutdown(); server.server_close(); thread.join(timeout=2)


def test_api_accepts_correct_token(tmp_path):
    server, thread, _ = start_server(tmp_path)
    try:
        status, body = request(
            server, 'GET', '/api/state',
            headers={'Authorization': 'Bearer 0123456789abcdef'},
        )
        assert status == 200
        assert b'"idle"' in body
    finally:
        server.shutdown(); server.server_close(); thread.join(timeout=2)


def test_pickup_qr_switch_is_admin_only_and_defaults_off(tmp_path):
    server, thread, controller = start_server(tmp_path)
    settings = PickupQrSettings(tmp_path / 'pickup-qr.json')
    controller.pickup_qr_settings = lambda _payload: settings.snapshot()
    controller.save_pickup_qr_settings = settings.save
    path = '/api/settings/pickup-qr'
    headers = {'Authorization': 'Bearer 0123456789abcdef', 'Content-Type': 'application/json'}
    try:
        assert request(server, 'PUT', path, body=b'{"enabled":true}')[0] == 401
        status, body = request(server, 'GET', path, headers=headers)
        assert status == 200 and json.loads(body)['enabled'] is False
        status, body = request(server, 'PUT', path, b'{"enabled":true}', headers)
        assert status == 200 and json.loads(body)['enabled'] is True
        status, body = request(server, 'PUT', path, b'{"enabled":false}', headers)
        assert status == 200 and json.loads(body)['enabled'] is False
    finally:
        server.shutdown(); server.server_close(); thread.join(timeout=2)

# ── 2. Original restored tests: unauthorised mission start ──

def test_unauthorized_mission_start_never_reaches_controller(tmp_path):
    """ORIGINAL: unauthorised POST /api/mission/start must not reach controller."""
    server, thread, controller = start_server(tmp_path)
    try:
        status, _ = request(
            server, 'POST', '/api/mission/start',
            body=b'{}',
            headers={'Content-Type': 'application/json'},
        )
        assert status == 401
        assert controller.started == 0
    finally:
        server.shutdown(); server.server_close(); thread.join(timeout=2)


def test_unauthorized_initial_pose_never_reaches_controller(tmp_path):
    """Same pattern for /api/localization/initial-pose."""
    server, thread, controller = start_server(tmp_path)
    try:
        status, _ = request(
            server, 'POST', '/api/localization/initial-pose',
            body=b'{}',
            headers={'Content-Type': 'application/json'},
        )
        assert status == 401
        assert controller.last_initial_pose is None
    finally:
        server.shutdown(); server.server_close(); thread.join(timeout=2)


# ── 3. Original negative Content-Length tests ──

def test_negative_content_length_rejected_for_mission(tmp_path):
    """ORIGINAL: negative Content-Length on mission route."""
    server, thread, _ = start_server(tmp_path)
    try:
        status, _ = request(
            server, 'POST', '/api/mission/start',
            body=b'',
            headers={
                'Authorization': 'Bearer 0123456789abcdef',
                'Content-Type': 'application/json',
                'Content-Length': '-1',
            },
        )
        assert status == 400
    finally:
        server.shutdown(); server.server_close(); thread.join(timeout=2)


def test_negative_content_length_rejected_for_initial_pose(tmp_path):
    """Same pattern for initial-pose route."""
    server, thread, _ = start_server(tmp_path)
    try:
        status, _ = request(
            server, 'POST', '/api/localization/initial-pose',
            body=b'',
            headers={
                'Authorization': 'Bearer 0123456789abcdef',
                'Content-Type': 'application/json',
                'Content-Length': '-1',
            },
        )
        assert status == 400
    finally:
        server.shutdown(); server.server_close(); thread.join(timeout=2)


# ── 4. Initial pose API tests ──

def test_initial_pose_valid(tmp_path):
    server, thread, controller = start_server(tmp_path)
    try:
        body = '{"x":1.0,"y":2.0,"yaw":0.5}'.encode('utf-8')
        status, data = request(
            server, 'POST', '/api/localization/initial-pose',
            body=body,
            headers={
                'Authorization': 'Bearer 0123456789abcdef',
                'Content-Type': 'application/json',
            },
        )
        assert status == 200
        result = __import__('json').loads(data)
        assert result['ok'] is True
        assert controller.last_initial_pose == {'x': 1.0, 'y': 2.0, 'yaw': 0.5}
    finally:
        server.shutdown(); server.server_close(); thread.join(timeout=2)


def test_initial_pose_missing_field(tmp_path):
    server, thread, _ = start_server(tmp_path)
    try:
        body = '{"x":1.0}'.encode('utf-8')
        status, data = request(
            server, 'POST', '/api/localization/initial-pose',
            body=body,
            headers={
                'Authorization': 'Bearer 0123456789abcdef',
                'Content-Type': 'application/json',
            },
        )
        assert status == 400
        result = __import__('json').loads(data)
        assert 'y' in result.get('error', '')
    finally:
        server.shutdown(); server.server_close(); thread.join(timeout=2)


def test_initial_pose_nan(tmp_path):
    server, thread, _ = start_server(tmp_path)
    try:
        body = '{"x":"notanumber","y":2.0,"yaw":0.5}'.encode('utf-8')
        status, data = request(
            server, 'POST', '/api/localization/initial-pose',
            body=body,
            headers={
                'Authorization': 'Bearer 0123456789abcdef',
                'Content-Type': 'application/json',
            },
        )
        assert status == 400
    finally:
        server.shutdown(); server.server_close(); thread.join(timeout=2)


def test_initial_pose_infinity(tmp_path):
    server, thread, _ = start_server(tmp_path)
    try:
        body = '{"x":1.0,"y":2.0,"yaw":"Infinity"}'.encode('utf-8')
        status, data = request(
            server, 'POST', '/api/localization/initial-pose',
            body=body,
            headers={
                'Authorization': 'Bearer 0123456789abcdef',
                'Content-Type': 'application/json',
            },
        )
        assert status == 400
    finally:
        server.shutdown(); server.server_close(); thread.join(timeout=2)


# ── 5. AMCL state field and pure-function tests ──

def test_state_has_amcl_field(tmp_path):
    server, thread, _ = start_server(tmp_path)
    try:
        status, data = request(
            server, 'GET', '/api/state',
            headers={'Authorization': 'Bearer 0123456789abcdef'},
        )
        assert status == 200
        result = __import__('json').loads(data)
        amcl = result.get('state', {}).get('amcl', {})
        assert amcl.get('status') in ('disconnected', 'online', 'stale')
        assert 'age_seconds' in amcl
    finally:
        server.shutdown(); server.server_close(); thread.join(timeout=2)


def test_amcl_status_pure_function():
    """_amcl_status() with time.monotonic() based freshness."""
    # disconnected
    s, a = _amcl_status(None)
    assert s == 'disconnected'
    assert a is None

    # online: just now
    now = time.monotonic()
    s, a = _amcl_status(now)
    assert s == 'online'
    assert a is not None and a < 0.1

    # stale: fake a value 10s in the past (monotonic is real, so we can't mock it
    # directly without patching; but we can test the logic via the helper).
    # We'll test with a very small stale_seconds.
    s, a = _amcl_status(now, stale_seconds=0.0)
    assert s == 'stale'
    assert a is not None


def test_amcl_stale_after_3s():
    """Verify that when age > 3, status becomes 'stale' via helper."""
    now = time.monotonic()
    # After 3.0 seconds, it's stale
    s, a = _amcl_status(now - 3.5)
    assert s == 'stale'
    assert a is not None and a > 3.0

    s, a = _amcl_status(now - 2.5)
    assert s == 'online'
    assert a is not None


# ── 6. 全局重定位流程的接口（管理员专用：启动 / 状态 / 中止）──

def test_relocalization_endpoints_require_admin_token(tmp_path):
    """会动车的接口必须走管理员鉴权，未授权时不能到达控制器。"""
    server, thread, controller = start_server(tmp_path)
    try:
        status, _ = request(
            server, 'POST', '/api/relocalization/start',
            body=b'{}',
            headers={'Content-Type': 'application/json'},
        )
        assert status == 401
        status, _ = request(server, 'GET', '/api/relocalization')
        assert status == 401
        assert controller.relocalization_started == 0
    finally:
        server.shutdown(); server.server_close(); thread.join(timeout=2)


def test_relocalization_start_and_abort_reach_controller(tmp_path):
    server, thread, controller = start_server(tmp_path)
    try:
        headers = {
            'Authorization': 'Bearer 0123456789abcdef',
            'Content-Type': 'application/json',
        }
        status, data = request(
            server, 'POST', '/api/relocalization/start',
            body=b'{"overrides":{"explore_distance":1.0}}', headers=headers)
        assert status == 200
        assert b'"active": true' in data
        assert controller.relocalization_started == 1
        assert controller.last_relocalization_payload == {
            'overrides': {'explore_distance': 1.0}}

        status, data = request(
            server, 'POST', '/api/relocalization/abort', body=b'{}',
            headers=headers)
        assert status == 200
        assert controller.relocalization_aborted == 1

        status, data = request(server, 'GET', '/api/relocalization',
                               headers=headers)
        assert status == 200
        assert b'"state": "idle"' in data
    finally:
        server.shutdown(); server.server_close(); thread.join(timeout=2)


def test_relocalization_refusal_is_409_with_reason(tmp_path):
    """预检拒绝（有任务/栈没起）必须带明确原因回到操作员，而不是静默失败。"""
    server, thread, controller = start_server(tmp_path)
    try:
        controller.relocalization_refusal = '有巡逻任务在进行中（running），请先取消或等它结束'
        status, data = request(
            server, 'POST', '/api/relocalization/start',
            body=b'{}',
            headers={
                'Authorization': 'Bearer 0123456789abcdef',
                'Content-Type': 'application/json',
            },
        )
        assert status == 409
        assert '巡逻任务' in data.decode('utf-8')
        assert controller.relocalization_started == 0
    finally:
        server.shutdown(); server.server_close(); thread.join(timeout=2)


# ── 7. Pure-function tests ──

def test_normalize_yaw():
    """atan2(sin, cos) returns yaw in [-pi, pi]. -pi stays -pi (boundary)."""
    assert abs(_normalize_yaw(0.0)) < 1e-10
    assert abs(_normalize_yaw(math.pi) - math.pi) < 1e-10
    n = _normalize_yaw(-math.pi)
    assert abs(n + math.pi) < 1e-10 or abs(n - math.pi) < 1e-10
    assert abs(_normalize_yaw(3 * math.pi) - math.pi) < 1e-10
    n2 = _normalize_yaw(-3 * math.pi)
    assert abs(n2 + math.pi) < 1e-10 or abs(n2 - math.pi) < 1e-10
    assert abs(_normalize_yaw(0.5) - 0.5) < 1e-10


def test_initial_pose_covariance():
    assert len(_INITIAL_POSE_COVARIANCE) == 36
    assert _INITIAL_POSE_COVARIANCE[0] == 0.25
    assert _INITIAL_POSE_COVARIANCE[7] == 0.25
    assert abs(_INITIAL_POSE_COVARIANCE[35] - 0.06853891945200942) < 1e-10
    for i in range(36):
        if i not in (0, 7, 35):
            assert _INITIAL_POSE_COVARIANCE[i] == 0.0
