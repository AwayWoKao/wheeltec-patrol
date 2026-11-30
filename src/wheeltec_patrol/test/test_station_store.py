"""工位配置 / 计数 / 账号 的单元测试（不依赖 ROS，可直接用 python 运行）。"""
import json
import tempfile
import time
from pathlib import Path

from wheeltec_patrol.auth import SessionStore, hash_password, verify_password
from wheeltec_patrol.stations import StationError, StationStore


def _station_payload(**overrides):
    payload = {
        'id': 'station-1',
        'name': '工位1',
        'username': 'gongwei1',
        'mode': 'manual',
        'threshold': 0,
        'cooldown_seconds': 30,
        'point_ids': ['p1'],
        'items': [
            {'id': 'item-a', 'name': 'A 料', 'count': 0, 'threshold': 5},
            {'id': 'item-b', 'name': 'B 料', 'count': 0, 'threshold': 0},
        ],
    }
    payload.update(overrides)
    return payload


def _store(directory):
    return StationStore(Path(directory) / 'stations.json')


# ── 密码与会话 ──

def test_password_hash_roundtrip():
    stored = hash_password('gongwei-1234', iterations=1000)
    assert stored.startswith('pbkdf2_sha256$1000$')
    assert verify_password('gongwei-1234', stored)
    assert not verify_password('gongwei-1235', stored)
    assert not verify_password('', stored)
    assert not verify_password('gongwei-1234', 'garbage')
    # 同一密码两次哈希必须不同（随机盐）
    assert hash_password('gongwei-1234', iterations=1000) != stored


def test_password_length_rules():
    for bad in ('', 'abc'):
        try:
            hash_password(bad, iterations=1000)
        except ValueError:
            continue
        raise AssertionError('过短的密码被接受: ' + repr(bad))


def test_session_lifecycle():
    clock = {'now': 1000.0}
    sessions = SessionStore(ttl=10.0, clock=lambda: clock['now'])
    token, expires = sessions.create('station', 'station-1')
    assert expires == 1010.0
    session = sessions.resolve(token)
    assert session['role'] == 'station'
    assert session['station_id'] == 'station-1'
    clock['now'] = 1011.0
    assert sessions.resolve(token) is None
    assert sessions.count() == 0


def test_session_revoke_station():
    sessions = SessionStore()
    first, _ = sessions.create('station', 'station-1')
    second, _ = sessions.create('station', 'station-1')
    other, _ = sessions.create('station', 'station-2')
    assert sessions.revoke_station('station-1') == 2
    assert sessions.resolve(first) is None
    assert sessions.resolve(second) is None
    assert sessions.resolve(other) is not None


# ── 配置存储 ──

def test_store_roundtrip_hides_password_hash():
    with tempfile.TemporaryDirectory() as directory:
        store = _store(directory)
        saved = store.replace_all([_station_payload()], known_points={'p1'})
        assert len(saved) == 1
        public = store.public_stations()[0]
        assert 'password_hash' not in public
        assert public['has_password'] is False
        assert [item['name'] for item in public['items']] == ['A 料', 'B 料']
        # 重新读盘仍一致
        assert store.reload()[0]['point_ids'] == ['p1']


def test_replace_all_keeps_password_hash_when_not_resubmitted():
    with tempfile.TemporaryDirectory() as directory:
        store = _store(directory)
        store.replace_all([_station_payload(password='secret-1')], {'p1'})
        before = store.get('station-1')['password_hash']
        assert before
        store.replace_all([_station_payload(name='工位一号')], {'p1'})
        after = store.get('station-1')['password_hash']
        assert after == before
        assert store.get('station-1')['name'] == '工位一号'


def test_password_survives_reload_and_restart():
    """回归：密码哈希必须在重新读盘 / 服务重启之后依然可用。

    2026-09-28 定位的 bug：StationStore._load_locked() 调 normalize_station 时
    没传 existing，而 normalize_station 只从 existing 取 password_hash，于是
    每次加载都把哈希清成空串；之后任何一次落盘（改计数、改模式、保存工位列表）
    都会把这个空串写回磁盘，哈希被永久抹掉。

    现场表现：设完密码能用一阵，服务一重启就"密码错误"，100% 复现；
    旧测试之所以没抓住，是因为它们只在同一个实例上"设完立刻登录"，
    从没断言哈希能活过一次 reload。
    """
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / 'stations.json'
        store = StationStore(path)
        store.replace_all([_station_payload(password='gongwei-1234')], {'p1'})
        assert store.authenticate('gongwei1', 'gongwei-1234') is not None

        # 1) 显式 reload（同一进程）
        store.reload()
        assert store.authenticate('gongwei1', 'gongwei-1234') is not None

        # 2) 新实例 = 服务重启（内存缓存从零开始，必须从文件恢复哈希）
        restarted = StationStore(path)
        assert restarted.authenticate('gongwei1', 'gongwei-1234') is not None
        assert restarted.public_stations()[0]['has_password'] is True
        # 错误密码仍然必须被拒（别把校验改松了）
        assert restarted.authenticate('gongwei1', 'gongwei-4321') is None


def test_count_update_does_not_wipe_password():
    """回归：改计数/改模式（都会触发落盘）不能把密码哈希写空。"""
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / 'stations.json'
        store = StationStore(path)
        store.replace_all([_station_payload(password='gongwei-1234')], {'p1'})
        before = store.get('station-1')['password_hash']
        assert before

        store.adjust_count('station-1', 'item-a', 3)
        store.set_mode('station-1', 'auto')
        store.reset_counts('station-1')

        assert store.get('station-1')['password_hash'] == before
        on_disk = json.loads(path.read_text(encoding='utf-8'))['stations'][0]
        assert on_disk['password_hash'] == before
        assert StationStore(path).authenticate(
            'gongwei1', 'gongwei-1234') is not None


def test_replace_all_ignores_client_supplied_hash():
    """管理端 PUT 不能直接塞 password_hash（否则绕过密码强度校验）。"""
    with tempfile.TemporaryDirectory() as directory:
        path = Path(directory) / 'stations.json'
        store = StationStore(path)
        store.replace_all([_station_payload(password='gongwei-1234')], {'p1'})
        before = store.get('station-1')['password_hash']

        payload = _station_payload()
        payload['password_hash'] = 'pbkdf2_sha256$1000$AAAA$BBBB'
        store.replace_all([payload], {'p1'})

        # 客户端塞的哈希必须被忽略，原哈希保持不变
        assert store.get('station-1')['password_hash'] == before
        assert store.authenticate('gongwei1', 'gongwei-1234') is not None


def test_replace_all_rejects_unknown_point():
    with tempfile.TemporaryDirectory() as directory:
        store = _store(directory)
        try:
            store.replace_all([_station_payload(point_ids=['ghost'])], {'p1'})
        except StationError as error:
            assert '停车点' in str(error)
        else:
            raise AssertionError('绑定了不存在的停车点却通过了校验')


def test_replace_all_rejects_duplicate_username():
    with tempfile.TemporaryDirectory() as directory:
        store = _store(directory)
        try:
            store.replace_all([
                _station_payload(),
                _station_payload(id='station-2', name='工位2'),
            ], {'p1'})
        except StationError as error:
            assert '重复' in str(error)
        else:
            raise AssertionError('重复账号通过了校验')


def test_replace_all_rejects_bad_mode():
    with tempfile.TemporaryDirectory() as directory:
        store = _store(directory)
        try:
            store.replace_all([_station_payload(mode='sometimes')], {'p1'})
        except StationError:
            return
        raise AssertionError('非法模式通过了校验')


# ── 计数 ──

def test_adjust_count_clamps_at_zero():
    with tempfile.TemporaryDirectory() as directory:
        store = _store(directory)
        store.replace_all([_station_payload()], {'p1'})
        item = store.adjust_count('station-1', 'item-a', 3)
        assert item['count'] == 3
        item = store.adjust_count('station-1', 'item-a', -10)
        assert item['count'] == 0
        item = store.adjust_count('station-1', 'item-a', 2)
        assert store.reset_counts('station-1')['items'][0]['count'] == 0


def test_adjust_count_rejects_unknown_item():
    with tempfile.TemporaryDirectory() as directory:
        store = _store(directory)
        store.replace_all([_station_payload()], {'p1'})
        try:
            store.adjust_count('station-1', 'nope', 1)
        except StationError:
            return
        raise AssertionError('不存在的物品被接受')


# ── 阈值判定 ──

def test_ready_points_uses_item_threshold():
    with tempfile.TemporaryDirectory() as directory:
        store = _store(directory)
        store.replace_all([_station_payload()], {'p1'})
        station = store.get('station-1')
        assert store.ready_points(station) == []
        for _ in range(4):
            store.adjust_count('station-1', 'item-a', 1)
        station = store.get('station-1')
        assert store.ready_points(station) == []
        store.adjust_count('station-1', 'item-a', 1)
        station = store.get('station-1')
        assert store.ready_points(station) == ['p1']


def test_ready_points_uses_station_total_threshold():
    with tempfile.TemporaryDirectory() as directory:
        store = _store(directory)
        # 单件都不设阈值，只有工位总数达到 3 才叫车
        store.replace_all([_station_payload(threshold=3)], {'p1'})
        store.adjust_count('station-1', 'item-a', 2)
        store.adjust_count('station-1', 'item-b', 1)
        station = store.get('station-1')
        assert store.ready_points(station) == ['p1']


def test_ready_points_honours_item_point_override():
    with tempfile.TemporaryDirectory() as directory:
        store = _store(directory)
        payload = _station_payload(point_ids=['p1', 'p2'])
        payload['items'][0]['point_id'] = 'p2'
        payload['items'][0]['threshold'] = 1
        store.replace_all([payload], {'p1', 'p2'})
        store.adjust_count('station-1', 'item-a', 1)
        station = store.get('station-1')
        assert store.ready_points(station) == ['p2']


# ── 账号 ──

def test_authenticate_success_and_failure():
    with tempfile.TemporaryDirectory() as directory:
        store = _store(directory)
        store.replace_all([_station_payload()], {'p1'})
        store.set_password('station-1', 'gongwei-1234')
        assert store.authenticate('gongwei1', 'gongwei-1234')['id'] == 'station-1'
        assert store.authenticate('gongwei1', 'wrong') is None
        assert store.authenticate('nobody', 'gongwei-1234') is None
        assert store.authenticate('', '') is None
