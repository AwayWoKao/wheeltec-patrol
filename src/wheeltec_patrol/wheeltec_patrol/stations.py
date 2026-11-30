"""工位（station）配置与计数存储。

关系模型（多对多，对应现场“一个停车点可能被多个工位共用”）：

    工位 ──< 物品（每个物品独立计数与阈值）
    工位 >──< 停车点        station['point_ids']
    物品 ──> 停车点（可选） item['point_id']

一个工位通常绑定一个停车点；若同一工位的不同物品放在不同位置，可以给
物品单独指定 point_id。多个工位绑定同一个停车点时，谁先请求就先到谁那里，
后到的同点请求会并入同一次行程（见 station_scheduler.py）。

触发规则：
    任一物品 count >= threshold（该物品 threshold > 0）
    或 工位总计数 >= station['threshold']（threshold > 0）

配置文件为 JSON，写入采用“临时文件 + 原子替换”，与 MapStore 一致。
工位密码只保存 PBKDF2 哈希，明文既不落盘也不出接口。
"""
import json
import threading
import time
from copy import deepcopy
from pathlib import Path

from .auth import dummy_hash, hash_password, verify_password

MAX_STATIONS = 64
MAX_ITEMS = 32
MAX_COUNT = 1_000_000
MAX_THRESHOLD = 1_000_000
MAX_COOLDOWN_SECONDS = 86_400
MODES = ('manual', 'auto')
DEFAULT_STATIONS_FILE = 'stations.json'


class StationError(ValueError):
    """工位配置或操作不合法（会被 Web 层转成 400）。"""


def _as_int(value, name, minimum=0, maximum=MAX_COUNT):
    if isinstance(value, bool):
        raise StationError(name + ' 必须是整数')
    if isinstance(value, float) and not value.is_integer():
        raise StationError(name + ' 必须是整数')
    try:
        number = int(value)
    except (TypeError, ValueError):
        raise StationError(name + ' 必须是整数')
    if not minimum <= number <= maximum:
        raise StationError(name + ' 超出范围 (' + str(minimum) + '..' + str(maximum) + ')')
    return number


def _as_text(value, name, max_length, required=False):
    text = str(value if value is not None else '').strip()
    if required and not text:
        raise StationError(name + ' 不能为空')
    if len(text) > max_length:
        raise StationError(name + ' 过长')
    return text


def normalize_item(raw, index, known_points=None, existing=None):
    """规范化一个物品条目；existing 用于保留客户端未提交的字段。"""
    if not isinstance(raw, dict):
        raise StationError('物品 ' + str(index + 1) + ' 格式不正确')
    existing = existing or {}
    item_id = _as_text(raw.get('id') or existing.get('id'), '物品 ID', 80)
    if not item_id:
        item_id = 'item-' + str(int(time.time() * 1000)) + '-' + str(index + 1)
    name = _as_text(raw.get('name', existing.get('name')), '物品名称', 60, required=True)
    count = _as_int(raw.get('count', existing.get('count', 0)), '物品计数', 0, MAX_COUNT)
    threshold = _as_int(
        raw.get('threshold', existing.get('threshold', 0)),
        '物品阈值', 0, MAX_THRESHOLD)
    point_id = _as_text(
        raw.get('point_id', existing.get('point_id')), '物品停车点', 80)
    if point_id and known_points is not None and point_id not in known_points:
        raise StationError('物品“' + name + '”绑定的停车点不存在')
    return {
        'id': item_id,
        'name': name,
        'count': count,
        'threshold': threshold,
        'point_id': point_id,
    }


def normalize_station(raw, index, known_points=None, existing=None):
    if not isinstance(raw, dict):
        raise StationError('工位 ' + str(index + 1) + ' 格式不正确')
    existing = existing or {}
    station_id = _as_text(raw.get('id') or existing.get('id'), '工位 ID', 80)
    if not station_id:
        station_id = 'station-' + str(int(time.time() * 1000)) + '-' + str(index + 1)
    name = _as_text(raw.get('name', existing.get('name')), '工位名称', 60, required=True)
    username = _as_text(
        raw.get('username', existing.get('username')), '工位账号', 40, required=True)
    mode = str(raw.get('mode', existing.get('mode', 'manual'))).strip().lower()
    if mode not in MODES:
        raise StationError('工位模式必须是 manual 或 auto')
    threshold = _as_int(
        raw.get('threshold', existing.get('threshold', 0)),
        '工位总阈值', 0, MAX_THRESHOLD)
    cooldown = _as_int(
        raw.get('cooldown_seconds', existing.get('cooldown_seconds', 30)),
        '冷却时间', 0, MAX_COOLDOWN_SECONDS)
    raw_points = raw.get('point_ids', existing.get('point_ids', []))
    if not isinstance(raw_points, list):
        raise StationError('停车点绑定必须是数组')
    point_ids = []
    for value in raw_points:
        point_id = _as_text(value, '停车点 ID', 80)
        if not point_id or point_id in point_ids:
            continue
        if known_points is not None and point_id not in known_points:
            raise StationError('工位“' + name + '”绑定了不存在的停车点')
        point_ids.append(point_id)
    if len(point_ids) > 8:
        raise StationError('一个工位最多绑定 8 个停车点')
    raw_items = raw.get('items', existing.get('items', []))
    if not isinstance(raw_items, list):
        raise StationError('物品列表必须是数组')
    if len(raw_items) > MAX_ITEMS:
        raise StationError('一个工位最多 ' + str(MAX_ITEMS) + ' 个物品')
    old_items = {item['id']: item for item in existing.get('items', [])}
    items = []
    seen_ids = set()
    for position, raw_item in enumerate(raw_items):
        item = normalize_item(
            raw_item, position, known_points,
            old_items.get(str(raw_item.get('id') or '')))
        if item['id'] in seen_ids:
            raise StationError('物品 ID 重复')
        seen_ids.add(item['id'])
        items.append(item)
    password_hash = existing.get('password_hash', '')
    if 'password' in raw and raw.get('password'):
        # 传 username 以便拒绝“密码与账号相同”
        password_hash = hash_password(str(raw['password']), username=username)
    return {
        'id': station_id,
        'name': name,
        'username': username,
        'password_hash': password_hash,
        'mode': mode,
        'threshold': threshold,
        'cooldown_seconds': cooldown,
        'point_ids': point_ids,
        'items': items,
    }


def public_station(station):
    """去掉密码哈希后的工位视图（所有出接口的地方都用它）。"""
    view = deepcopy(station)
    view.pop('password_hash', None)
    view['has_password'] = bool(station.get('password_hash'))
    return view


class StationStore(object):
    """stations.json 的读写与查询（线程安全）。"""

    def __init__(self, path=None, clock=None):
        self.path = Path(path or DEFAULT_STATIONS_FILE).expanduser()
        self._clock = clock or time.time
        self._lock = threading.RLock()
        self._stations = None

    # ---------- 持久化 ----------

    def _load_locked(self):
        if self._stations is not None:
            return self._stations
        stations = []
        try:
            raw = json.loads(self.path.read_text(encoding='utf-8'))
        except FileNotFoundError:
            raw = None
        except (OSError, ValueError) as error:
            raise StationError('工位配置文件损坏: ' + str(error))
        if isinstance(raw, dict):
            entries = raw.get('stations')
        else:
            entries = raw
        if isinstance(entries, list):
            for index, entry in enumerate(entries):
                if not isinstance(entry, dict):
                    continue
                try:
                    # existing=entry 是必须的：normalize_station 只从 existing 取
                    # password_hash（**刻意不读 raw 里的 password_hash**，否则管理端
                    # PUT 能注入任意哈希、绕过密码强度校验）。不传 existing 时
                    # existing 为空字典，哈希会在每次加载时被清成空串，再被下一次
                    # 落盘写回磁盘 —— 表现为"设了密码，过一段时间正确密码也登不上"。
                    # 2026-09-28 定位并复现过这个 bug，测试见
                    # test_station_store.py::test_password_survives_reload。
                    stations.append(normalize_station(entry, index, existing=entry))
                except StationError:
                    continue  # 单条损坏不拖垮整个文件
        self._stations = stations
        return stations

    def _save_locked(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        payload = {'version': 1, 'stations': self._stations}
        temporary = self.path.with_suffix('.json.tmp')
        temporary.write_text(
            json.dumps(payload, ensure_ascii=False, indent=2), encoding='utf-8')
        temporary.replace(self.path)

    def reload(self):
        with self._lock:
            self._stations = None
            return deepcopy(self._load_locked())

    # ---------- 查询 ----------

    def stations(self):
        with self._lock:
            return deepcopy(self._load_locked())

    def public_stations(self):
        return [public_station(item) for item in self.stations()]

    def get(self, station_id):
        with self._lock:
            for station in self._load_locked():
                if station['id'] == station_id:
                    return deepcopy(station)
        return None

    def find_by_username(self, username):
        name = str(username or '').strip()
        if not name:
            return None
        with self._lock:
            for station in self._load_locked():
                if station['username'] == name:
                    return deepcopy(station)
        return None

    def authenticate(self, username, password):
        station = self.find_by_username(username)
        if station is None:
            # 账号不存在时也做一次等价开销的哈希校验，避免用响应时间探测账号
            verify_password(str(password or ''), dummy_hash())
            return None
        if not station.get('password_hash'):
            return None
        if not verify_password(str(password or ''), station['password_hash']):
            return None
        return station

    # ---------- 修改 ----------

    def set_password(self, station_id, password):
        with self._lock:
            stations = self._load_locked()
            for station in stations:
                if station['id'] == station_id:
                    station['password_hash'] = hash_password(
                        password, username=station['username'])
                    self._save_locked()
                    return True
        raise StationError('工位不存在')

    def replace_all(self, raw_stations, known_points=None):
        """管理端整体覆盖配置；未提交 password 的工位保留原哈希。"""
        if not isinstance(raw_stations, list):
            raise StationError('stations 必须是数组')
        if len(raw_stations) > MAX_STATIONS:
            raise StationError('最多 ' + str(MAX_STATIONS) + ' 个工位')
        with self._lock:
            current = {item['id']: item for item in self._load_locked()}
            normalized = []
            for index, raw in enumerate(raw_stations):
                existing = current.get(str((raw or {}).get('id') or ''))
                normalized.append(
                    normalize_station(raw, index, known_points, existing))
            usernames = {}
            for station in normalized:
                if station['username'] in usernames:
                    raise StationError('工位账号重复: ' + station['username'])
                usernames[station['username']] = station['id']
            self._stations = normalized
            self._save_locked()
            return deepcopy(normalized)

    def update(self, station_id, mutate):
        """在锁内修改单个工位并落盘；mutate(station) 返回 True 表示有改动。"""
        with self._lock:
            stations = self._load_locked()
            for station in stations:
                if station['id'] == station_id:
                    if mutate(station):
                        self._save_locked()
                    return deepcopy(station)
        raise StationError('工位不存在')

    def adjust_count(self, station_id, item_id, delta):
        if isinstance(delta, bool) or not isinstance(delta, int):
            raise StationError('计数变化量必须是整数')
        if not -MAX_COUNT <= delta <= MAX_COUNT:
            raise StationError('计数变化量超出范围')
        result = {}

        def mutate(station):
            for item in station['items']:
                if item['id'] == item_id:
                    item['count'] = max(0, min(MAX_COUNT, item['count'] + delta))
                    result.update(deepcopy(item))
                    return True
            raise StationError('物品不存在')

        self.update(station_id, mutate)
        return result

    def set_count(self, station_id, item_id, count):
        value = _as_int(count, '计数', 0, MAX_COUNT)
        result = {}

        def mutate(station):
            for item in station['items']:
                if item['id'] == item_id:
                    item['count'] = value
                    result.update(deepcopy(item))
                    return True
            raise StationError('物品不存在')

        self.update(station_id, mutate)
        return result

    def reset_counts(self, station_id):
        def mutate(station):
            changed = False
            for item in station['items']:
                if item['count']:
                    item['count'] = 0
                    changed = True
            return changed

        return self.update(station_id, mutate)

    def set_mode(self, station_id, mode):
        value = str(mode or '').strip().lower()
        if value not in MODES:
            raise StationError('工位模式必须是 manual 或 auto')

        def mutate(station):
            if station['mode'] == value:
                return False
            station['mode'] = value
            return True

        return self.update(station_id, mutate)

    # ---------- 触发判定 ----------

    @staticmethod
    def ready_points(station, known_points=None):
        """返回该工位当前已达阈值、需要叫车的停车点 ID 列表。

        manual 模式下这些点会让工位界面出现显性的“呼叫小车”提示；
        auto 模式下调度器会直接为它们排队。
        """
        points = []
        for item in station.get('items', []):
            threshold = item.get('threshold', 0)
            if threshold > 0 and item.get('count', 0) >= threshold:
                point_id = item.get('point_id') or (
                    station['point_ids'][0] if station.get('point_ids') else '')
                if point_id and point_id not in points:
                    points.append(point_id)
        station_threshold = station.get('threshold', 0)
        total = sum(item.get('count', 0) for item in station.get('items', []))
        if station_threshold > 0 and total >= station_threshold:
            if station.get('point_ids'):
                point_id = station['point_ids'][0]
                if point_id not in points:
                    points.append(point_id)
        if known_points is not None:
            points = [item for item in points if item in known_points]
        return points
