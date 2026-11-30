import json
import math
import re
from pathlib import Path
from threading import RLock

import yaml


class MapStore:
    def __init__(self, maps_directory, mission_file=None):
        self.maps_directory = Path(maps_directory).expanduser().resolve()
        self.mission_file = Path(
            mission_file or self.maps_directory / 'patrol_missions.json'
        ).expanduser()
        self._lock = RLock()
        self._grid_cache = {}

    @staticmethod
    def _parse_yaml(path):
        data = yaml.safe_load(path.read_text(encoding='utf-8'))
        if not isinstance(data, dict):
            raise ValueError(f'Invalid map YAML: {path}')
        origin = data.get('origin')
        if not isinstance(origin, list) or len(origin) != 3:
            raise ValueError(f'Invalid origin in {path}')
        resolution = float(data['resolution'])
        origin = [float(value) for value in origin]
        occupied_thresh = float(data.get('occupied_thresh', 0.65))
        free_thresh = float(data.get('free_thresh', 0.196))
        if not math.isfinite(resolution) or resolution <= 0:
            raise ValueError(f'Invalid resolution in {path}')
        if not all(math.isfinite(value) for value in origin):
            raise ValueError(f'Invalid origin in {path}')
        if not 0 <= free_thresh < occupied_thresh <= 1:
            raise ValueError(f'Invalid occupancy thresholds in {path}')
        negate = int(data.get('negate', 0))
        if negate not in (0, 1):
            raise ValueError(f'Invalid negate value in {path}')
        image = data.get('image')
        if not isinstance(image, str) or not image:
            raise ValueError(f'Invalid image in {path}')
        return {
            'image': image,
            'mode': str(data.get('mode', 'trinary')),
            'resolution': resolution,
            'origin': origin,
            'negate': negate,
            'occupied_thresh': occupied_thresh,
            'free_thresh': free_thresh,
        }

    @staticmethod
    def _read_pgm(path):
        data = path.read_bytes()
        cursor = 0

        def token():
            nonlocal cursor
            while cursor < len(data):
                if data[cursor] == 35:
                    while cursor < len(data) and data[cursor] not in (10, 13):
                        cursor += 1
                elif data[cursor] <= 32:
                    cursor += 1
                else:
                    break
            start = cursor
            while cursor < len(data) and data[cursor] > 32:
                cursor += 1
            if start == cursor:
                raise ValueError(f'Invalid PGM image: {path}')
            return data[start:cursor]

        magic = token()
        width = int(token())
        height = int(token())
        maximum = int(token())
        if magic not in (b'P2', b'P5') or width <= 0 or height <= 0:
            raise ValueError(f'Unsupported PGM image: {path}')
        if not 0 < maximum <= 255:
            raise ValueError(f'Unsupported PGM maximum: {path}')
        if cursor < len(data) and data[cursor] == 13:
            cursor += 1
            if cursor < len(data) and data[cursor] == 10:
                cursor += 1
        elif cursor < len(data) and data[cursor] <= 32:
            cursor += 1
        if magic == b'P5':
            pixels = data[cursor:cursor + width * height]
        else:
            text = data[cursor:].decode('ascii')
            values = []
            for line in text.splitlines():
                values.extend(line.split('#', 1)[0].split())
            pixels = bytes(int(value) for value in values)
        if len(pixels) != width * height:
            raise ValueError(f'PGM pixel count mismatch: {path}')
        return width, height, maximum, pixels

    def _load_map(self, map_id):
        map_id = str(map_id)
        if Path(map_id).name != map_id or map_id in {'.', '..'}:
            raise ValueError('Invalid map_id')
        yaml_path = (self.maps_directory / f'{map_id}.yaml').resolve()
        yaml_path.relative_to(self.maps_directory)
        stamp = yaml_path.stat().st_mtime_ns
        cached = self._grid_cache.get(map_id)
        if cached and cached['stamp'] == stamp:
            return cached
        config = self._parse_yaml(yaml_path)
        image_path = (yaml_path.parent / config['image']).resolve()
        image_path.relative_to(self.maps_directory)
        width, height, maximum, pixels = self._read_pgm(image_path)
        item = {
            'id': yaml_path.stem,
            'name': yaml_path.stem,
            'yaml': yaml_path.name,
            'width': width,
            'height': height,
            'maximum': maximum,
            'pixels': pixels,
            'image_path': image_path,
            'stamp': stamp,
            **config,
        }
        self._grid_cache[map_id] = item
        return item

    def list_maps(self):
        maps = []
        if not self.maps_directory.exists():
            return maps
        for yaml_path in sorted(self.maps_directory.glob('*.yaml')):
            try:
                item = self._load_map(yaml_path.stem)
                maps.append({
                    key: value for key, value in item.items()
                    if key not in {'pixels', 'maximum', 'image_path', 'stamp', 'image'}
                })
            except (KeyError, OSError, ValueError, yaml.YAMLError):
                continue
        return maps

    def get_map(self, map_id):
        try:
            item = self._load_map(map_id)
        except (KeyError, OSError, ValueError, yaml.YAMLError):
            return None
        return {
            key: value for key, value in item.items()
            if key not in {'pixels', 'maximum', 'image_path', 'stamp', 'image'}
        }

    def image_path(self, map_id):
        return self._load_map(map_id)['image_path']

    def grid_item(self, map_id):
        """返回含像素数据的原始地图项（供定位体检等内部使用）。"""
        return self._load_map(map_id)

    def point_is_free(self, map_id, x, y, clearance_m=0.0):
        item = self._load_map(map_id)
        dx = x - item['origin'][0]
        dy = y - item['origin'][1]
        yaw = item['origin'][2]
        local_x = math.cos(yaw) * dx + math.sin(yaw) * dy
        local_y = -math.sin(yaw) * dx + math.cos(yaw) * dy
        if not (0 <= local_x < item['width'] * item['resolution']):
            return False, 'outside map bounds'
        if not (0 <= local_y < item['height'] * item['resolution']):
            return False, 'outside map bounds'
        column = int(local_x / item['resolution'])
        row = item['height'] - 1 - int(local_y / item['resolution'])
        radius = math.ceil(clearance_m / item['resolution'])
        for offset_y in range(-radius, radius + 1):
            for offset_x in range(-radius, radius + 1):
                if offset_x * offset_x + offset_y * offset_y > radius * radius:
                    continue
                check_x = column + offset_x
                check_y = row + offset_y
                if not (0 <= check_x < item['width'] and 0 <= check_y < item['height']):
                    return False, 'clearance crosses map bounds'
                value = item['pixels'][check_y * item['width'] + check_x]
                normalized = value / item['maximum']
                occupied_probability = normalized if item['negate'] else 1.0 - normalized
                if occupied_probability >= item['occupied_thresh']:
                    return False, 'inside obstacle clearance'
                if occupied_probability > item['free_thresh']:
                    return False, 'inside unknown clearance'
        return True, ''

    # ---- 特殊停车点（地图级：初始点/卸货点）----

    def special_points_path(self, map_id):
        return self.maps_directory / f"{map_id}.special.json"

    def load_special_points(self, map_id):
        path = self.special_points_path(map_id)
        if not path.exists():
            return {}
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            return {}
        return data if isinstance(data, dict) else {}

    def save_special_points(self, map_id, payload):
        if not isinstance(payload, dict):
            raise ValueError("special points must be a JSON object")
        self._load_map(map_id)  # 地图不存在直接报错
        result = {}
        for role in ("start", "unload"):
            point = payload.get(role)
            if point is None:
                continue
            if not isinstance(point, dict):
                raise ValueError(f"{role} must be an object")
            try:
                x = float(point["x"])
                y = float(point["y"])
                yaw = float(point.get("yaw", 0.0))
            except (KeyError, TypeError, ValueError) as error:
                raise ValueError(f"{role} needs numeric x/y") from error
            if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(yaw)):
                raise ValueError(f"{role} coordinates must be finite")
            free, reason = self.point_is_free(map_id, x, y, clearance_m=0.35)
            if not free:
                raise ValueError(f"{role} is not usable: {reason}")
            default_name = "初始点" if role == "start" else "卸货点"
            result[role] = {
                "x": x, "y": y, "yaw": yaw,
                "name": str(point.get("name") or default_name)[:40],
            }
        if "start" in result and "unload" in result:
            distance = math.hypot(result["start"]["x"] - result["unload"]["x"],
                                  result["start"]["y"] - result["unload"]["y"])
            if distance < 0.5:
                raise ValueError("start and unload must be at least 0.5 m apart")
        for key, maximum in (("unload_threshold", 1000), ("unload_wait_seconds", 3600)):
            if payload.get(key) is None:
                continue
            try:
                value = int(payload[key])
            except (TypeError, ValueError) as error:
                raise ValueError(f"{key} must be an integer") from error
            if not 0 <= value <= maximum:
                raise ValueError(f"{key} is out of range")
            result[key] = value
        with self._lock:
            path = self.special_points_path(map_id)
            path.parent.mkdir(parents=True, exist_ok=True)
            temporary = path.with_suffix(".json.tmp")
            temporary.write_text(json.dumps(result, ensure_ascii=False, indent=2),
                                 encoding="utf-8")
            temporary.replace(path)
        return result

    def _display_assets(self, map_id):
        """返回 (PNG 路径, 变换元数据)；按源图时间戳缓存。"""
        item = self._load_map(map_id)
        from .map_preview import RENDER_VERSION, render_display_assets
        stem = f"{item['id']}.display.v{RENDER_VERSION}"
        image_path = self.maps_directory / (stem + ".png")
        meta_path = self.maps_directory / (stem + ".json")
        source_stamp = max(item["stamp"], item["image_path"].stat().st_mtime_ns)
        if (image_path.exists() and meta_path.exists()
                and min(image_path.stat().st_mtime_ns,
                        meta_path.stat().st_mtime_ns) >= source_stamp):
            return image_path, json.loads(meta_path.read_text(encoding="utf-8"))
        data, meta = render_display_assets(item)
        temporary = image_path.with_suffix(".png.tmp")
        temporary.write_bytes(data)
        temporary.replace(image_path)
        meta_tmp = meta_path.with_suffix(".json.tmp")
        meta_tmp.write_text(json.dumps(meta, ensure_ascii=False, indent=2),
                            encoding="utf-8")
        meta_tmp.replace(meta_path)
        return image_path, meta

    def display_path(self, map_id):
        """美化显示图（PNG，只用于 Web；导航仍用原图）。"""
        return self._display_assets(map_id)[0]

    def display_transform(self, map_id):
        """原图像素 -> 显示像素的 2x3 仿射矩阵与画布尺寸。"""
        return self._display_assets(map_id)[1]

    def load_missions(self):
        with self._lock:
            if not self.mission_file.exists():
                return []
            try:
                data = json.loads(self.mission_file.read_text(encoding='utf-8'))
                return data if isinstance(data, list) else []
            except (OSError, json.JSONDecodeError):
                return []

    def save_missions(self, missions):
        normalized = [validate_mission(item, self) for item in missions]
        with self._lock:
            self.mission_file.parent.mkdir(parents=True, exist_ok=True)
            temporary = self.mission_file.with_suffix('.json.tmp')
            temporary.write_text(
                json.dumps(normalized, ensure_ascii=False, indent=2),
                encoding='utf-8',
            )
            temporary.replace(self.mission_file)


def _strict_repeat(value):
    if isinstance(value, bool):
        raise ValueError('repeat must be an integer')
    if isinstance(value, float) and not value.is_integer():
        raise ValueError('repeat must be an integer')
    try:
        repeat = int(value)
    except (TypeError, ValueError) as error:
        raise ValueError('repeat must be an integer') from error
    if repeat != -1 and not 1 <= repeat <= 10000:
        raise ValueError('repeat must be -1 or between 1 and 10000')
    return repeat


def validate_mission(payload, maps, clearance_m=0.0):
    if not isinstance(payload, dict):
        raise ValueError('Mission must be a JSON object')
    if not math.isfinite(float(clearance_m)) or not 0 <= float(clearance_m) <= 2:
        raise ValueError('clearance_m is out of range')
    map_id = str(payload.get('map_id', '')).strip()
    map_store = maps if isinstance(maps, MapStore) else None
    available_maps = (
        {item['id'] for item in map_store.list_maps()} if map_store else set(maps)
    )
    if map_id not in available_maps:
        raise ValueError('Unknown map_id')
    raw_points = payload.get('points')
    if not isinstance(raw_points, list) or not raw_points:
        raise ValueError('At least one parking point is required')
    if len(raw_points) > 200:
        raise ValueError('A mission may contain at most 200 points')
    points = []
    for index, raw in enumerate(raw_points):
        if not isinstance(raw, dict):
            raise ValueError(f'Point {index + 1} is invalid')
        try:
            x = float(raw['x'])
            y = float(raw['y'])
            yaw = float(raw.get('yaw', 0.0))
            wait_seconds = float(raw.get('wait_seconds', 0.0))
        except (KeyError, TypeError, ValueError) as error:
            raise ValueError(f'Point {index + 1} contains invalid numbers') from error
        if not all(math.isfinite(value) for value in (x, y, yaw, wait_seconds)):
            raise ValueError(f'Point {index + 1} contains non-finite numbers')
        if not 0.0 <= wait_seconds <= 86400.0:
            raise ValueError(f'Point {index + 1} wait time is out of range')
        if map_store is not None:
            free, reason = map_store.point_is_free(
                map_id, x, y, float(clearance_m)
            )
            if not free:
                raise ValueError(f'Point {index + 1} is unsafe: {reason}')
        # name 固定为“停车点 N”（N 为 1-based 编号，与 BLE 编号、地图标记一致），
        # 不可自定义；自定义名称放在 label 字段，默认为空则不在界面显示。
        raw_name = str(raw.get('name') or '').strip()
        raw_label = str(raw.get('label') or '').strip()
        # 迁移旧数据：旧版本把自定义名称写在 name 中（非“停车点 N”格式）
        if not raw_label and raw_name and not re.fullmatch(r'停车点\s*\d+', raw_name):
            raw_label = raw_name
        points.append({
            'id': str(raw.get('id') or f'point-{index + 1}')[:80],
            'name': f'停车点 {index + 1}',
            'label': raw_label[:80],
            'x': x,
            'y': y,
            'yaw': math.atan2(math.sin(yaw), math.cos(yaw)),
            'wait_seconds': wait_seconds,
        })
    repeat = _strict_repeat(payload.get('repeat', 1))
    return {
        'id': str(payload.get('id') or 'mission')[:80],
        'name': str(payload.get('name') or '未命名路线')[:80],
        'map_id': map_id,
        'repeat': repeat,
        'points': points,
    }
