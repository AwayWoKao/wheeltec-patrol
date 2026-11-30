from pathlib import Path

import pytest

from wheeltec_patrol.map_store import MapStore, validate_mission


def test_reads_ros_map_metadata(tmp_path):
    (tmp_path / 'test.pgm').write_bytes(b'P5\n# map\n4 2\n255\n' + bytes(range(8)))
    (tmp_path / 'test.yaml').write_text(
        'image: test.pgm\nresolution: 0.05\norigin: [-1.0, 2.0, 0]\nnegate: 0\n',
        encoding='utf-8',
    )
    maps = MapStore(tmp_path).list_maps()
    assert maps[0]['width'] == 4
    assert maps[0]['height'] == 2
    assert maps[0]['origin'] == [-1.0, 2.0, 0.0]


def test_rejects_empty_mission():
    with pytest.raises(ValueError, match='At least one'):
        validate_mission({'map_id': 'map', 'points': []}, {'map'})


def test_normalizes_waypoint_yaw():
    mission = validate_mission({
        'map_id': 'map',
        'repeat': -1,
        'points': [{'x': 1, 'y': 2, 'yaw': 4 * 3.141592653589793, 'wait_seconds': 5}],
    }, {'map'})
    assert abs(mission['points'][0]['yaw']) < 1e-9
    assert mission['repeat'] == -1


def make_grid_map(tmp_path, pixels=None):
    pixels = pixels or [255] * 25
    (tmp_path / 'grid.pgm').write_bytes(
        b'P5\n5 5\n255\n' + bytes(pixels)
    )
    (tmp_path / 'grid.yaml').write_text(
        'image: grid.pgm\n'
        'resolution: 0.05\n'
        'origin: [0.0, 0.0, 0.0]\n'
        'negate: 0\n'
        'occupied_thresh: 0.65\n'
        'free_thresh: 0.196\n',
        encoding='utf-8',
    )
    return MapStore(tmp_path)


def mission_at(x, y, repeat=1):
    return {
        'map_id': 'grid',
        'repeat': repeat,
        'points': [{'x': x, 'y': y, 'wait_seconds': 0}],
    }


def test_rejects_point_outside_map(tmp_path):
    store = make_grid_map(tmp_path)
    with pytest.raises(ValueError, match='outside map bounds'):
        validate_mission(mission_at(-0.01, 0.1), store)


def test_rejects_point_on_obstacle(tmp_path):
    pixels = [255] * 25
    pixels[12] = 0
    store = make_grid_map(tmp_path, pixels)
    with pytest.raises(ValueError, match='obstacle'):
        validate_mission(mission_at(0.125, 0.125), store)


def test_rejects_obstacle_inside_robot_clearance(tmp_path):
    pixels = [255] * 25
    pixels[13] = 0
    store = make_grid_map(tmp_path, pixels)
    with pytest.raises(ValueError, match='obstacle'):
        validate_mission(mission_at(0.125, 0.125), store, clearance_m=0.05)


def test_accepts_free_point_with_clearance(tmp_path):
    store = make_grid_map(tmp_path)
    mission = validate_mission(
        mission_at(0.125, 0.125),
        store,
        clearance_m=0.05,
    )
    assert mission['points'][0]['x'] == pytest.approx(0.125)


@pytest.mark.parametrize('repeat', [True, 1.5, '1.5'])
def test_repeat_requires_strict_integer(repeat):
    with pytest.raises(ValueError, match='integer'):
        validate_mission(mission_at(0.1, 0.1, repeat), {'grid'})


def test_point_name_is_fixed_numbering_and_label_kept():
    mission = validate_mission({
        'map_id': 'grid',
        'repeat': 1,
        'points': [
            {'x': 0.125, 'y': 0.125, 'name': '随便起的名字', 'label': '充电桩'},
            {'x': 0.125, 'y': 0.075, 'label': '  '},
        ],
    }, {'grid'})
    first, second = mission['points']
    # name 固定为编号，忽略客户端传入的 name
    assert first['name'] == '停车点 1'
    assert second['name'] == '停车点 2'
    # label 保留自定义名称；空白/缺失视为空
    assert first['label'] == '充电桩'
    assert second['label'] == ''


def test_point_legacy_custom_name_migrates_to_label():
    # 旧版本自定义名称存在 name 中（非“停车点 N”格式）→ 迁移到 label
    mission = validate_mission({
        'map_id': 'grid',
        'repeat': 1,
        'points': [{'x': 0.125, 'y': 0.125, 'name': '我的自定义名'}],
    }, {'grid'})
    point = mission['points'][0]
    assert point['name'] == '停车点 1'
    assert point['label'] == '我的自定义名'


def test_point_default_name_not_migrated():
    # 默认生成的“停车点 1”不应被当作自定义名称迁移
    mission = validate_mission({
        'map_id': 'grid',
        'repeat': 1,
        'points': [{'x': 0.125, 'y': 0.125, 'name': '停车点 1'}],
    }, {'grid'})
    point = mission['points'][0]
    assert point['name'] == '停车点 1'
    assert point['label'] == ''

def make_big_map(tmp_path):
    pixels = [255] * 1600
    (tmp_path / "big.pgm").write_bytes(b"P5\n40 40\n255\n" + bytes(pixels))
    (tmp_path / "big.yaml").write_text(
        "image: big.pgm\nresolution: 0.05\norigin: [0.0, 0.0, 0.0]\n"
        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n",
        encoding="utf-8",
    )
    return MapStore(tmp_path)


def test_special_points_roundtrip(tmp_path):
    store = make_big_map(tmp_path)
    saved = store.save_special_points("big", {
        "start": {"x": 0.5, "y": 0.5, "yaw": 0.0},
        "unload": {"x": 1.2, "y": 1.2, "yaw": 1.57},
        "unload_threshold": 3,
        "unload_wait_seconds": 15,
    })
    assert saved["unload_threshold"] == 3
    loaded = store.load_special_points("big")
    assert loaded["start"]["name"] == "初始点"
    assert loaded["unload"]["name"] == "卸货点"
    assert loaded["unload"]["yaw"] == pytest.approx(1.57)


def test_special_points_reject_obstacle(tmp_path):
    pixels = [255] * 25
    pixels[12] = 0
    store = make_grid_map(tmp_path, pixels)
    with pytest.raises(ValueError, match="not usable"):
        store.save_special_points("grid", {"start": {"x": 0.125, "y": 0.125}})


def test_special_points_reject_close_pair(tmp_path):
    store = make_big_map(tmp_path)
    with pytest.raises(ValueError, match="0.5 m apart"):
        store.save_special_points("big", {
            "start": {"x": 0.5, "y": 0.5},
            "unload": {"x": 0.52, "y": 0.52},
        })


def test_special_points_can_clear_role(tmp_path):
    store = make_big_map(tmp_path)
    store.save_special_points("big", {"start": {"x": 0.5, "y": 0.5}})
    cleared = store.save_special_points("big", {"start": None})
    assert "start" not in cleared
    assert store.load_special_points("big") == {}


def test_display_png_removes_isolated_speckles():
    pytest.importorskip("PIL")
    import io
    from PIL import Image
    from wheeltec_patrol.map_preview import render_display_png
    pixels = bytearray([255] * 200)
    for index in range(10):
        pixels[2 * 20 + index] = 0   # 一条墙
    pixels[7 * 20 + 3] = 0           # 一个孤立噪点
    item = {"width": 20, "height": 10, "maximum": 255,
            "pixels": bytes(pixels), "negate": 0,
            "occupied_thresh": 0.65, "free_thresh": 0.196}

    def dark_count(data):
        image = Image.open(io.BytesIO(data))
        return sum(1 for value in image.convert("L").getdata() if value < 128)

    with_noise = dark_count(render_display_png(item, min_blob_px=1))
    cleaned = dark_count(render_display_png(item, min_blob_px=6))
    assert cleaned > 0
    assert cleaned < with_noise
