"""Map saving for patrol: posegraph serialize + pgm/yaml writer."""
import os
import threading
from slam_toolbox.srv import SerializePoseGraph


def save_map_from_grid(node, map_msg, name):
    """Serialize slam posegraph, then write pgm/yaml from cached /map."""
    maps_dir = str(node.get_parameter('maps_directory').value)
    client = node.create_client(
        SerializePoseGraph, '/slam_toolbox/serialize_map')
    if not client.wait_for_service(timeout_sec=5.0):
        raise RuntimeError('serialize_map service not available '
                           '(mapping mode not running?)')
    request = SerializePoseGraph.Request()
    request.filename = os.path.join(maps_dir, name)
    done = threading.Event()
    holder = {}

    def _on_response(future):
        holder['result'] = future.result()
        done.set()

    future = client.call_async(request)
    future.add_done_callback(_on_response)
    # NOTE: no spinning here - the node's own executor delivers the
    # response and fires the callback from its thread.
    if not done.wait(timeout=30.0):
        raise RuntimeError('serialize_map timed out')
    result = holder.get('result')
    if result is None:
        raise RuntimeError('serialize_map response never arrived')

    width = map_msg.info.width
    height = map_msg.info.height
    resolution = map_msg.info.resolution
    if not width or not height:
        raise RuntimeError('no map data received yet')
    origin_x = map_msg.info.origin.position.x
    origin_y = map_msg.info.origin.position.y

    pgm_path = os.path.join(maps_dir, name + '.pgm')
    with open(pgm_path, 'wb') as handle:
        handle.write(f'P5\n{width} {height}\n255\n'.encode())
        body = bytearray(width * height)
        for row, value in enumerate(map_msg.data):
            body[(height - 1 - row // width) * width + row % width] = (
                205 if value < 0 else (254 if value == 0 else 0))
        handle.write(bytes(body))

    origin_y_flipped = -origin_y - height * resolution
    yaml_path = os.path.join(maps_dir, name + '.yaml')
    with open(yaml_path, 'w', encoding='utf-8') as handle:
        handle.write(f'image: {name}.pgm\n')
        handle.write('mode: trinary\n')
        handle.write(f'resolution: {resolution}\n')
        handle.write(f'origin: [{origin_x}, {origin_y_flipped:.6f}, 0.0]\n')
        handle.write('negate: 0\n')
        handle.write('occupied_thresh: 0.65\n')
        handle.write('free_thresh: 0.25\n')
    return {
        'pgm': pgm_path,
        'yaml': yaml_path,
        'size': f'{width}x{height}',
        'resolution': resolution,
    }
