import http.client
import json
import sys
import tempfile
import threading
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src' / 'wheeltec_patrol'))

from wheeltec_patrol.map_store import MapStore, validate_mission
from wheeltec_patrol.protocol import MessageAssembler, ProtocolError, encode_message
from wheeltec_patrol.runtime import PatrolRuntime
from wheeltec_patrol.web_server import PatrolHttpServer, PatrolRequestHandler


SECRET = b'test-shared-secret-32-bytes-long'


def mission():
    return {
        'id': 'selfcheck',
        'name': 'selfcheck',
        'map_id': 'map',
        'repeat': 1,
        'points': [
            {'id': 'a', 'name': 'A', 'x': 1.0, 'y': 2.0, 'yaw': 0.0, 'wait_seconds': 0.0},
            {'id': 'b', 'name': 'B', 'x': 2.0, 'y': 3.0, 'yaw': 0.0, 'wait_seconds': 0.0},
        ],
    }


def check_protocol():
    payload = {'command': 'cancel'}
    packets = encode_message(payload, 44, SECRET, mtu=64)
    assembler = MessageAssembler(SECRET)
    result = None
    for packet in reversed(packets):
        result = assembler.add(packet) or result
    assert result == (44, payload)
    try:
        assembler.add(packets[0])
    except ProtocolError as error:
        assert 'already processed' in str(error)
    else:
        raise AssertionError('protocol replay was accepted')


def check_runtime():
    runtime = PatrolRuntime()
    runtime.start(mission())
    token, _ = runtime.begin_goal()
    runtime.skip()
    decision = runtime.goal_response(token, True)
    assert decision['cancel_goal']
    assert runtime.goal_result(token, False, 5)
    assert runtime.current_index == 1
    assert not runtime.goal_result(token, False, 5)
    assert runtime.current_index == 1


def check_map():
    with tempfile.TemporaryDirectory() as directory:
        root = Path(directory)
        pixels = [255] * 25
        pixels[12] = 0
        (root / 'grid.pgm').write_bytes(b'P5\n5 5\n255\n' + bytes(pixels))
        (root / 'grid.yaml').write_text(
            'image: grid.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n'
            'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n',
            encoding='utf-8',
        )
        store = MapStore(root)
        payload = {'map_id': 'grid', 'points': [{'x': 0.125, 'y': 0.125}]}
        try:
            validate_mission(payload, store)
        except ValueError as error:
            assert 'obstacle' in str(error)
        else:
            raise AssertionError('obstacle waypoint was accepted')


class Controller:
    def log_http(self, _message):
        pass

    def snapshot(self):
        return {'status': 'idle'}


def check_http():
    with tempfile.TemporaryDirectory() as directory:
        root = Path(directory)
        (root / 'index.html').write_text('ok', encoding='utf-8')
        server = PatrolHttpServer(
            ('127.0.0.1', 0),
            PatrolRequestHandler,
            Controller(),
            MapStore(root),
            root,
            token='0123456789abcdef',
        )
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            connection = http.client.HTTPConnection(
                '127.0.0.1', server.server_port, timeout=2
            )
            connection.request('GET', '/api/state')
            response = connection.getresponse()
            response.read()
            assert response.status == 401
            connection.close()

            connection = http.client.HTTPConnection(
                '127.0.0.1', server.server_port, timeout=2
            )
            connection.request(
                'GET',
                '/api/state',
                headers={'Authorization': 'Bearer 0123456789abcdef'},
            )
            response = connection.getresponse()
            body = json.loads(response.read())
            assert response.status == 200 and body['state']['status'] == 'idle'
            connection.close()
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=2)


def main():
    check_protocol()
    check_runtime()
    check_map()
    check_http()
    print('wheeltec_patrol self-check: PASS')


if __name__ == '__main__':
    main()
