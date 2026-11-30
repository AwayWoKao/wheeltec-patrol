"""Local-only browser preview for wheeltec_patrol; it never talks to ROS or the robot."""
import argparse
import json
import threading
import time
from pathlib import Path

from wheeltec_patrol.map_store import MapStore, validate_mission
from wheeltec_patrol.web_server import PatrolHttpServer, PatrolRequestHandler


class MockController:
    def __init__(self, map_store):
        self.map_store = map_store
        self.lock = threading.RLock()
        self.state = {
            'status': 'idle', 'message': '本地预览模式，未连接小车',
            'mission': None, 'current_index': 0, 'current_point': None,
            'cycles_completed': 0, 'dwell_remaining': None,
            'robot_pose': None, 'nav2_available': False, 'updated_at': time.time(),
        }

    def log_http(self, message):
        print(message)

    def snapshot(self):
        with self.lock:
            return json.loads(json.dumps(self.state, ensure_ascii=False))

    def start_mission(self, payload):
        mission = validate_mission(payload, {m['id'] for m in self.map_store.list_maps()})
        with self.lock:
            self.state.update(status='running', message='本地预览：任务已载入', mission=mission, current_index=0)
            self.state['current_point'] = mission['points'][0]
        return {'mission': mission}

    def pause_mission(self, _payload=None):
        with self.lock: self.state.update(status='paused', message='本地预览：任务已暂停')

    def resume_mission(self, _payload=None):
        with self.lock: self.state.update(status='running', message='本地预览：任务继续')

    def skip_point(self, _payload=None):
        with self.lock:
            mission = self.state.get('mission')
            if not mission: raise RuntimeError('There is no active mission')
            self.state['current_index'] = min(self.state['current_index'] + 1, len(mission['points']) - 1)
            self.state['current_point'] = mission['points'][self.state['current_index']]
            self.state['message'] = '本地预览：已跳过停车点'

    def cancel_mission(self, _payload=None):
        with self.lock: self.state.update(status='cancelled', message='本地预览：任务已取消')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--port', type=int, default=8765)
    parser.add_argument('--maps', default='maps')
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    maps = MapStore((root / args.maps).resolve(), root / '.patrol-preview-missions.json')
    controller = MockController(maps)
    server = PatrolHttpServer(
        ('127.0.0.1', args.port), PatrolRequestHandler, controller, maps,
        root / 'src' / 'wheeltec_patrol' / 'web',
    )
    print(f'Local preview: http://127.0.0.1:{args.port}')
    try: server.serve_forever()
    except KeyboardInterrupt: pass
    finally: server.server_close()


if __name__ == '__main__':
    main()
