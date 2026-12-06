"""单站点 Web 服务：管理端控制台 + 工位端。

角色与权限
----------
- 管理员：沿用既有的 GDUT_PATROL_WEB_TOKEN（Bearer）；
  可访问全部接口：地图、任务、stack、工位配置。
- 工位：用户名 + 密码登录（POST /api/login）换取会话 token。
  只能访问 /api/my/*，且 station_id 一律取自服务端会话 ——
  客户端传上来的 station_id 不被采信，这是权限隔离的关键。

  /api/login            公开；带登录限流与审计
  /api/my/*             仅工位会话可用
  /api/auth/events      仅管理员：登录审计与锁定状态
  /api/auth/unlock      仅管理员：解除登录锁定
  /api/localization     仅管理员：定位体检结果
  /api/localization/global-relocalize
                        仅管理员：全局重定位 / 强制 AMCL 更新
  /api/relocalization   仅管理员：全局重定位流程（搜索后端）状态
  /api/relocalization/start
                        仅管理员：显式启动全局重定位流程（会动车）
  /api/relocalization/abort
                        仅管理员：中止并停车
  /api/*                其余接口仅管理员可用
  静态页面      不鉴权（页面本身不含密钥，数据接口才鉴权）

页面入口：
  /            工位端（默认入口）
  /station     工位端（同上，便于书签）
  /admin       管理端控制台
"""
import hmac
import json
import math
import mimetypes
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import unquote, urlparse

from .auth import AuthenticationFailed, LoginThrottled


MAX_REQUEST_BYTES = 256 * 1024
# 默认入口是工位端：现场人员打开网站直接就是自己工位的界面。
# 管理端单独放在 /admin，由工位页面上的“管理员入口”进入。
# 同一个站点、同一个后端服务，仅按角色区分前端与接口权限。
STATION_PAGES = {'/', '/station', '/station/', '/station.html'}
ADMIN_PAGES = {'/admin', '/admin/', '/admin.html'}
PANEL_PAGES = {'/panel', '/panel/', '/panel.html'}
MAPPING_PAGES = {'/mapping', '/mapping/', '/mapping.html'}
SETTINGS_PAGES = {'/settings', '/settings/', '/settings.html'}


class PatrolHttpServer(ThreadingHTTPServer):
    daemon_threads = True

    def __init__(
        self,
        address,
        handler,
        controller,
        map_store,
        web_directory,
        token='',
    ):
        super().__init__(address, handler)
        self.controller = controller
        self.map_store = map_store
        self.web_directory = Path(web_directory).resolve()
        self.auth_token = str(token).encode('utf-8')


class PatrolRequestHandler(BaseHTTPRequestHandler):
    server_version = 'GdutPatrol/0.3'

    def log_message(self, fmt, *args):
        self.server.controller.log_http(fmt % args)

    # ------------------------------------------------------------------
    # 响应工具
    # ------------------------------------------------------------------

    def _json(self, payload, status=HTTPStatus.OK, extra_headers=None):
        body = json.dumps(payload, ensure_ascii=False).encode('utf-8')
        self.send_response(status)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        for name, value in (extra_headers or {}).items():
            self.send_header(name, value)
        self.end_headers()
        self.wfile.write(body)

    def _error(self, status, message, extra_headers=None):
        self._json({'ok': False, 'error': message}, status, extra_headers)

    def _file(self, path, content_type=None):
        try:
            data = path.read_bytes()
        except OSError:
            self._error(HTTPStatus.NOT_FOUND, 'File not found')
            return
        self.send_response(HTTPStatus.OK)
        self.send_header(
            'Content-Type',
            content_type or mimetypes.guess_type(path.name)[0]
            or 'application/octet-stream',
        )
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-cache')
        self.end_headers()
        self.wfile.write(data)

    def _raw(self, data, content_type):
        self.send_response(HTTPStatus.OK)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(data)

    def _body(self):
        raw_length = self.headers.get('Content-Length', '0')
        try:
            length = int(raw_length, 10)
        except (TypeError, ValueError) as error:
            raise ValueError('Invalid Content-Length') from error
        if not 0 <= length <= MAX_REQUEST_BYTES:
            raise ValueError('Request body size is out of range')
        content_type = self.headers.get('Content-Type', '').split(';', 1)[0].strip()
        if length and content_type != 'application/json':
            raise ValueError('Content-Type must be application/json')
        if not length:
            return {}
        data = self.rfile.read(length)
        if len(data) != length:
            raise ValueError('Incomplete request body')
        return json.loads(data.decode('utf-8'))

    def _controller_call(self, name, *args):
        method = getattr(self.server.controller, name, None)
        if method is None:
            raise NotImplementedError(name)
        return method(*args)

    # ------------------------------------------------------------------
    # 鉴权
    # ------------------------------------------------------------------

    def _bearer(self):
        header = self.headers.get('Authorization', '')
        prefix = 'Bearer '
        if not header.startswith(prefix):
            return ''
        return header[len(prefix):].strip()

    def _principal(self):
        """返回 ('admin', None) / ('station', station_id) / None。"""
        expected = self.server.auth_token
        supplied = self._bearer()
        if not expected:
            # 未配置管理员令牌（本机开发场景）：保持既有行为，全部放行
            return ('admin', None)
        if supplied and hmac.compare_digest(
                expected, supplied.encode('utf-8')):
            return ('admin', None)
        if supplied:
            try:
                session = self._controller_call('resolve_session', supplied)
            except NotImplementedError:
                session = None
            if session:
                return (session.get('role'), session.get('station_id'))
        return None

    def _require_admin(self):
        principal = self._principal()
        if principal is not None and principal[0] == 'admin':
            return principal
        self._error(
            HTTPStatus.UNAUTHORIZED,
            'Authentication required',
            {'WWW-Authenticate': 'Bearer realm="gdut-patrol"'},
        )
        return None

    def _require_panel_or_admin(self):
        principal = self._principal()
        if principal is not None and principal[0] == 'admin':
            return True
        token = self._bearer()
        if token:
            try:
                if self._controller_call('panel_session_valid', token):
                    return True
            except NotImplementedError:
                pass
        self._error(HTTPStatus.UNAUTHORIZED,
                    '需要面板密码或管理员令牌')
        return False

    def _require_panel(self):
        principal = self._principal()
        if principal is not None and principal[0] == 'admin':
            return True
        token = self._bearer()
        if token:
            try:
                if self._controller_call('panel_session_valid', token):
                    return True
            except NotImplementedError:
                pass
        self._error(HTTPStatus.UNAUTHORIZED,
                    '需要面板密码登录')
        return False

    def _require_station(self):
        """工位接口：station_id 只来自会话，绝不接受客户端传入。"""
        principal = self._principal()
        if principal is not None and principal[0] == 'station' and principal[1]:
            return principal
        self._error(HTTPStatus.UNAUTHORIZED, '工位未登录或会话已失效')
        return None

    # ------------------------------------------------------------------
    # 路由
    # ------------------------------------------------------------------

    def do_GET(self):
        path = unquote(urlparse(self.path).path)
        if path.startswith('/api/'):
            self._api_get(path)
            return
        self._serve_static(path)

    def _serve_static(self, path):
        if path in SETTINGS_PAGES:
            relative = 'settings.html'
        elif path in MAPPING_PAGES:
            relative = 'mapping.html'
        elif path in PANEL_PAGES:
            relative = 'panel.html'
        elif path in STATION_PAGES:
            relative = 'station.html'
        elif path in ADMIN_PAGES:
            relative = 'index.html'
        else:
            relative = path.lstrip('/')
        target = (self.server.web_directory / relative).resolve()
        try:
            target.relative_to(self.server.web_directory)
        except ValueError:
            self._error(HTTPStatus.FORBIDDEN, 'Forbidden')
            return
        self._file(target)

    def _api_get(self, path):
        if path == '/api/my/state':
            principal = self._require_station()
            if principal is None:
                return
            try:
                state = self._controller_call('station_state', principal[1])
                self._json({'ok': True, 'state': state})
            except NotImplementedError:
                self._error(HTTPStatus.SERVICE_UNAVAILABLE, '工位功能未启用')
            except Exception as error:
                self._error(HTTPStatus.BAD_REQUEST, str(error))
            return

        if path == '/api/panel/state':
            if not self._require_panel():
                return
            try:
                self._json({'ok': True, 'state': self._controller_call('panel_state', None)})
            except NotImplementedError:
                self._error(HTTPStatus.SERVICE_UNAVAILABLE, '面板未启用')
            except Exception as error:
                self._error(HTTPStatus.BAD_REQUEST, str(error))
            return

        if path == '/api/state':
            if not self._require_panel_or_admin():
                return
            self._json({'ok': True, 'state': self.server.controller.snapshot()})
            return
        if (path.startswith('/api/maps/')
                and (path.endswith('/display') or path.endswith('/display-transform'))):
            if not self._require_panel_or_admin():
                return
            if path.endswith('/display-transform'):
                map_id = path[len('/api/maps/'):-len('/display-transform')].strip('/')
                try:
                    self._json({'ok': True,
                               'transform': self.server.map_store.display_transform(map_id)})
                except (OSError, ValueError, KeyError):
                    self._error(HTTPStatus.NOT_FOUND, 'Map not found')
                return
            map_id = path[len('/api/maps/'):-len('/display')].strip('/')
            try:
                self._file(self.server.map_store.display_path(map_id), 'image/png')
            except (OSError, ValueError, KeyError):
                self._error(HTTPStatus.NOT_FOUND, 'Map display not found')
            return
        if not self._require_admin():
            return
        try:
            if path == '/api/settings/pickup-qr':
                self._json({'ok': True, **self._controller_call('pickup_qr_settings', None)})
                return
            if path == '/api/map/live.json':
                try:
                    self._json({'ok': True, 'meta': self._controller_call('live_map_meta', None)})
                except RuntimeError as error:
                    self._error(HTTPStatus.CONFLICT, str(error))
                return
            if path == '/api/map/live.png':
                try:
                    self._raw(self._controller_call('live_map_png', None), 'image/png')
                except RuntimeError as error:
                    self._error(HTTPStatus.CONFLICT, str(error))
                return
            if path == '/api/maps':
                self._json({'ok': True, 'maps': self.server.map_store.list_maps()})
                return
            if path == '/api/stack':
                self._json({'ok': True, 'stack': self._controller_call('stack_status', None)})
                return
            if path == '/api/state':
                self._json({'ok': True, 'state': self.server.controller.snapshot()})
                return
            if path == '/api/missions':
                self._json({'ok': True, 'missions': self.server.map_store.load_missions()})
                return
            if path == '/api/stations':
                self._json({'ok': True, **self._controller_call('stations_snapshot', None)})
                return
            if path == '/api/localization':
                self._json({
                    'ok': True,
                    'localization': self._controller_call('localization_status', None),
                })
                return
            if path == '/api/relocalization':
                self._json({
                    'ok': True,
                    'relocalization': self._controller_call(
                        'relocalization_status', None),
                })
                return
            if path == '/api/auth/events':
                self._json({'ok': True, **self._controller_call('auth_snapshot', None)})
                return
            if path == '/api/station/jobs':
                snapshot = self._controller_call('stations_snapshot', None)
                self._json({'ok': True, 'jobs': snapshot.get('jobs', [])})
                return
            if path.startswith('/api/maps/') and path.endswith('/special-points'):
                map_id = path[len('/api/maps/'):-len('/special-points')].strip('/')
                try:
                    self._json({'ok': True,
                               'special': self.server.map_store.load_special_points(map_id)})
                except (OSError, ValueError, KeyError):
                    self._error(HTTPStatus.NOT_FOUND, 'Map not found')
                return
            if path.startswith('/api/maps/') and path.endswith('/display-transform'):
                map_id = path[len('/api/maps/'):-len('/display-transform')].strip('/')
                try:
                    self._json({'ok': True,
                               'transform': self.server.map_store.display_transform(map_id)})
                except (OSError, ValueError, KeyError):
                    self._error(HTTPStatus.NOT_FOUND, 'Map not found')
                return
            if path.startswith('/api/maps/') and path.endswith('/display'):
                map_id = path[len('/api/maps/'):-len('/display')].strip('/')
                try:
                    self._file(
                        self.server.map_store.display_path(map_id),
                        'image/png',
                    )
                except (OSError, ValueError, KeyError):
                    self._error(HTTPStatus.NOT_FOUND, 'Map display not found')
                return
            if path.startswith('/api/maps/') and path.endswith('/image'):
                map_id = path[len('/api/maps/'):-len('/image')].strip('/')
                try:
                    self._file(
                        self.server.map_store.image_path(map_id),
                        'image/x-portable-graymap',
                    )
                except (OSError, ValueError, KeyError):
                    self._error(HTTPStatus.NOT_FOUND, 'Map image not found')
                return
        except NotImplementedError:
            self._error(HTTPStatus.SERVICE_UNAVAILABLE, '该功能未启用')
            return
        except Exception as error:
            self._error(HTTPStatus.BAD_REQUEST, str(error))
            return
        self._error(HTTPStatus.NOT_FOUND, 'Endpoint not found')

    def _client_ip(self):
        """登录限流的来源维度。没有反向代理，因此不采信 X-Forwarded-For。"""
        try:
            return str(self.client_address[0])
        except (AttributeError, IndexError, TypeError):
            return ''

    def _run(self, action):
        """统一处理请求体解析、业务调用与错误码映射。"""
        try:
            payload = self._body()
            result = action(payload)
            self._json({'ok': True, **(result or {})})
        except LoginThrottled as error:
            self._error(
                HTTPStatus.TOO_MANY_REQUESTS,
                str(error),
                {'Retry-After': str(error.retry_after)},
            )
        except AuthenticationFailed as error:
            # 凭据不对是 401（未认证），不是 400（请求格式不对）：工位上看到 400
            # 会误以为参数写错了。放在 ValueError 之前只是可读性排序 ——
            # AuthenticationFailed 并不继承 ValueError。
            self._error(
                HTTPStatus.UNAUTHORIZED,
                str(error),
                {'WWW-Authenticate': 'Bearer realm="gdut-patrol"'},
            )
        except (ValueError, json.JSONDecodeError, UnicodeDecodeError) as error:
            self._error(HTTPStatus.BAD_REQUEST, str(error))
        except NotImplementedError:
            self._error(HTTPStatus.SERVICE_UNAVAILABLE, '该功能未启用')
        except RuntimeError as error:
            self._error(HTTPStatus.CONFLICT, str(error))
        except FileNotFoundError as error:
            # 中文地图名等未解码/不存在的资源：以前会逃出异常处理把连接掐掉，
            # 浏览器只报 failed to fetch；这里明确回 404。
            self._error(HTTPStatus.NOT_FOUND, '资源不存在: ' + str(error))

    def do_PUT(self):
        path = unquote(urlparse(self.path).path)
        if not self._require_admin():
            return
        if path == '/api/settings/pickup-qr':
            self._run(lambda body: self._controller_call('save_pickup_qr_settings', body))
            return
        if path == '/api/stations':
            self._run(lambda body: self._controller_call('save_stations', body))
            return
        if path.startswith('/api/maps/') and path.endswith('/special-points'):
            map_id = path[len('/api/maps/'):-len('/special-points')].strip('/')
            self._run(lambda body: {
                'special': self.server.map_store.save_special_points(map_id, body)})
            return
        if path != '/api/missions':
            self._error(HTTPStatus.NOT_FOUND, 'Endpoint not found')
            return

        def save_missions(body):
            missions = body.get('missions') if isinstance(body, dict) else None
            if not isinstance(missions, list) or len(missions) > 100:
                raise ValueError('missions must be a list with at most 100 items')
            self.server.map_store.save_missions(missions)
            return {}

        self._run(save_missions)

    def do_POST(self):
        path = unquote(urlparse(self.path).path)

        if path == '/api/login':
            self._run(self._login)
            return
        if path == '/api/logout':
            self._run(self._logout)
            return
        if path.startswith('/api/my/'):
            if self._require_station() is None:
                return
            self._post_station(path)
            return
        if path == '/api/panel/login':
            self._run(lambda body: self._controller_call('panel_login', body))
            return

        if path == '/api/panel/password':
            if not self._require_admin():
                return
            self._run(lambda body: self._controller_call('panel_set_password', body))
            return

        if path.startswith('/api/panel/'):
            if not self._require_panel():
                return
            panel_actions = {'/api/panel/complete': 'panel_complete',
                             '/api/panel/detour-unload': 'panel_detour_unload',
                             '/api/panel/goto-start': 'panel_goto_start',
                             '/api/panel/manual': 'panel_manual',
                             '/api/panel/pause': 'panel_pause_toggle'}
            method_name = panel_actions.get(path)
            if method_name is None:
                self._error(HTTPStatus.NOT_FOUND, 'Endpoint not found')
                return
            self._run(lambda body: self._controller_call(method_name, body))
            return

        if not self._require_admin():
            return

        actions = {
            '/api/stack/start': 'stack_start',
            '/api/stack/save-map': 'save_map',
            '/api/stack/stop': 'stack_stop',
            '/api/mission/start': 'start_mission',
            '/api/mission/pause': 'pause_mission',
            '/api/mission/resume': 'resume_mission',
            '/api/mission/skip': 'skip_point',
            '/api/mission/cancel': 'cancel_mission',
            '/api/stations/password': 'set_station_password',
            '/api/station/jobs/complete': 'force_complete_job',
            '/api/station/jobs/cancel': 'cancel_station_job',
            '/api/auth/unlock': 'unlock_login',
            '/api/localization/global-relocalize': 'relocalize',
            '/api/relocalization/start': 'start_relocalization',
            '/api/relocalization/abort': 'abort_relocalization',
            '/api/special/goto-unload': 'goto_unload',
            '/api/special/goto-start': 'goto_start',
            '/api/panel/password': 'panel_set_password',
            '/api/mapping/teleop': 'mapping_teleop',
        }
        method_name = actions.get(path)
        if method_name is not None:
            self._run(lambda body: self._controller_call(method_name, body))
            return
        if path == '/api/localization/initial-pose':
            self._run(self._initial_pose)
            return
        self._error(HTTPStatus.NOT_FOUND, 'Endpoint not found')

    # ------------------------------------------------------------------
    # 具体接口
    # ------------------------------------------------------------------

    def _login(self, payload):
        if not isinstance(payload, dict):
            raise ValueError('Payload must be a JSON object')
        username = str(payload.get('username') or '').strip()
        password = str(payload.get('password') or '')
        if not username or not password:
            raise ValueError('请填写工位账号和密码')
        try:
            return self._controller_call(
                'station_login', username, password, self._client_ip())
        except NotImplementedError:
            raise RuntimeError('本节点未启用工位登录')

    def _logout(self, _payload):
        token = self._bearer()
        if token:
            try:
                self._controller_call('revoke_session', token)
            except NotImplementedError:
                pass
        return {}

    def _initial_pose(self, payload):
        if not isinstance(payload, dict):
            raise ValueError('Payload must be a JSON object')
        for key in ('x', 'y', 'yaw'):
            if key not in payload:
                raise ValueError(f'{key} is required')
            value = payload[key]
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError(f'{key} must be a number')
            if not math.isfinite(value):
                raise ValueError(f'{key} must be finite')
        return self._controller_call('set_initial_pose', payload)

    def _post_station(self, path):
        handlers = {
            '/api/my/count': 'station_adjust_count',
            '/api/my/count/set': 'station_set_count',
            '/api/my/reset': 'station_reset_counts',
            '/api/my/mode': 'station_set_mode',
            '/api/my/request': 'station_request',
            '/api/my/cancel': 'station_cancel',
            '/api/my/ack': 'station_acknowledge',
        }
        method_name = handlers.get(path)
        if method_name is None:
            self._error(HTTPStatus.NOT_FOUND, 'Endpoint not found')
            return

        def invoke(body):
            principal = self._principal()
            station_id = principal[1] if principal else None
            return self._controller_call(method_name, station_id, body)

        self._run(invoke)
