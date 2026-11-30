"""账号鉴权：密码策略、登录限流与审计、会话。

权限模型（单站点 + 角色）：
  - 管理员：沿用既有的 WHEELTEC_PATROL_WEB_TOKEN（Bearer），控制台行为不变。
  - 工位：用户名 + 密码登录，服务端签发会话 token。
    工位端所有请求的 station_id 一律取自会话，客户端传什么都不采信 ——
    这是“工位只能访问自己工位数据”唯一可靠的实现方式。

安全要点：
  - 密码用标准库 PBKDF2-HMAC-SHA256 加盐哈希，格式
        pbkdf2_sha256$<iterations>$<salt_b64>$<hash_b64>
    账号不存在时也做一次等价开销的校验，避免用响应时间探测账号。
  - 登录失败按「账号」与「来源 IP」两个维度限流，锁定时长指数退避。
  - 登录成功/失败/锁定/解锁都写入审计日志（服务日志 + 内存环形缓冲）。
"""
import base64
import hashlib
import hmac
import math
import os
import secrets
import threading
import time

PBKDF2_ITERATIONS = 120_000
SALT_BYTES = 16
TOKEN_BYTES = 32
SESSION_TTL_SECONDS = 12 * 3600

MIN_PASSWORD_LENGTH = 8
MAX_PASSWORD_LENGTH = 128

# 登录限流参数
LOGIN_MAX_FAILURES = 5           # 同一账号连续失败多少次后锁定
LOGIN_IP_MAX_FAILURES = 20       # 同一来源 IP 连续失败多少次后锁定（阈值更高，减少误伤）
LOGIN_BASE_LOCK_SECONDS = 300    # 首次锁定 5 分钟
LOGIN_MAX_LOCK_SECONDS = 3600    # 最长锁定 1 小时
LOGIN_FAILURE_WINDOW = 900       # 失败计数超过这么久没有新失败就清零

ROLE_ADMIN = 'admin'
ROLE_STATION = 'station'

# 常见弱密码（小写比较）；工位密码多为现场手输，这里只挡最典型的几个
COMMON_PASSWORDS = frozenset((
    'password', 'passw0rd', '12345678', '123456789', '1234567890',
    '11111111', '00000000', '87654321', 'abc12345', 'admin123',
    'qwertyui', 'iloveyou', 'wheeltec', 'wheeltec1', 'station1',
))


class AuthenticationFailed(Exception):
    """账号或密码错误（Web 层映射成 401，而不是 400）。

    与 LoginThrottled 分开：那是"被限流"（429 + Retry-After），这是"凭据不对"（401）。
    原先 station_login 抛的是 ValueError，被 Web 层统一映射成 400（"请求格式不对"），
    语义不准确 —— 工位上看到 400 会以为是参数写错，而不是密码错。
    """


class LoginThrottled(Exception):
    """登录被限流。retry_after 是还需要等待的秒数（用于 Retry-After 响应头）。"""

    def __init__(self, message, retry_after=0):
        super().__init__(message)
        self.retry_after = max(0, int(math.ceil(retry_after)))


def validate_password(password, username=None):
    """密码强度校验；不通过抛 ValueError。"""
    if not isinstance(password, str):
        raise ValueError('密码必须是字符串')
    if len(password) < MIN_PASSWORD_LENGTH:
        raise ValueError('密码至少 ' + str(MIN_PASSWORD_LENGTH) + ' 个字符')
    if len(password) > MAX_PASSWORD_LENGTH:
        raise ValueError('密码过长')
    stripped = password.strip()
    if username and stripped.lower() == str(username).strip().lower():
        raise ValueError('密码不能与账号相同')
    if stripped.lower() in COMMON_PASSWORDS:
        raise ValueError('密码过于简单，请换一个')
    return password


def hash_password(password, iterations=PBKDF2_ITERATIONS, salt=None, username=None):
    """把明文密码校验后哈希成可存储字符串。"""
    validate_password(password, username)
    if not 1_000 <= iterations <= 5_000_000:
        raise ValueError('iterations 超出范围')
    if salt is None:
        salt = os.urandom(SALT_BYTES)
    digest = hashlib.pbkdf2_hmac(
        'sha256', password.encode('utf-8'), salt, iterations)
    return 'pbkdf2_sha256${}${}${}'.format(
        iterations,
        base64.b64encode(salt).decode('ascii'),
        base64.b64encode(digest).decode('ascii'),
    )


# 账号不存在时也要做一次同样开销的校验，避免用响应时间探测账号是否存在。
DUMMY_SALT = base64.b64encode(b'wheeltec-patrol-dummy').decode('ascii')


def dummy_hash(iterations=PBKDF2_ITERATIONS):
    """格式合法但永不匹配的哈希，仅用于等时校验。"""
    return 'pbkdf2_sha256${}${}${}'.format(
        iterations,
        DUMMY_SALT,
        base64.b64encode(b'\x00' * 32).decode('ascii'),
    )


def verify_password(password, stored):
    """常数时间比对明文密码与存储哈希；任何格式错误一律判为不通过。"""
    if not isinstance(password, str) or not isinstance(stored, str):
        return False
    try:
        algorithm, iterations, salt_b64, digest_b64 = stored.split('$')
        if algorithm != 'pbkdf2_sha256':
            return False
        iterations = int(iterations)
        salt = base64.b64decode(salt_b64, validate=True)
        expected = base64.b64decode(digest_b64, validate=True)
    except (ValueError, TypeError):
        return False
    if not 1_000 <= iterations <= 5_000_000 or not salt or not expected:
        return False
    candidate = hashlib.pbkdf2_hmac(
        'sha256', password.encode('utf-8'), salt, iterations)
    return hmac.compare_digest(candidate, expected)


class LoginThrottle(object):
    """登录失败限流与锁定。

    两个维度同时计数：
      - 账号维度：挡住针对某个工位的定向爆破
      - 来源 IP 维度：挡住用一个 IP 撒网撞多个账号（阈值更高，避免误伤）
    锁定时长按“连续被锁次数”指数退避，登录成功后完全清零。
    """

    def __init__(self, clock=None, max_failures=LOGIN_MAX_FAILURES,
                 ip_max_failures=LOGIN_IP_MAX_FAILURES,
                 base_lock=LOGIN_BASE_LOCK_SECONDS,
                 max_lock=LOGIN_MAX_LOCK_SECONDS,
                 failure_window=LOGIN_FAILURE_WINDOW):
        self._clock = clock or time.time
        self._max_failures = int(max_failures)
        self._ip_max_failures = int(ip_max_failures)
        self._base_lock = float(base_lock)
        self._max_lock = float(max_lock)
        self._failure_window = float(failure_window)
        self._lock = threading.RLock()
        self._state = {}

    # ---------- 内部 ----------

    def _keys(self, username, ip):
        """返回 [(key, 阈值), ...]；空值维度不计数。"""
        pairs = []
        if username:
            pairs.append(('user:' + str(username), self._max_failures))
        if ip:
            pairs.append(('ip:' + str(ip), self._ip_max_failures))
        return pairs

    def _entry(self, key):
        entry = self._state.get(key)
        if entry is None:
            entry = {'failures': 0, 'last_failure': 0.0,
                     'locked_until': 0.0, 'lock_level': 0}
            self._state[key] = entry
        return entry

    def _decay(self, entry, now):
        if (entry['failures'] and
                now - entry['last_failure'] > self._failure_window):
            entry['failures'] = 0
            entry['lock_level'] = 0

    # ---------- 对外 ----------

    def retry_after(self, username, ip):
        """还需要等待多少秒才能再试；未锁定返回 0。"""
        now = self._clock()
        with self._lock:
            remaining = 0.0
            for key, _threshold in self._keys(username, ip):
                entry = self._state.get(key)
                if entry and entry['locked_until'] > now:
                    remaining = max(remaining, entry['locked_until'] - now)
            return remaining

    def check(self, username, ip):
        """已锁定则抛 LoginThrottled。"""
        remaining = self.retry_after(username, ip)
        if remaining > 0:
            raise LoginThrottled(
                '登录失败次数过多，请在 ' + str(int(math.ceil(remaining)))
                + ' 秒后重试', remaining)

    def record_failure(self, username, ip):
        """记一次失败；返回 {'locked_seconds': 秒, 'failures': 账号维度失败次数}。"""
        now = self._clock()
        locked_seconds = 0.0
        account_failures = 0
        with self._lock:
            for key, threshold in self._keys(username, ip):
                entry = self._entry(key)
                self._decay(entry, now)
                entry['failures'] += 1
                entry['last_failure'] = now
                if key.startswith('user:'):
                    account_failures = entry['failures']
                if entry['failures'] >= threshold:
                    entry['lock_level'] += 1
                    duration = min(
                        self._base_lock * (2 ** (entry['lock_level'] - 1)),
                        self._max_lock)
                    entry['locked_until'] = now + duration
                    entry['failures'] = 0
                    locked_seconds = max(locked_seconds, duration)
        return {'locked_seconds': locked_seconds, 'failures': account_failures}

    def record_success(self, username, ip):
        """登录成功：把该账号与来源 IP 的失败计数和锁定全部清零。"""
        with self._lock:
            for key, _threshold in self._keys(username, ip):
                self._state.pop(key, None)

    def unlock(self, username=None, ip=None):
        """管理员解锁：只给 username 就只解该账号，两个都不给就全解。"""
        with self._lock:
            if not username and not ip:
                count = len(self._state)
                self._state.clear()
                return count
            doomed = []
            for key in self._state:
                scope, _, value = key.partition(':')
                if username and scope == 'user' and value == username:
                    doomed.append(key)
                elif ip and scope == 'ip' and value == ip:
                    doomed.append(key)
            for key in doomed:
                self._state.pop(key, None)
            return len(doomed)

    def locked_entries(self):
        """当前仍在锁定的条目，供管理端展示。"""
        now = self._clock()
        with self._lock:
            entries = []
            for key, entry in self._state.items():
                if entry['locked_until'] <= now:
                    continue
                scope, _, value = key.partition(':')
                entries.append({
                    'scope': scope,
                    'target': value,
                    'remaining_seconds': int(math.ceil(entry['locked_until'] - now)),
                    'lock_level': entry['lock_level'],
                })
            return sorted(entries, key=lambda item: -item['remaining_seconds'])

    def failure_count(self, username, ip):
        """当前有效失败次数（会应用衰减窗口，和下次计数口径一致）。"""
        now = self._clock()
        with self._lock:
            total = 0
            for key, _threshold in self._keys(username, ip):
                entry = self._state.get(key)
                if entry:
                    self._decay(entry, now)
                    total = max(total, entry['failures'])
            return total


class AuthEventLog(object):
    """最近的登录事件（内存环形缓冲）。

    持久记录仍然写服务日志；这里只是让管理端能直接看到最近发生了什么。
    """

    def __init__(self, limit=100, clock=None):
        self._limit = max(1, int(limit))
        self._clock = clock or time.time
        self._lock = threading.RLock()
        self._events = []

    def add(self, result, username='', ip='', detail=''):
        event = {
            'at': self._clock(),
            'result': str(result),
            'username': str(username or ''),
            'ip': str(ip or ''),
            'detail': str(detail or ''),
        }
        with self._lock:
            self._events.append(event)
            if len(self._events) > self._limit:
                del self._events[:len(self._events) - self._limit]
        return event

    def recent(self, limit=30):
        with self._lock:
            events = list(self._events[-max(1, int(limit)):])
        events.reverse()
        return events

    def clear(self):
        with self._lock:
            count = len(self._events)
            self._events = []
        return count


class SessionStore(object):
    """内存会话表：token -> {role, station_id, expires_at}。"""

    def __init__(self, ttl=SESSION_TTL_SECONDS, clock=None):
        self._ttl = float(ttl)
        self._clock = clock or time.time
        self._lock = threading.RLock()
        self._sessions = {}

    def create(self, role, station_id=None, ttl=None):
        if role not in (ROLE_ADMIN, ROLE_STATION):
            raise ValueError('未知角色')
        token = secrets.token_urlsafe(TOKEN_BYTES)
        lifetime = self._ttl if ttl is None else float(ttl)
        now = self._clock()
        entry = {
            'role': role,
            'station_id': station_id,
            'created_at': now,
            'expires_at': now + lifetime,
        }
        with self._lock:
            self._purge_locked(now)
            self._sessions[token] = entry
        return token, entry['expires_at']

    def resolve(self, token):
        """返回会话副本；不存在或已过期返回 None。"""
        if not isinstance(token, str) or not token:
            return None
        now = self._clock()
        with self._lock:
            entry = self._sessions.get(token)
            if entry is None:
                return None
            if entry['expires_at'] <= now:
                self._sessions.pop(token, None)
                return None
            session = dict(entry)
        session['token'] = token
        return session

    def revoke(self, token):
        with self._lock:
            return self._sessions.pop(token, None) is not None

    def revoke_station(self, station_id):
        """工位被删除或改密码时，踢掉它所有已登录会话。"""
        with self._lock:
            doomed = [token for token, entry in self._sessions.items()
                      if entry.get('station_id') == station_id]
            for token in doomed:
                self._sessions.pop(token, None)
        return len(doomed)

    def purge_expired(self):
        with self._lock:
            return self._purge_locked(self._clock())

    def _purge_locked(self, now):
        doomed = [token for token, entry in self._sessions.items()
                  if entry['expires_at'] <= now]
        for token in doomed:
            self._sessions.pop(token, None)
        return len(doomed)

    def count(self):
        with self._lock:
            return len(self._sessions)
