"""密码策略、登录限流与审计的单元测试（不依赖 ROS）。"""
from wheeltec_patrol.auth import (
    LOGIN_BASE_LOCK_SECONDS, LOGIN_MAX_FAILURES, LOGIN_MAX_LOCK_SECONDS,
    MIN_PASSWORD_LENGTH, AuthEventLog, LoginThrottle, LoginThrottled,
    dummy_hash, hash_password, validate_password, verify_password,
)


class Clock(object):
    def __init__(self):
        self.now = 1000.0

    def __call__(self):
        return self.now


# ───────────────────────── 密码策略 ─────────────────────────

def test_password_minimum_length():
    assert MIN_PASSWORD_LENGTH == 8
    for bad in ('', 'abc', 'short12'):
        try:
            validate_password(bad)
        except ValueError:
            continue
        raise AssertionError('过短密码被接受: ' + repr(bad))
    validate_password('longenough')


def test_password_must_differ_from_username():
    try:
        validate_password('oKaShi2026', username='okashi2026')
    except ValueError as error:
        assert '账号' in str(error)
    else:
        raise AssertionError('密码与账号相同却通过校验')
    validate_password('okashi-2026', username='okashi2026')


def test_password_rejects_common_weak_passwords():
    for bad in ('password', '12345678', 'wheeltec'):
        try:
            validate_password(bad)
        except ValueError:
            continue
        raise AssertionError('弱密码被接受: ' + bad)


def test_hash_password_applies_policy():
    try:
        hash_password('abc', iterations=1000)
    except ValueError:
        pass
    else:
        raise AssertionError('hash_password 未校验密码长度')
    stored = hash_password('gongwei-1234', iterations=1000, username='gongwei1')
    assert stored.startswith('pbkdf2_sha256$1000$')
    assert verify_password('gongwei-1234', stored)
    assert not verify_password('gongwei-1235', stored)


def test_dummy_hash_never_matches():
    stored = dummy_hash(iterations=1000)
    assert not verify_password('anything', stored)
    assert not verify_password('', stored)


# ───────────────────────── 登录限流 ─────────────────────────

def _throttle(clock, **overrides):
    options = {
        'max_failures': 3, 'ip_max_failures': 99,
        'base_lock': 300, 'max_lock': 3600,
    }
    options.update(overrides)
    return LoginThrottle(clock=clock, **options)


def test_lockout_after_max_failures():
    clock = Clock()
    throttle = _throttle(clock)
    for _ in range(2):
        assert throttle.record_failure('oKaShi', '10.0.0.5')['locked_seconds'] == 0
    assert throttle.retry_after('oKaShi', '10.0.0.5') == 0
    outcome = throttle.record_failure('oKaShi', '10.0.0.5')
    assert outcome['locked_seconds'] == LOGIN_BASE_LOCK_SECONDS
    assert outcome['failures'] == 3           # 本测试配置的阈值
    assert LOGIN_MAX_FAILURES == 5            # 生产默认值
    assert throttle.retry_after('oKaShi', '10.0.0.5') == LOGIN_BASE_LOCK_SECONDS
    try:
        throttle.check('oKaShi', '10.0.0.5')
    except LoginThrottled as error:
        assert error.retry_after == LOGIN_BASE_LOCK_SECONDS
    else:
        raise AssertionError('锁定期内没有拒绝登录')


def test_lock_expires_then_backoff_doubles():
    clock = Clock()
    throttle = _throttle(clock, max_failures=2)
    throttle.record_failure('a', 'ip')
    assert throttle.record_failure('a', 'ip')['locked_seconds'] == 300
    clock.now += 301
    assert throttle.retry_after('a', 'ip') == 0          # 锁已过期
    throttle.record_failure('a', 'ip')
    assert throttle.record_failure('a', 'ip')['locked_seconds'] == 600   # 翻倍
    clock.now += 601
    throttle.record_failure('a', 'ip')
    assert throttle.record_failure('a', 'ip')['locked_seconds'] == 1200


def test_lock_duration_is_capped():
    clock = Clock()
    throttle = _throttle(clock, max_failures=1, base_lock=300, max_lock=600)
    outcome = None
    for _ in range(6):
        outcome = throttle.record_failure('a', 'ip')
        clock.now += 1
    assert outcome['locked_seconds'] == LOGIN_MAX_LOCK_SECONDS or         outcome['locked_seconds'] == 600


def test_success_clears_failures_and_backoff():
    clock = Clock()
    throttle = _throttle(clock, max_failures=2)
    throttle.record_failure('a', 'ip')
    throttle.record_success('a', 'ip')
    assert throttle.failure_count('a', 'ip') == 0
    throttle.record_failure('a', 'ip')
    # 成功登录后重新计数，锁定时长不翻倍
    assert throttle.record_failure('a', 'ip')['locked_seconds'] == 300


def test_failure_counter_decays_after_window():
    clock = Clock()
    throttle = _throttle(clock, max_failures=3, failure_window=900)
    throttle.record_failure('a', 'ip')
    throttle.record_failure('a', 'ip')
    clock.now += 901                       # 超过窗口，计数清零
    assert throttle.failure_count('a', 'ip') == 0
    assert throttle.record_failure('a', 'ip')['locked_seconds'] == 0


def test_ip_dimension_locks_spraying_from_one_source():
    clock = Clock()
    throttle = _throttle(clock, max_failures=99, ip_max_failures=3)
    for index in range(2):
        assert throttle.record_failure(
            'user' + str(index), '10.0.0.9')['locked_seconds'] == 0
    assert throttle.record_failure('user2', '10.0.0.9')['locked_seconds'] == 300
    # 同一 IP 上的其它账号也被挡住，别的 IP 不受影响
    assert throttle.retry_after('someone', '10.0.0.9') == 300
    assert throttle.retry_after('user0', '10.0.0.1') == 0


def test_unlock_by_account_and_all():
    clock = Clock()
    throttle = _throttle(clock, max_failures=1)
    throttle.record_failure('a', '')
    throttle.record_failure('b', '')
    assert len(throttle.locked_entries()) == 2
    assert throttle.unlock('a') == 1
    assert throttle.retry_after('a', '') == 0
    assert throttle.retry_after('b', '') == 300
    assert throttle.unlock() >= 1
    assert throttle.locked_entries() == []


def test_locked_entries_report_remaining_time():
    clock = Clock()
    throttle = _throttle(clock, max_failures=1)
    throttle.record_failure('a', '')
    clock.now += 100
    entry = throttle.locked_entries()[0]
    assert entry['scope'] == 'user'
    assert entry['target'] == 'a'
    assert entry['remaining_seconds'] == 200


# ───────────────────────── 审计事件 ─────────────────────────

def test_auth_event_log_keeps_recent_events():
    clock = Clock()
    log = AuthEventLog(limit=3, clock=clock)
    for index in range(5):
        clock.now += 1
        log.add('failure', 'user' + str(index), '10.0.0.' + str(index), 'x')
    recent = log.recent(10)
    assert len(recent) == 3
    assert recent[0]['username'] == 'user4'      # 最新的在前
    assert recent[-1]['username'] == 'user2'
    assert log.clear() == 3
    assert log.recent() == []
