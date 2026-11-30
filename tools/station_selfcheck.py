"""工位功能自检：不依赖 ROS、不依赖 pytest，本机与树莓派都能直接跑。

    python3 tools/station_selfcheck.py

覆盖范围：
  1. 账号密码哈希与会话生命周期
  2. 工位配置校验、计数、阈值判定
  3. 叫车调度全链路（复用真实 PatrolRuntime：排队 → 到站 → 等确认 → 清零）
  4. Web 角色隔离（工位令牌够不到管理端接口，管理端令牌也没有工位身份）
"""
import importlib
import sys
import traceback
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / 'src' / 'wheeltec_patrol'
sys.path.insert(0, str(PACKAGE))
sys.path.insert(0, str(PACKAGE / 'test'))

MODULES = (
    'test_auth_login',
    'test_localization_check',
    'test_station_store',
    'test_station_scheduler',
    'test_station_web',
)


def main():
    passed = 0
    failures = []
    for name in MODULES:
        try:
            module = importlib.import_module(name)
        except Exception:
            failures.append((name, traceback.format_exc()))
            continue
        for attr in sorted(dir(module)):
            if not attr.startswith('test_'):
                continue
            function = getattr(module, attr)
            if not callable(function):
                continue
            try:
                function()
                passed += 1
                print('  ok   ' + name + '.' + attr)
            except Exception:
                failures.append((name + '.' + attr, traceback.format_exc()))
                print('  FAIL ' + name + '.' + attr)
    print()
    print('通过 ' + str(passed) + ' 项，失败 ' + str(len(failures)) + ' 项')
    for name, detail in failures:
        print()
        print('=== ' + name + ' ===')
        print(detail.rstrip())
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
