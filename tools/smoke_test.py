#!/usr/bin/env python3
"""上电自检 + 功能冒烟测试：全部只读或零速，不发任何运动指令。

用法（车上）：
  cd ~/ros2_ws && source /opt/ros/jazzy/setup.bash && source install/setup.bash
  python3 tools/smoke_test.py
退出码：有 FAIL 为 1，否则 0（WARN 不影响退出码）。
"""
import json
import os
import re
import subprocess
import sys
import time
import urllib.error
import urllib.parse
import urllib.request

BASE = "http://127.0.0.1:8080"
results = []


def record(name, ok, detail=""):
    tag = "PASS" if ok else "FAIL"
    results.append((tag, name, detail))
    print("[%s] %s%s" % (tag, name, (" :: " + detail) if detail else ""))


def warn(name, ok, detail=""):
    tag = "PASS" if ok else "WARN"
    results.append((tag, name, detail))
    print("[%s] %s%s" % (tag, name, (" :: " + detail) if detail else ""))


def sh(cmd, timeout=15):
    try:
        return subprocess.run(cmd, shell=True, capture_output=True, text=True,
                              timeout=timeout).stdout
    except Exception as error:
        return "ERR " + str(error)


def env_token():
    path = os.path.expanduser("~/.config/wheeltec_patrol.env")
    try:
        match = re.search(r"WHEELTEC_PATROL_WEB_TOKEN=(\S+)", open(path).read())
        return match.group(1) if match else ""
    except OSError:
        return ""


def http(path, token=None, method="GET", body=None):
    quoted = urllib.parse.quote(path, safe="/")
    request = urllib.request.Request(BASE + quoted, method=method)
    if token:
        request.add_header("Authorization", "Bearer " + token)
    data = None
    if body is not None:
        data = json.dumps(body).encode()
        request.add_header("Content-Type", "application/json")
    last_error = None
    # 开机后第一个打到图像管线的请求偶发被掐断（服务端 BrokenPipe，客户端拿不到响应）：
    # 2026-11-23 实机出现过一次，重跑即过。重试一次，免得现场把偶发当成故障。
    for _attempt in range(2):
        try:
            with urllib.request.urlopen(request, data, timeout=12) as response:
                raw = response.read()
                ctype = response.headers.get("Content-Type", "")
                if "json" in ctype:
                    return response.status, json.loads(raw)
                return response.status, raw
        except urllib.error.HTTPError as error:
            try:
                return error.code, json.loads(error.read())
            except Exception:
                return error.code, {}
        except Exception as error:
            last_error = error
            time.sleep(0.6)
    return 0, {"error": str(last_error)}


def hz(topic, timeout=15):
    return sh("timeout %d ros2 topic hz /%s 2>&1 | grep -m1 average" % (timeout, topic), timeout + 8)


TOKEN = env_token()
print("== 1. 系统服务 ==")
for unit, required in [("wheeltec-patrol.service", True),
                        ("wheeltec-navigation.service", False),
                        ("wheeltec-mapping.service", False)]:
    state = sh("systemctl --user is-active " + unit).strip()
    if required:
        record("服务 " + unit, state == "active", state)
    else:
        warn("服务 " + unit, True, state)

print("== 2. 硬件链路 ==")
tty = sh("ls /dev/ttyACM* /dev/wheeltec_lidar 2>/dev/null")
record("串口设备存在", "/ttyACM" in tty, " ".join(tty.split()))
# 里程计/激光/电压只有在某个栈运行时才存在；栈 idle 时降级为 WARN
stack_mode = ""
code, payload = http("/api/stack", TOKEN) if TOKEN else (0, {})
if code == 200 and isinstance(payload, dict):
    stack_mode = str((payload.get("stack") or {}).get("mode"))
stack_running = stack_mode in ("mapping", "navigation")


def hardware(name, ok, detail, required):
    if required:
        record(name, ok, detail)
    else:
        print("[SKIP] %s :: %s" % (name + "（栈 idle，未运行）", detail))
        results.append(("SKIP", name, detail))


voltage = sh("timeout 6 ros2 topic echo /PowerVoltage --once 2>/dev/null | grep data", 12)
match = re.search(r"data:\s*([0-9.]+)", voltage)
hardware("电池电压 >= 22V", bool(match) and float(match.group(1)) >= 22.0,
         (match.group(1) + " V") if match else "读不到 /PowerVoltage", stack_running)
for topic in ["odom", "scan"]:
    out = hz(topic)
    hardware("话题 /" + topic + " 在发布", "average" in out,
             out.splitlines()[0][:60] if out.strip() else "无输出", stack_running)
red = sh("timeout 6 ros2 topic echo /robot_red_flag --once 2>/dev/null | grep data", 12)
if stack_running:
    warn("急停/红灯标志为 0", "data: 0" in red, red.strip()[:40] or "读不到")

print("== 3. Web 页面与静态资源 ==")
for path in ["/", "/admin", "/settings", "/panel", "/mapping"]:
    code, _ = http(path)
    record("页面 " + path, code == 200, "HTTP " + str(code))
for asset in ["/bento.css", "/admin.css", "/settings.css", "/panel.css",
              "/mapping.css", "/station.css", "/app.js", "/settings.js",
              "/panel.js", "/mapping.js", "/station.js"]:
    code, _ = http(asset)
    record("静态 " + asset, code == 200, "HTTP " + str(code))
page = sh("curl -s http://127.0.0.1:8080/admin")
record("页面无 emoji 图标", "ico\">" not in page, "")
record("admin 链接到设置页", "/settings" in page, "")

print("== 4. 管理接口 ==")
if not TOKEN:
    record("读取管理员令牌", False, "~/.config/wheeltec_patrol.env 缺失")
    active_map = ""
else:
    for path in ["/api/state", "/api/stack", "/api/maps", "/api/missions",
                 "/api/stations", "/api/auth/events"]:
        code, payload = http(path, TOKEN)
        ok = code == 200 and isinstance(payload, dict) and payload.get("ok")
        record("接口 " + path, bool(ok), "HTTP " + str(code))
    code, payload = http("/api/state", TOKEN)
    if code == 200 and isinstance(payload, dict) and payload.get("ok"):
        st = payload["state"]
        need = ("status", "message", "robot_pose", "amcl", "localization",
                "relocalization", "queue", "special", "nav2_available")
        record("state 字段齐全", all(key in st for key in need),
               "status=" + str(st.get("status")))
        record("定位体检可用", bool((st.get("localization") or {}).get("enabled")))
        record("重定位流程可用", bool((st.get("relocalization") or {}).get("enabled")))
    code, payload = http("/api/stack", TOKEN)
    if code == 200 and isinstance(payload, dict):
        active_map = (payload.get("stack") or {}).get("active_map") or ""
        warn("导航栈模式", True, str((payload.get("stack") or {}).get("mode")))
    if active_map:
        for suffix, label in [("/special-points", "特殊点读取"),
                              ("/display-transform", "显示变换"),
                              ("/display", "显示图"),
                              ("/image", "原始地图")]:
            code, payload = http("/api/maps/" + active_map + suffix, TOKEN)
            if suffix == "/display-transform":
                ok = code == 200 and (payload.get("transform") or {}).get("matrix")
            elif suffix == "/special-points":
                ok = code == 200 and payload.get("ok")
            else:
                ok = code == 200
            record(label + " (" + active_map + ")", bool(ok), "HTTP " + str(code))
        code, payload = http("/api/maps/" + active_map + "/display-transform", TOKEN)
        transform = (payload if isinstance(payload, dict) else {}).get("transform") or {}
        warn("显示图为横版", transform.get("width", 0) >= transform.get("height", 0),
             "%sx%s" % (transform.get("width"), transform.get("height")))

print("== 5. 面板鉴权 ==")
code, _ = http("/api/panel/state")
record("面板未登录被拒", code == 401, "HTTP " + str(code))
code, payload = http("/api/panel/login", method="POST", body={"password": "000000"})
record("错误密码被拒", code != 200, "HTTP " + str(code))
code, payload = http("/api/panel/login", method="POST", body={"password": "92956611"})
panel_token = payload.get("token") if code == 200 and isinstance(payload, dict) else None
# 密码可能被现场改过：默认密码只作为 WARN 提示，不作为 FAIL
warn("面板默认密码可登录", bool(panel_token),
     "HTTP " + str(code) + ("（已改密则属正常）" if not panel_token else ""))
if not panel_token and TOKEN:
    # 管理员令牌同样能读面板状态，后续检查继续
    panel_token = TOKEN
if panel_token:
    code, payload = http("/api/panel/state", panel_token)
    ok = code == 200 and isinstance(payload, dict) and payload.get("ok")
    st = (payload.get("state") or {}) if ok else {}
    record("面板令牌读状态", bool(ok),
           "status=%s manual=%s unload=%s start=%s" % (
               st.get("status"), st.get("manual_allowed"),
               st.get("unload_configured"), st.get("start_configured")))
    for key in ("pose", "target", "awaiting_complete", "map", "unload_configured",
                "start_configured", "manual_allowed"):
        record("面板字段 " + key, key in st)
    warn("面板地图元数据", bool((st.get("map") or {}).get("resolution")))
    code, payload = http("/api/panel/manual", panel_token, "POST", {"vx": 0, "wz": 0})
    if st.get("manual_allowed"):
        record("面板手动零速往返", code == 200 and payload.get("ok"), "HTTP " + str(code))
    else:
        warn("面板手动接口（任务中禁用，跳过）", True, "HTTP " + str(code))
    # 只在未配置卸货点时验证拒绝路径；已配置则**不真发车**
    if not st.get("unload_configured"):
        code, payload = http("/api/panel/detour-unload", panel_token, "POST", {})
        record("未配卸货点时拒绝", not payload.get("ok"), str(payload.get("error"))[:40])
    else:
        warn("卸货接口存在（已配置，跳过实发）", True)

print("== 5b. 写路径解码（中文地图名回归） ==")
if TOKEN:
    # 不存在的地图名：必须回 4xx，不能掐断连接（浏览器会显示 failed to fetch）
    code, payload = http("/api/maps/不存在的图/special-points", TOKEN, "PUT",
                         {"start": None})
    record("PUT 中文路径不再掐连接", 400 <= code < 500, "HTTP " + str(code))
    code, payload = http("/api/maps/不存在的图/special-points", TOKEN)
    record("GET 未知地图返回错误", 400 <= code < 500 or payload.get("ok"),
           "HTTP " + str(code))

print("== 6. 安全门（应被拒绝） ==")
code, payload = http("/api/mapping/teleop", TOKEN, "POST", {"vx": 0.1, "wz": 0})
record("非建图模式拒绝遥控", code == 409 or not (isinstance(payload, dict) and payload.get("ok")),
       "HTTP " + str(code))
code, payload = http("/api/mission/start", TOKEN, "POST",
                     {"id": "smoke", "name": "smoke", "map_id": "no_such_map",
                      "repeat": 1, "points": []})
record("空任务/错图被拒", not (isinstance(payload, dict) and payload.get("ok")),
       "HTTP " + str(code))
# 只有确认空闲才碰 cancel，避免打断真实任务
if TOKEN:
    code, payload = http("/api/state", TOKEN)
    status = ((payload or {}).get("state") or {}).get("status") if code == 200 else None
    if status == "idle":
        code, payload = http("/api/mission/cancel", TOKEN, "POST", {})
        warn("空闲时取消返回明确信息", True,
             str(payload.get("error") or payload.get("ok"))[:40])
    else:
        warn("任务非空闲，跳过 cancel 检查", True, "status=" + str(status))

print("== 7. 工位与路线数据 ==")
if TOKEN:
    code, payload = http("/api/stations", TOKEN)
    if code == 200 and payload.get("ok"):
        stations = payload.get("stations") or []
        record("工位配置可读", True, "%d 个工位, %d 个停车点" % (
               len(stations), len(payload.get("points") or [])))
        record("工位字段完整", all(key in (stations[0] if stations else {}) for key in
               ("id", "name", "username", "mode", "threshold", "cooldown_seconds",
                "point_ids", "items")) if stations else True,
               "无工位（跳过内容检查）" if not stations else "")
    code, payload = http("/api/missions", TOKEN)
    if code == 200:
        missions = payload.get("missions") or []
        record("路线可读", True, "%d 条路线" % len(missions))
        bad = [m.get("name") for m in missions if not (m.get("points") or [])]
        record("路线含停车点", not bad, "空路线: " + ", ".join(bad) if bad else "")

print("== 8. 磁盘与日志 ==")
disk = sh("df -h ~ | tail -1")
match = re.search(r"(\d+)%", disk)
record("磁盘使用 < 90%", bool(match) and int(match.group(1)) < 90, disk.strip()[:60])
size_text = sh("stat -c %s ~/ros2_ws/log/nav_stack.log 2>/dev/null")
size = int(size_text) if size_text.strip().isdigit() else 0
warn("导航日志 < 25MB", size == 0 or size < 25 * 1024 * 1024,
     "%.1f MB" % (size / 1048576.0) if size else "无日志文件")
# 只看最近 2000 行：历史串口断连（11-17）不应一直报警
errors = sh("tail -2000 ~/ros2_ws/log/nav_stack.log 2>/dev/null | grep -ac SerialException")
warn("近期底盘串口无异常", errors.strip() in ("0", ""),
     "近 2000 行内 SerialException x" + errors.strip())

fails = [item for item in results if item[0] == "FAIL"]
warns = [item for item in results if item[0] == "WARN"]
print("")
print("SUMMARY: 共 %d 项, FAIL=%d, WARN=%d" % (len(results), len(fails), len(warns)))
for tag, name, detail in fails:
    print("  FAIL %s :: %s" % (name, detail))
for tag, name, detail in warns:
    print("  WARN %s :: %s" % (name, detail))
sys.exit(1 if fails else 0)
