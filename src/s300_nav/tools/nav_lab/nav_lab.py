#!/usr/bin/env python3
"""s300 导航调参实验台。

用法:
  python3 nav_lab.py scenarios/u_turn.yaml                # 跑一个场景
  python3 nav_lab.py scenarios/                            # 跑目录下全部场景
  python3 nav_lab.py scenarios/ --params k:v,k2:v2         # 覆盖参数再跑

每个场景独立 ROS_DOMAIN_ID / GZ_PARTITION，跑完强制清理，结果写 JSON + 打印对比表。
"""
import argparse, json, os, signal, subprocess, sys, time, glob
import yaml, rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PKG = os.path.dirname(ROOT)


def load(path):
    with open(path) as f:
        return yaml.safe_load(f)


def gz(req_args):
    return subprocess.run(['gz', 'service'] + req_args, capture_output=True, text=True)


def inject(obstacle):
    name, x, y, z = obstacle['name'], *obstacle['pose']
    sx, sy, sz = obstacle.get('size', [0.15, 1.0, 1.2])
    sdf = ("<sdf version='1.8'><model name='%s'><static>true</static>"
           "<pose>%.3f %.3f %.3f 0 0 0</pose><link name='body'>"
           "<collision name='c'><geometry><box><size>%.3f %.3f %.3f</size></box></geometry></collision>"
           "</link></model></sdf>" % (name, x, y, z, sx, sy, sz))
    out = gz(['-s', '/world/%s/create' % obstacle['world'], '--reqtype', 'gz.msgs.EntityFactory',
              '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', 'sdf: ' + json.dumps(sdf)])
    return 'data: true' in out.stdout


def wait_active(domain, timeout=120.0):
    os.environ['ROS_DOMAIN_ID'] = str(domain)
    rclpy.init()
    n = rclpy.create_node('nav_lab_ready')
    cli = n.create_client(GetState, '/bt_navigator/get_state')
    ok = False
    end = time.time() + timeout
    if cli.wait_for_service(timeout_sec=60):
        while time.time() < end:
            f = cli.call_async(GetState.Request())
            rclpy.spin_until_future_complete(n, f, timeout_sec=2)
            if f.done() and f.result().current_state.label == 'active':
                ok = True
                break
            time.sleep(0.5)
    n.destroy_node()
    rclpy.shutdown()
    return ok


def send_goal(domain, goal):
    os.environ['ROS_DOMAIN_ID'] = str(domain)
    rclpy.init()
    n = rclpy.create_node('nav_lab_goal')
    cli = ActionClient(n, NavigateToPose, '/navigate_to_pose')
    if not cli.wait_for_server(timeout_sec=30):
        n.destroy_node(); rclpy.shutdown(); return None
    g = NavigateToPose.Goal()
    g.pose.header.frame_id = 'map'
    g.pose.pose.position.x = float(goal[0])
    g.pose.pose.position.y = float(goal[1])
    import math
    yaw = float(goal[2]) if len(goal) > 2 else 0.0
    g.pose.pose.orientation.z = math.sin(yaw / 2.0)
    g.pose.pose.orientation.w = math.cos(yaw / 2.0)
    fut = cli.send_goal_async(g)
    rclpy.spin_until_future_complete(n, fut, timeout_sec=10)
    handle = fut.result()
    if handle is None or not handle.accepted:
        n.destroy_node(); rclpy.shutdown(); return None
    res = handle.get_result_async()
    t0 = time.time()
    while not res.done() and time.time() - t0 < 300:
        rclpy.spin_once(n, timeout_sec=0.2)
    status = res.result().status if res.done() else 0
    n.destroy_node(); rclpy.shutdown()
    return status




def nav_cpu_seconds():
    total = 0.0
    for pid in os.listdir('/proc'):
        if not pid.isdigit():
            continue
        try:
            with open('/proc/%s/cmdline' % pid, 'rb') as f:
                cmd = f.read().decode('utf-8', 'ignore')
            if 'nav2_' not in cmd and '/lib/s300_nav/' not in cmd:
                continue
            with open('/proc/%s/stat' % pid) as f:
                parts = f.read().split()
            total += (int(parts[13]) + int(parts[14])) / 100.0
        except Exception:
            continue
    return total

def run_one(sc, domain, params_file, logdir):
    name = sc['name']
    log = os.path.join(logdir, name + '.log')
    env = dict(os.environ, ROS_DOMAIN_ID=str(domain), GZ_PARTITION='navlab%d' % domain)
    cmd = ['ros2', 'launch', 's300_nav', 'patrol_bringup.launch.py', 'headless:=true', 'gui:=false',
           'patrol:=false', 'world:=%s' % sc['world'], 'map:=%s' % sc.get('map', 'patrol_complex.yaml'),
           'spawn_x:=%s' % sc['spawn'][0], 'spawn_y:=%s' % sc['spawn'][1],
           'spawn_yaw:=%s' % (sc['spawn'][2] if len(sc['spawn']) > 2 else 0.0),
           'params_file:=%s' % params_file,
           'bt_xml:=%s' % sc.get('bt_xml', 'navigate_to_pose_escape.xml'),
           'collision_monitor:=%s' % str(sc.get('collision_monitor', True)).lower()]
    f = open(log, 'w')
    proc = subprocess.Popen(cmd, env=env, stdout=f, stderr=subprocess.STDOUT, preexec_fn=os.setsid)
    result = {'scenario': name, 'pass': False}
    try:
        if not wait_active(domain):
            result['error'] = 'stack did not activate'
            return result
        for ob in sc.get('obstacles', []):
            inject(dict(ob, world=sc.get('world_name', 'patrol_world')))
        time.sleep(1.5)
        cpu0 = nav_cpu_seconds()
        t0 = time.time()
        status = send_goal(domain, sc['goal'])
        elapsed = time.time() - t0
        cpu1 = nav_cpu_seconds()
        result['nav_cpu_cores'] = round((cpu1 - cpu0) / max(elapsed, 0.1), 2)
        result['status'] = status
        result['elapsed_s'] = round(elapsed, 2)
        text = open(log, errors='ignore').read()
        result['escapes'] = text.count('escape #')
        result['stall_trips'] = text.count('stall guard tripped')
        result['monitor_stops'] = text.count('Robot to stop')
        exp = sc.get('expect', {})
        result['pass'] = (status == 4 and result['escapes'] <= exp.get('max_recoveries', 99)
                          and elapsed <= exp.get('max_duration_s', 600)
                          and result['monitor_stops'] <= exp.get('max_monitor_stops', 99))
    finally:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGINT)
            proc.wait(timeout=10)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass
        f.close()
    return result


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('path')
    ap.add_argument('--params', default='nav2_params_escape.yaml')
    ap.add_argument('--domain', type=int, default=140)
    ap.add_argument('--out', default='/tmp/nav_lab')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    files = sorted(glob.glob(a.path)) if a.path.endswith('.yaml') else sorted(glob.glob(os.path.join(a.path, '*.yaml')))
    rows = []
    for i, fp in enumerate(files):
        sc = load(fp)
        print('[%d/%d] %s' % (i + 1, len(files), sc['name']), flush=True)
        r = run_one(sc, a.domain + i, a.params, a.out)
        rows.append(r)
        print('   ', json.dumps(r, ensure_ascii=False), flush=True)
    out = os.path.join(a.out, 'results.json')
    json.dump(rows, open(out, 'w'), ensure_ascii=False, indent=2)
    print('\n| 场景 | 到达 | 耗时(s) | 脱困 | Monitor停 | 判定 |')
    print('|---|---|---|---|---|---|')
    for r in rows:
        print('| %s | %s | %s | %s | %s | %s | %s |' % (
            r['scenario'], r.get('status'), r.get('elapsed_s'), r.get('escapes'),
            r.get('monitor_stops'), 'PASS' if r['pass'] else 'FAIL', r.get('nav_cpu_cores')))
    print('\n结果: ' + out)


if __name__ == '__main__':
    main()
