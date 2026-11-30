#!/usr/bin/env python3
"""wheeltec 配网页：车在陌生环境没有已知网络时自己开热点，手机连上后配网。

设计要点
- 单网卡：开热点时车不在别的网里，只等服务端配置；配好就切走，热点消失。
- 扫描快照：AP 模式下扫描会断客户端，所以进 AP 之前先扫一次存起来，页面用快照。
- 配错自动退回：切过去 40 秒还没连上就删掉这条配置、重开热点，页面能看到原因。
- 只服务 10.42.0.0/24（热点网段）和 127.0.0.1；别的来源一律 403。
"""
import json
import os
import re
import secrets
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

def _cfg(path, default=''):
    try:
        with open(path, 'r', encoding='utf-8') as handle:
            value = handle.read().strip()
            return value or default
    except OSError:
        return default


# 连接名与 SSID 单一真相：改 /etc/wheeltec-wifi/ap.ssid，两边一起变
AP_NAME = _cfg('/etc/wheeltec-wifi/ap.ssid', 'oKaShi-setup')
AP_SSID_FILE = '/etc/wheeltec-wifi/ap.ssid'
AP_PSK_FILE = '/etc/wheeltec-wifi/ap.psk'
PIN_FILE = '/etc/wheeltec-wifi/pin'
RUN_DIR = '/run/wheeltec-wifi'
SCAN_FILE = '/var/lib/wheeltec-wifi/scan.json'
PORT = 80
AP_SUBNET = '10.42.0.'
NO_NETWORK_GRACE = 60
LOOP_INTERVAL = 10

_lock = threading.RLock()
_state = {'ap': False, 'attempting': False, 'rescanning': False, 'last': None,
          'started': time.time()}
_pin_failures = {}


def run(cmd, timeout=60):
    try:
        proc = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        return proc.returncode, (proc.stdout or '') + (proc.stderr or '')
    except subprocess.TimeoutExpired:
        return 124, 'timeout'
    except Exception as error:
        return 1, str(error)


def log(message):
    print('[%s] %s' % (time.strftime('%H:%M:%S'), message), flush=True)


def read_file(path, default=''):
    try:
        with open(path, 'r', encoding='utf-8') as handle:
            return handle.read().strip()
    except OSError:
        return default


def active_connections():
    rc, out = run(['nmcli', '-t', '-f', 'NAME,DEVICE', 'con', 'show', '--active'], 15)
    items = []
    for line in out.splitlines():
        if ':' not in line:
            continue
        name, _, device = line.rpartition(':')
        items.append((name.replace('\\:', ':'), device))
    return items


def wifi_up():
    for name, device in active_connections():
        if device == 'wlan0' and name != AP_NAME:
            return True
    return False


def ap_active():
    return any(name == AP_NAME for name, _ in active_connections())


def start_ap(scan=True):
    with _lock:
        if ap_active() or _state['attempting']:
            return
        if scan:
            snapshot_scan()
        run(['nmcli', 'con', 'up', AP_NAME], 30)
        _state['ap'] = ap_active()
        log('AP %s' % ('已开启' if _state['ap'] else '开启失败'))


def stop_ap():
    run(['nmcli', 'con', 'down', AP_NAME], 20)
    _state['ap'] = ap_active()


def snapshot_scan():
    rc, out = run(['nmcli', '-t', '-f', 'SSID,SIGNAL,SECURITY', 'device', 'wifi', 'list'], 25)
    best = {}
    for line in out.splitlines():
        parts = line.rsplit(':', 2)
        if len(parts) != 3:
            continue
        ssid, signal, security = parts
        ssid = ssid.replace('\\:', ':').replace('\\\\', '\\').strip()
        if not ssid:
            continue
        try:
            signal = int(signal)
        except ValueError:
            continue
        if ssid not in best or signal > best[ssid]['signal']:
            best[ssid] = {'ssid': ssid, 'signal': signal, 'security': security or '--'}
    networks = sorted(best.values(), key=lambda item: -item['signal'])
    os.makedirs(RUN_DIR, exist_ok=True)
    try:
        with open(SCAN_FILE, 'w', encoding='utf-8') as handle:
            json.dump({'at': time.time(), 'networks': networks}, handle, ensure_ascii=False)
    except OSError:
        pass
    return networks


def load_scan():
    try:
        with open(SCAN_FILE, 'r', encoding='utf-8') as handle:
            return json.load(handle)
    except (OSError, ValueError):
        return {'at': 0, 'networks': snapshot_scan()}


def profile_for_ssid(ssid):
    rc, out = run(['nmcli', '-t', '-f', 'NAME', 'con', 'show'], 15)
    for raw in out.splitlines():
        if not raw.strip():
            continue
        name = raw.replace('\\:', ':')
        rc2, value = run(['nmcli', '-g', '802-11-wireless.ssid', 'con', 'show', name], 10)
        if rc2 == 0 and value.strip() == ssid:
            return name
    return None


def get_psk(name):
    rc, out = run(['nmcli', '-s', '-g', '802-11-wireless-security.psk',
                   'con', 'show', name], 10)
    return out.strip() if rc == 0 else ''


def apply_profile(ssid, psk, priority):
    name = profile_for_ssid(ssid)
    created = False
    old_psk = ''
    if name is None:
        name = 'wifi-' + re.sub(r'[^A-Za-z0-9_-]', '_', ssid)[:16] + '-' + secrets.token_hex(3)
        rc, out = run(['nmcli', 'con', 'add', 'type', 'wifi', 'ifname', 'wlan0',
                       'con-name', name, 'ssid', ssid], 20)
        if rc != 0:
            return None, False, '创建配置失败：' + out.strip()[:120]
        created = True
    if psk:
        if not created:
            old_psk = get_psk(name)   # 失败时回滚，别把好密码冲掉
        run(['nmcli', 'con', 'mod', name, 'wifi-sec.key-mgmt', 'wpa-psk',
             'wifi-sec.psk', psk], 20)
    elif created:
        run(['nmcli', 'con', 'mod', name, 'wifi-sec.key-mgmt', 'none'], 20)
    # 已有配置 + 密码留空 = 只想重连，别动它的密码
    run(['nmcli', 'con', 'mod', name, 'connection.autoconnect', 'yes'], 20)
    run(['nmcli', 'con', 'mod', name, 'connection.autoconnect-priority', str(priority)], 20)
    run(['nmcli', 'con', 'mod', name, 'connection.autoconnect-retries', '3'], 20)
    run(['nmcli', 'con', 'mod', name, 'ipv4.method', 'auto'], 20)
    return name, created, '', old_psk


def rescan_worker():
    with _lock:
        _state['rescanning'] = True
    was_ap = ap_active()
    log('重新扫描：AP=%s' % was_ap)
    if was_ap:
        stop_ap()
        time.sleep(2)
    snapshot_scan()
    if was_ap:
        time.sleep(1)
        start_ap(scan=False)
    with _lock:
        _state['rescanning'] = False
    log('重新扫描完成')


def connect_worker(ssid, psk, priority):
    log('开始连接 %s' % ssid)
    with _lock:
        _state['attempting'] = True
        _state['last'] = {'ssid': ssid, 'result': 'running', 'at': time.time(), 'message': '正在连接…'}
    name, created, err, old_psk = apply_profile(ssid, psk, priority)
    ok = False
    message = err
    if name:
        rc, out = run(['nmcli', 'con', 'up', name], 45)
        ok = rc == 0
        if not ok:
            low = out.lower()
            if 'secrets were required' in low or 'wrong' in low or 'invalid' in low:
                message = '密码可能不对（认证失败）'
            elif 'no suitable' in low or 'not found' in low:
                message = '没找到这个网络（信号弱或名字不对）'
            elif 'timeout' in low:
                message = '连接超时（信号弱？）'
            else:
                message = ('连接失败：' + out.strip().replace('\n', ' ')[:140])
            if created:
                run(['nmcli', 'con', 'delete', name], 15)
            elif old_psk:
                run(['nmcli', 'con', 'mod', name, 'wifi-sec.psk', old_psk], 15)
    # 先清掉 attempting 再重开热点：start_ap() 遇到 attempting 会直接返回
    with _lock:
        _state['attempting'] = False
    if not ok:
        time.sleep(1)
        start_ap()
    with _lock:
        _state['last'] = {'ssid': ssid,
                          'result': 'ok' if ok else 'fail',
                          'at': time.time(),
                          'message': '已连接，热点即将关闭' if ok else message}
    log('连接 %s -> %s %s' % (ssid, 'OK' if ok else '失败', '' if ok else message))


PAGE = '''<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>小车配网</title>
<style>
:root{--bg:#0f1115;--card:#191c23;--line:#2a2f3a;--fg:#e8ecf4;--dim:#8b93a7;--acc:#4c8dff;--ok:#38c172;--bad:#e35050}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--fg);font:16px/1.5 -apple-system,"PingFang SC","Microsoft YaHei",sans-serif;padding:18px}
h1{font-size:20px;margin:0 0 4px}
p.sub{color:var(--dim);font-size:13px;margin:0 0 18px}
.card{background:var(--card);border:1px solid var(--line);border-radius:14px;padding:14px;margin-bottom:14px}
.net{display:flex;justify-content:space-between;align-items:center;padding:12px;border-radius:10px;border:1px solid transparent;cursor:pointer}
.net:active{background:#20242d}
.net.sel{border-color:var(--acc);background:#1b2436}
.net b{font-weight:600;word-break:break-all}
.net span{color:var(--dim);font-size:12px;white-space:nowrap;margin-left:10px}
label{display:block;font-size:13px;color:var(--dim);margin:12px 0 6px}
input{width:100%;padding:13px;border-radius:10px;border:1px solid var(--line);background:#12151b;color:var(--fg);font-size:16px}
button{width:100%;padding:14px;border-radius:11px;border:0;background:var(--acc);color:#fff;font-size:16px;font-weight:600;margin-top:16px}
button:disabled{opacity:.45}
.msg{margin-top:12px;font-size:14px;line-height:1.6}
.ok{color:var(--ok)}.bad{color:var(--bad)}.dim{color:var(--dim)}
</style></head><body>
<h1>小车配网</h1>
<p class="sub">选一个 WiFi，输密码就行。配好后热点会自动关闭，手机会掉线 —— 那是成功。</p>

<div class="card">
  <div style="display:flex;justify-content:space-between;align-items:center;margin-bottom:8px">
    <span class="dim" style="font-size:12px" id="scanat">扫描中…</span>
    <button id="rescan" style="width:auto;margin:0;padding:8px 14px;font-size:13px">重新扫描</button>
  </div>
  <div id="list"><div class="dim">正在读取可用的 WiFi…</div></div>
</div>

<div class="card">
  <label>WiFi 名称（列表里没有就手填）</label>
  <input id="ssid" placeholder="例如 Factory-5G" autocomplete="off">
  <label>密码</label>
  <input id="psk" type="password" placeholder="开放网络留空" autocomplete="off">
  <label>管理 PIN</label>
  <input id="pin" inputmode="numeric" placeholder="6 位数字" autocomplete="off">
  <button id="go">连接</button>
  <div class="msg" id="msg"></div>
</div>

<script>
var chosen = null;
function el(id){return document.getElementById(id);}
function esc(s){return String(s).replace(/[&<>"]/g,function(c){return {'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;'}[c];});}
function bars(n){var full=Math.max(1,Math.min(4,Math.round(n/25)));return '▮'.repeat(full)+'▯'.repeat(4-full);}
function age(){var t=Math.floor(Date.now()/1000);return t;}
function load(){
  fetch('/api/networks').then(function(r){return r.json();}).then(function(d){
    var box=el('list'); box.innerHTML='';
    if(!d.networks.length){box.innerHTML='<div class="dim">没扫到网络（热点模式扫描受限，可以手填名称）</div>';return;}
    if(d.scan_at){var s=Math.max(0,Math.floor(Date.now()/1000)-d.scan_at);
      el('scanat').textContent = s<90 ? ('扫描于 '+(s<10?'刚刚':s+' 秒前')) : ('扫描于 '+Math.floor(s/60)+' 分钟前（可能已过期）');}
    else {el('scanat').textContent='实时扫描';}
    d.networks.forEach(function(n){
      var div=document.createElement('div'); div.className='net';
      div.innerHTML='<b>'+esc(n.ssid)+'</b><span>'+bars(n.signal)+' '+esc(n.security)+'</span>';
      div.onclick=function(){
        chosen=n.ssid; el('ssid').value=n.ssid;
        [].forEach.call(document.querySelectorAll('.net'),function(e){e.classList.remove('sel');});
        div.classList.add('sel');
      };
      box.appendChild(div);
    });
  }).catch(function(){el('list').innerHTML='<div class="bad">读取失败，请刷新</div>';});
}
el('rescan').onclick=function(){
  var pin=el('pin').value.trim();
  if(!pin){el('msg').className='msg bad';el('msg').textContent='先在上面填 PIN，再点重新扫描';return;}
  el('rescan').disabled=true;
  el('msg').className='msg dim';
  el('msg').textContent='正在重新扫描，热点会断开约 10 秒，之后页面会自动刷新…';
  fetch('/api/rescan',{method:'POST',headers:{'Content-Type':'application/json'},
    body:JSON.stringify({pin:pin})}).then(function(r){return r.json();}).then(function(d){
      if(!d.ok){el('msg').className='msg bad';el('msg').textContent=d.error||'失败';el('rescan').disabled=false;return;}
      setTimeout(function(){location.reload();},13000);
    }).catch(function(){setTimeout(function(){location.reload();},13000);});
};
el('go').onclick=function(){
  var ssid=el('ssid').value.trim(), psk=el('psk').value, pin=el('pin').value.trim();
  if(!ssid){el('msg').className='msg bad';el('msg').textContent='先选或填一个 WiFi 名称';return;}
  el('go').disabled=true;
  el('msg').className='msg dim';el('msg').textContent='正在连接…如果 30 秒内手机掉线，说明成功了。';
  fetch('/api/connect',{method:'POST',headers:{'Content-Type':'application/json'},
    body:JSON.stringify({ssid:ssid,psk:psk,pin:pin})}).then(function(r){return r.json();}).then(function(d){
      if(!d.ok){el('msg').className='msg bad';el('msg').textContent=d.error||'提交失败';el('go').disabled=false;return;}
      var t=setInterval(function(){
        fetch('/api/status').then(function(r){return r.json();}).then(function(s){
          if(s.last && s.last.result==='fail'){clearInterval(t);el('msg').className='msg bad';
            el('msg').textContent='失败：'+s.last.message;el('go').disabled=false;}
          if(s.last && s.last.result==='ok'){clearInterval(t);el('msg').className='msg ok';
            el('msg').textContent='已连接，热点已关闭';}
        }).catch(function(){clearInterval(t);});
      },2000);
    }).catch(function(){el('msg').className='msg dim';el('msg').textContent='手机会掉线，这通常说明连上了。';});
};
load();
</script></body></html>'''


class Handler(BaseHTTPRequestHandler):
    server_version = 'wheeltec-wifi-setup/1'

    def log_message(self, fmt, *args):
        pass

    def _allowed(self):
        ip = self.client_address[0]
        return ip.startswith(AP_SUBNET) or ip in ('127.0.0.1', '::1')

    def _send(self, status, body, ctype='application/json; charset=utf-8'):
        raw = body.encode('utf-8') if isinstance(body, str) else body
        self.send_response(status)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(raw)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        try:
            self.wfile.write(raw)
        except Exception:
            pass

    def do_GET(self):
        if not self._allowed():
            self._send(403, json.dumps({'ok': False, 'error': '仅热点网段可访问'}))
            return
        if self.path in ('/', '/index.html', '/setup'):
            self._send(200, PAGE, 'text/html; charset=utf-8')
        elif self.path == '/api/networks':
            data = load_scan()
            with _lock:
                ap = _state['ap']
            self._send(200, json.dumps({'ok': True, 'networks': data['networks'],
                                        'scan_at': data.get('at', 0), 'ap': ap},
                                       ensure_ascii=False))
        elif self.path == '/api/status':
            with _lock:
                payload = {'ok': True, 'ap': _state['ap'], 'attempting': _state['attempting'],
                           'rescanning': _state['rescanning'], 'last': _state['last']}
            self._send(200, json.dumps(payload, ensure_ascii=False))
        else:
            self._send(404, json.dumps({'ok': False, 'error': 'not found'}))

    def do_POST(self):
        if not self._allowed():
            self._send(403, json.dumps({'ok': False, 'error': '仅热点网段可访问'}))
            return
        if self.path not in ('/api/connect', '/api/rescan'):
            self._send(404, json.dumps({'ok': False, 'error': 'not found'}))
            return
        try:
            length = int(self.headers.get('Content-Length') or 0)
            payload = json.loads(self.rfile.read(length) or b'{}')
        except Exception:
            self._send(400, json.dumps({'ok': False, 'error': '请求格式不对'}))
            return
        ip = self.client_address[0]
        now = time.time()
        fails = [t for t in _pin_failures.get(ip, []) if now - t < 600]
        if len(fails) >= 5:
            self._send(429, json.dumps({'ok': False, 'error': '尝试次数过多，等 10 分钟'}))
            return
        pin = str(payload.get('pin') or '').strip()
        if pin != read_file(PIN_FILE):
            fails.append(now)
            _pin_failures[ip] = fails
            self._send(403, json.dumps({'ok': False, 'error': 'PIN 不对'}))
            return
        if self.path == '/api/rescan':
            with _lock:
                busy = _state['attempting'] or _state['rescanning']
            if busy:
                self._send(409, json.dumps({'ok': False, 'error': '正在忙，请稍等'}))
                return
            threading.Thread(target=rescan_worker, daemon=True).start()
            self._send(200, json.dumps({'ok': True, 'message': '开始重新扫描，约 10 秒'},
                                       ensure_ascii=False))
            return
        ssid = str(payload.get('ssid') or '').strip()
        psk = str(payload.get('psk') or '')
        if not ssid or len(ssid) > 32:
            self._send(400, json.dumps({'ok': False, 'error': 'WiFi 名称不对'}))
            return
        try:
            priority = int(payload.get('priority') or 100)
        except (TypeError, ValueError):
            priority = 100
        with _lock:
            if _state['attempting']:
                self._send(409, json.dumps({'ok': False, 'error': '正在连接，请稍等'}))
                return
        threading.Thread(target=connect_worker, args=(ssid, psk, priority), daemon=True).start()
        self._send(200, json.dumps({'ok': True}, ensure_ascii=False))


def watchdog():
    disconnected_since = None
    while True:
        try:
            with _lock:
                attempting = _state['attempting']
            if wifi_up():
                disconnected_since = None
                if ap_active():
                    stop_ap()
            elif not attempting:
                if disconnected_since is None:
                    disconnected_since = time.time()
                elif (time.time() - disconnected_since >= NO_NETWORK_GRACE
                      and not ap_active()):
                    start_ap()
            with _lock:
                _state['ap'] = ap_active()
        except Exception:
            pass
        time.sleep(LOOP_INTERVAL)


def main():
    os.makedirs(RUN_DIR, exist_ok=True)
    os.makedirs('/var/lib/wheeltec-wifi', exist_ok=True)
    # 开机先在 STA 模式下扫一份：AP 模式里扫描不可靠，会漏掉大半网络
    threading.Thread(target=snapshot_scan, daemon=True).start()
    threading.Thread(target=watchdog, daemon=True).start()
    server = ThreadingHTTPServer(('0.0.0.0', PORT), Handler)
    server.daemon_threads = True
    server.serve_forever()


if __name__ == '__main__':
    main()