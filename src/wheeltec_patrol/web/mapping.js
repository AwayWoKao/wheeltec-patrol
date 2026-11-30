(() => {
  'use strict';
  const $ = (s) => document.querySelector(s);
  let token = sessionStorage.getItem('patrol-token') || '';
  const state = { meta: null, image: null, pose: null, mode: null };

  function showLogin() { $('#login').classList.remove('hidden'); $('#tokenInput').focus(); }
  $('#tokenSave').onclick = () => {
    const value = $('#tokenInput').value.trim();
    if (!value) return;
    token = value;
    sessionStorage.setItem('patrol-token', token);
    $('#login').classList.add('hidden');
    refreshAll();
  };

  async function request(path, options = {}) {
    if (!token) { showLogin(); throw new Error('需要令牌'); }
    const headers = new Headers(options.headers || {});
    headers.set('Authorization', 'Bearer ' + token);
    const response = await fetch(path, {...options, headers});
    if (response.status === 401) { token = ''; sessionStorage.removeItem('patrol-token'); showLogin(); throw new Error('令牌无效'); }
    return response;
  }
  async function api(path, options = {}) {
    const response = await request(path, {...options, headers: {'Content-Type': 'application/json'}});
    const payload = await response.json();
    if (!response.ok || payload.ok === false) throw new Error(payload.error || '请求失败');
    return payload;
  }

  function fitCanvas() {
    if (!state.meta) return;
    const view = document.querySelector('.view');
    const scale = Math.min((view.clientWidth - 36) / state.meta.width,
                           (view.clientHeight - 36) / state.meta.height);
    $('#liveCanvas').style.width = Math.round(state.meta.width * scale) + 'px';
    $('#liveCanvas').style.height = Math.round(state.meta.height * scale) + 'px';
  }

  function draw() {
    const canvas = $('#liveCanvas');
    if (state.meta && (canvas.width !== state.meta.width || canvas.height !== state.meta.height)) {
      canvas.width = state.meta.width;
      canvas.height = state.meta.height;
      fitCanvas();
    }
    if (!state.image || !state.meta) return;
    const ctx = canvas.getContext('2d');
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    ctx.drawImage(state.image, 0, 0);
    const pose = state.meta && state.meta.pose ? state.meta.pose : null;
    if (pose) {
      const {origin, resolution, height} = state.meta;
      const x = (pose.x - origin[0]) / resolution;
      const y = height - (pose.y - origin[1]) / resolution;
      ctx.save();
      ctx.translate(x, y);
      ctx.rotate(-pose.yaw);
      ctx.beginPath();
      ctx.moveTo(16, 0); ctx.lineTo(-10, -9); ctx.lineTo(-6, 0); ctx.lineTo(-10, 9);
      ctx.closePath();
      ctx.fillStyle = '#39a9ff'; ctx.fill();
      ctx.strokeStyle = '#07233a'; ctx.lineWidth = 2; ctx.stroke();
      ctx.restore();
    }
  }

  async function loadLive() {
    try {
      const payload = await api('/api/map/live.json');
      state.meta = payload.meta;
      const image = await request('/api/map/live.png');
      state.image = await createImageBitmap(await image.blob());
      $('#hint').classList.add('hidden');
      $('#mapSize').textContent = state.meta.width + 'x' + state.meta.height;
      $('#freeRatio').textContent = Math.round(state.meta.free_ratio * 100) + '%';
      $('#poseText').textContent = state.meta.pose
        ? state.meta.pose.x.toFixed(2) + ', ' + state.meta.pose.y.toFixed(2)
        : '--';
      draw();
    } catch (error) {
      if (!token) return;
      $('#hint').classList.remove('hidden');
      $('#statusText').textContent = error.message;
    }
  }

  async function loadStack() {
    try {
      const payload = await api('/api/stack');
      const mode = payload.stack.mode;
      state.mode = mode;
      const mapping = mode === 'mapping';
      $('#modeDot').className = 'dot' + (mapping ? '' : ' idle');
      $('#modeText').textContent = mapping ? '建图中' : '未在建图';
      if (!mapping) $('#statusText').textContent = '建图已停止，可返回管理';
      $('#modeText').classList.toggle('idle', !mapping);
    } catch (_) {}
  }

  async function loadPose() {
    return;
    try {
      const payload = await api('/api/state');
      if (payload.state.robot_pose) state.pose = payload.state.robot_pose;
      draw();
    } catch (_) {}
  }

  function today() {
    const d = new Date();
    const p = (n) => String(n).padStart(2, '0');
    return '' + d.getFullYear() + p(d.getMonth() + 1) + p(d.getDate());
  }

  function updateName() {
    const prefix = $('#namePrefix').value.trim();
    $('#fullName').textContent = prefix ? prefix + '_' + today() : '--';
  }

  $('#saveBtn').onclick = () => { $('#saveBar').classList.remove('hidden'); updateName(); };
  $('#cancelSave').onclick = () => $('#saveBar').classList.add('hidden');
  $('#namePrefix').addEventListener('input', updateName);
  $('#confirmSave').onclick = async () => {
    const prefix = $('#namePrefix').value.trim();
    if (!prefix) return;
    try {
      const payload = await api('/api/stack/save-map', {
        method: 'POST',
        body: JSON.stringify({name: prefix + '_' + today(), overwrite: $('#overwrite').checked}),
      });
      $('#statusText').textContent = '已保存 ' + payload.size;
      $('#saveBar').classList.add('hidden');
    } catch (error) {
      $('#statusText').textContent = error.message;
    }
  };
  $('#stopBtn').onclick = async () => {
    try {
      await api('/api/stack/stop', {method: 'POST', body: '{}'});
      $('#statusText').textContent = '已停止建图';
      loadStack();
    } catch (error) {
      $('#statusText').textContent = error.message;
    }
  };

  // ---- 键盘遥控（建图模式） ----
  const pressed = new Set();
  const KEYS = {
    'u': [1, 1], 'i': [1, 0], 'o': [1, -1],
    'j': [0, 1], 'k': [0, 0], 'l': [0, -1],
    'm': [-1, 1], ',': [-1, 0], '.': [-1, -1],
    'w': [1, 0], 'arrowup': [1, 0],
    's': [-1, 0], 'arrowdown': [-1, 0],
    'a': [0, 1], 'arrowleft': [0, 1],
    'd': [0, -1], 'arrowright': [0, -1],
  };
  let teleopTimer = null;

  function commandFromKeys() {
    let forward = 0;
    let turn = 0;
    pressed.forEach((key) => {
      const value = KEYS[key];
      if (value) { forward += value[0]; turn += value[1]; }
    });
    return {
      vx: forward > 0 ? 0.20 : (forward < 0 ? -0.15 : 0),
      wz: Math.max(-0.8, Math.min(0.8, turn * 0.8)),
    };
  }

  async function sendTeleop(command) {
    if (state.mode !== "mapping") return;
    try {
      await api("/api/mapping/teleop", {method: "POST", body: JSON.stringify(command)});
    } catch (error) {
      $("#statusText").textContent = error.message;
      pressed.clear();
    }
  }

  function stopTeleop() {
    pressed.clear();
    if (teleopTimer) { clearInterval(teleopTimer); teleopTimer = null; }
    sendTeleop({vx: 0, wz: 0});
  }

  document.addEventListener("keydown", (event) => {
    const key = event.key.toLowerCase();
    if (!KEYS[key]) return;
    event.preventDefault();
    pressed.add(key);
    if (!teleopTimer) {
      teleopTimer = setInterval(() => sendTeleop(commandFromKeys()), 120);
      sendTeleop(commandFromKeys());
    }
  });
  document.addEventListener("keyup", (event) => {
    const key = event.key.toLowerCase();
    if (!KEYS[key]) return;
    pressed.delete(key);
    if (!pressed.size) stopTeleop();
  });
  window.addEventListener("blur", stopTeleop);
  function refreshAll() { loadStack(); loadLive(); loadPose(); }
  window.addEventListener('resize', fitCanvas);
  setInterval(loadLive, 1000);
  setInterval(loadStack, 2000);
  setInterval(loadPose, 1000);
  refreshAll();
})();