(() => {
  'use strict';
  const $ = (selector) => document.querySelector(selector);
  const canvas = $('#panelMap');
  const context = canvas.getContext('2d');
  const MOVES = {
    fwd: {vx: 0.18, wz: 0}, back: {vx: -0.15, wz: 0},
    left: {vx: 0, wz: 0.9}, right: {vx: 0, wz: -0.9},
    fl: {vx: 0.15, wz: 0.8}, fr: {vx: 0.15, wz: -0.8},
    bl: {vx: -0.12, wz: 0.8}, br: {vx: -0.12, wz: -0.8},
    stop: {vx: 0, wz: 0},
  };
  const state = {
    token: localStorage.getItem('panel-token') || '',
    panel: null,
    mapId: null,
    mapImage: null,
    transform: null,
    baseMeta: null,
    rotate: false,
    manual: null,
    manualTimer: null,
    loading: false,
    pollTimer: null,
    generation: 0,
  };

  async function request(path, options = {}) {
    const headers = new Headers(options.headers || {});
    const usedToken = state.token;
    if (usedToken) headers.set('Authorization', 'Bearer ' + usedToken);
    if (options.body) headers.set('Content-Type', 'application/json');
    const response = await fetch(path, {...options, headers});
    if (response.status === 401) {
      if (state.token === usedToken) {
        state.token = '';
        localStorage.removeItem('panel-token');
        showLogin();
      }
      throw new Error('需要登录');
    }
    return response;
  }

  async function post(path, body) {
    const response = await request(path, {method: 'POST', body: JSON.stringify(body || {})});
    const payload = await response.json();
    if (!response.ok || payload.ok === false) throw new Error(payload.error || '请求失败');
    return payload;
  }

  async function loadMap(mapId) {
    const display = await request('/api/maps/' + encodeURIComponent(mapId) + '/display');
    if (!display.ok) throw new Error('地图读取失败');
    state.mapImage = await createImageBitmap(await display.blob());
    const transform = await request('/api/maps/' + encodeURIComponent(mapId) + '/display-transform');
    const meta = await transform.json();
    state.transform = meta.transform;
    state.baseMeta = meta.transform;
    $('#mapHint').classList.add('hidden');
    state.mapId = mapId;
    layoutMap();
  }

  function layoutMap() {
    if (!state.mapImage || !state.baseMeta) return;
    const wrap = document.querySelector(".map-wrap");
    const availableWidth = Math.max(wrap.clientWidth - 24, 40);
    const availableHeight = Math.max(wrap.clientHeight - 24, 40);
    const base = state.baseMeta;
    const portrait = availableHeight > availableWidth * 1.15;
    state.rotate = portrait && base.width > base.height;
    const width = state.rotate ? base.height : base.width;
    const height = state.rotate ? base.width : base.height;
    if (canvas.width !== width || canvas.height !== height) {
      canvas.width = width;
      canvas.height = height;
    }
    const scale = Math.min(availableWidth / width, availableHeight / height);
    canvas.style.width = Math.round(width * scale) + "px";
    canvas.style.height = Math.round(height * scale) + "px";
    draw();
  }

  function drawMapImage() {
    context.clearRect(0, 0, canvas.width, canvas.height);
    const base = state.baseMeta;
    if (!base || !state.mapImage) return;
    if (state.rotate) {
      context.save();
      context.translate(canvas.width, 0);
      context.rotate(Math.PI / 2);
      context.drawImage(state.mapImage, 0, 0, base.width, base.height);
      context.restore();
    } else {
      context.drawImage(state.mapImage, 0, 0, base.width, base.height);
    }
  }

  function worldToDisplay(x, y) {
    const map = state.panel.map;
    const matrix = state.transform.matrix;
    const column = (x - map.origin[0]) / map.resolution;
    const row = map.height - (y - map.origin[1]) / map.resolution;
    const baseX = matrix[0][0] * column + matrix[0][1] * row + matrix[0][2];
    const baseY = matrix[1][0] * column + matrix[1][1] * row + matrix[1][2];
    if (state.rotate) {
      return {x: state.baseMeta.height - baseY, y: baseX};
    }
    return {x: baseX, y: baseY};
  }

  function draw() {
    if (!state.mapImage || !state.transform) return;
    drawMapImage();
    const panel = state.panel;
    if (panel && panel.target && panel.target.x !== undefined) {
      const target = worldToDisplay(panel.target.x, panel.target.y);
      context.beginPath();
      context.arc(target.x, target.y, 13, 0, Math.PI * 2);
      context.strokeStyle = '#ffb020';
      context.lineWidth = 5;
      context.stroke();
      context.fillStyle = 'rgba(255,176,32,.25)';
      context.fill();
    }
    if (panel && panel.pose) {
      const pose = worldToDisplay(panel.pose.x, panel.pose.y);
      const ahead = worldToDisplay(
        panel.pose.x + Math.cos(panel.pose.yaw) * 0.3,
        panel.pose.y + Math.sin(panel.pose.yaw) * 0.3);
      const angle = Math.atan2(-(ahead.y - pose.y), ahead.x - pose.x);
      context.save();
      context.translate(pose.x, pose.y);
      context.rotate(-angle);
      context.beginPath();
      context.moveTo(18, 0);
      context.lineTo(-12, -11);
      context.lineTo(-7, 0);
      context.lineTo(-12, 11);
      context.closePath();
      context.fillStyle = '#39a9ff';
      context.fill();
      context.strokeStyle = '#07233a';
      context.lineWidth = 2;
      context.stroke();
      context.restore();
    }
  }

  function render(panel) {
    state.panel = panel;
    const target = panel.target;
    $('#targetName').textContent = target ? target.name : '空闲';
    if (target) {
      $('#targetDetail').textContent = panel.mission && panel.mission.name
        ? panel.mission.name + ' · ' + target.index + '/' + target.total
        : '前往目标点';
    } else {
      $('#targetDetail').textContent = panel.status === 'idle' || !panel.mission ? '等待工位请求' : '任务进行中';
    }
    $('#detourBtn').disabled = !panel.unload_configured || panel.awaiting_complete || panel.pickup_qr_holding;
    $('#startBtn').disabled = !panel.start_configured || panel.pickup_qr_holding;
    $('#manualHint').textContent = panel.paused
      ? (panel.manual_allowed
        ? '已暂停：可按住方向键微调，点中间 ▶ 继续'
        : '已暂停：点中间的 ▶ 继续')
      : (panel.manual_allowed
        ? '无任务时可手动移动（按住方向键）'
        : '任务进行中：中间红键＝软件暂停，方向键已锁定');
    document.querySelectorAll('.pad button').forEach((button) => {
      if (button.dataset.move === 'stop') {
        button.disabled = false;
        const paused = Boolean(panel.paused && panel.can_pause);
        button.classList.toggle('paused', paused);
        button.textContent = paused ? '▶' : '■';
        return;
      }
      button.disabled = !panel.manual_allowed;
    });
    $('#completeLayer').classList.toggle('hidden', !panel.awaiting_complete);
    if (panel.awaiting_complete) {
      $('#arrivedName').textContent = target ? target.name : '目标点';
    }
    const qr = panel.pickup_qr;
    const qrLayer = $('#pickupQrLayer');
    $('#pickupQrWrongBadge').hidden = qr?.state !== 'mismatch';
    qrLayer.classList.toggle('hidden', !qr);
    if (qr) {
      const titles = {
        scanning: '等待扫描二维码',
        mismatch: '错码，请重新扫码',
        camera_error: '摄像头暂不可用',
        matched: '物资核验通过',
      };
      qrLayer.dataset.state = qr.state;
      $('#pickupQrTitle').textContent = titles[qr.state] || titles.scanning;
      $('#pickupQrDetail').textContent = qr.state === 'mismatch' && qr.received
        ? '预期 ' + qr.expected + ' · 读到 ' + qr.received
        : '停车点 ' + qr.expected;
    }
    const pose = panel.pose;
    $('#poseText').textContent = pose
      ? pose.x.toFixed(2) + ', ' + pose.y.toFixed(2) + ' · ' + Math.round(pose.yaw * 180 / Math.PI) + '°'
      : '定位 --';
    $('#statusText').textContent = panel.message || panel.status || '--';
    $('#mapName').textContent = panel.map && panel.map.id ? panel.map.id : '地图';
    if (panel.map && panel.map.id && panel.map.id !== state.mapId) {
      loadMap(panel.map.id).catch(() => {});
    }
    draw();
  }

  function showLogin() {
    $('#loginLayer').classList.remove('hidden');
    // 触摸屏不自动聚焦，避免安卓一进页面就弹键盘
  }

  async function loginPanel() {
    const password = $('#panelPasswordInput').value.trim();
    if (!password) return;
    try {
      const response = await fetch('/api/panel/login', {
        method: 'POST',
        headers: {'Content-Type': 'application/json'},
        body: JSON.stringify({password}),
      });
      const payload = await response.json();
      if (!response.ok || !payload.token) throw new Error(payload.error || '密码错误');
      state.token = payload.token;
      localStorage.setItem('panel-token', state.token);
      $('#loginError').textContent = '';
      $('#loginLayer').classList.add('hidden');
      state.generation += 1;
      if (state.pollTimer) clearTimeout(state.pollTimer);
      state.pollTimer = null;
      state.loading = false;
      poll();
    } catch (error) {
      $('#loginError').textContent = error.message;
    }
  }

  async function poll() {
    if (state.loading) return;
    const gen = state.generation;
    state.loading = true;
    try {
      const response = await request('/api/panel/state');
      const payload = await response.json();
      if (!payload.ok) throw new Error(payload.error || '状态读取失败');
      render(payload.state);
      $('#loginLayer').classList.add('hidden');
    } catch (error) {
      $('#statusText').textContent = '连接失败：' + error.message;
    } finally {
      state.loading = false;
      if (gen === state.generation) {
        state.pollTimer = setTimeout(poll, 500);
      }
    }
  }

  function stopManual() {
    if (state.manualTimer) {
      clearInterval(state.manualTimer);
      state.manualTimer = null;
    }
    if (state.manual !== null) {
      state.manual = null;
      post('/api/panel/manual', {vx: 0, wz: 0}).catch(() => {});
    }
  }

  document.querySelectorAll('.pad button').forEach((button) => {
    button.addEventListener('pointerdown', (event) => {
      event.preventDefault();
      if (button.dataset.move === 'stop') return;  // 中间键单独走点击事件
      if (!state.panel || !state.panel.manual_allowed) return;
      const move = MOVES[button.dataset.move] || MOVES.stop;
      if (button.dataset.move === 'stop') {
        stopManual();
        return;
      }
      const send = () => post('/api/panel/manual', move).catch((error) => {
        $('#statusText').textContent = error.message;
        stopManual();
      });
      send();
      state.manual = button.dataset.move;
      if (state.manualTimer) clearInterval(state.manualTimer);
      state.manualTimer = setInterval(send, 300);
      button.setPointerCapture(event.pointerId);
    });
    const release = () => { if (state.manual !== null) stopManual(); };
    button.addEventListener('pointerup', release);
    button.addEventListener('pointercancel', release);
    button.addEventListener('pointerleave', release);
  });

  const stopButton = document.querySelector('.pad button[data-move="stop"]');
  if (stopButton) {
    stopButton.addEventListener('click', async () => {
      const panel = state.panel;
      if (!panel) return;
      if (panel.can_pause) {
        stopButton.disabled = true;
        try {
          const payload = await post('/api/panel/pause');
          render(payload.state);
        } catch (error) {
          $('#statusText').textContent = error.message;
        } finally {
          stopButton.disabled = false;
        }
        return;
      }
      post('/api/panel/manual', {vx: 0, wz: 0}).catch(() => {});
    });
  }

  $('#detourBtn').onclick = async () => {
    $('#detourBtn').disabled = true;
    try {
      const payload = await post('/api/panel/detour-unload');
      render(payload.state);
      $('#loginLayer').classList.add('hidden');
    } catch (error) {
      $('#statusText').textContent = error.message;
    } finally {
      setTimeout(() => { if (state.panel) render(state.panel); }, 600);
    }
  };

  $('#completeBtn').onclick = async () => {
    $('#completeBtn').disabled = true;
    try {
      const payload = await post('/api/panel/complete');
      render(payload.state);
      $('#loginLayer').classList.add('hidden');
    } catch (error) {
      $('#statusText').textContent = error.message;
    } finally {
      $('#completeBtn').disabled = false;
    }
  };

  $('#panelLoginBtn').onclick = loginPanel;
  $('#panelPasswordInput').addEventListener('keydown', (event) => {
    if (event.key === 'Enter') loginPanel();
  });
  $('#logoutBtn').onclick = () => {
    state.token = '';
    localStorage.removeItem('panel-token');
    showLogin();
  };
  $('#startBtn').onclick = async () => {
    $('#startBtn').disabled = true;
    try {
      const payload = await post('/api/panel/goto-start');
      render(payload.state);
      $('#loginLayer').classList.add('hidden');
    } catch (error) {
      $('#statusText').textContent = error.message;
    }
  };

  window.addEventListener('resize', layoutMap);
  window.addEventListener('orientationchange', () => setTimeout(layoutMap, 120));
  poll();
})();
