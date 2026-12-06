(() => {
  'use strict';

  const $ = (selector) => document.querySelector(selector);
  const canvas = $('#mapCanvas');
  const context = canvas.getContext('2d');
  const MAP_MODE_WAYPOINT = 'waypoint';
  const MAP_MODE_INITIAL_POSE = 'initial_pose';
  const state = {
    maps: [],
    map: null,
    // 导航栈环境文件里的 ACTIVE_MAP：栈实际加载的地图。
    // 与 state.map.id（画布/下拉框选中的地图）不一致时要提醒操作员。
    activeMap: null,
    mapPixels: null,
    points: [],
    selectedId: null,
    draggingId: null,
    robotPose: null,
    savedMissions: [],
    serverState: null,
    transport: 'http',
    mapMode: MAP_MODE_WAYPOINT,
    initPose: null,
    initPoseDragging: false,
    dirty: false,
    special: {},
    displayImage: null,
    displayTransform: null,
    showDisplay: true,
  };
  const statusLabels = {
    idle: '空闲', running: '准备中', navigating: '导航中', waiting: '停留中', holding: '到站保持',
    paused: '已暂停', pausing: '暂停中', cancelling: '取消中', cancelled: '已取消',
    completed: '已完成', error: '异常',
  };
  let toastTimer;

  function toast(message, error = false) {
    const node = $('#toast');
    node.textContent = message;
    node.className = error ? 'show error' : 'show';
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => { node.className = ''; }, 2800);
  }

  // 自定义弹窗（符合整体深色风格），返回用户选择的 action.value
  function showModal({title, message, actions}) {
    return new Promise((resolve) => {
      const overlay = $('#modalOverlay');
      $('#modalTitle').textContent = title;
      $('#modalMessage').textContent = message;
      const container = $('#modalActions');
      container.replaceChildren();
      actions.forEach((action) => {
        const button = document.createElement('button');
        button.textContent = action.label;
        button.className = action.style || 'secondary-button';
        button.addEventListener('click', () => {
          overlay.classList.add('hidden');
          resolve(action.value);
        });
        container.appendChild(button);
      });
      overlay.classList.remove('hidden');
    });
  }

  // 停车点被修改后置脏标记：开始巡逻/载入路线时据此提示保存
  function markDirty() {
    state.dirty = true;
  }

  let authToken = sessionStorage.getItem('patrol-token') || '';

  async function authorizedFetch(path, options = {}) {
    const headers = new Headers(options.headers || {});
    if (authToken) headers.set('Authorization', `Bearer ${authToken}`);
    const response = await fetch(path, {...options, headers});
    if (response.status !== 401) return response;
    throw new Error(authToken ? '控制令牌无效' : '请输入控制令牌');
  }

  function connectHttp() {
    const token = $('#authToken').value.trim();
    if (!token) {
      sessionStorage.removeItem('patrol-token');
      authToken = '';
      toast('请输入控制令牌', true);
      return;
    }
    authToken = token;
    sessionStorage.setItem('patrol-token', authToken);
    window.location.reload();
  }

  async function api(path, options = {}) {
    const headers = {'Content-Type': 'application/json', ...(options.headers || {})};
    const response = await authorizedFetch(path, {...options, headers});
    const payload = await response.json();
    if (!response.ok || payload.ok === false) throw new Error(payload.error || `HTTP ${response.status}`);
    return payload;
  }

  function parsePgm(buffer) {
    const bytes = new Uint8Array(buffer);
    let cursor = 0;
    const token = () => {
      while (cursor < bytes.length) {
        if (bytes[cursor] === 35) while (cursor < bytes.length && bytes[cursor] !== 10) cursor += 1;
        if (bytes[cursor] > 32) break;
        cursor += 1;
      }
      const start = cursor;
      while (cursor < bytes.length && bytes[cursor] > 32) cursor += 1;
      return new TextDecoder('ascii').decode(bytes.slice(start, cursor));
    };
    const magic = token();
    const width = Number(token());
    const height = Number(token());
    const maximum = Number(token());
    while (cursor < bytes.length && bytes[cursor] <= 32) cursor += 1;
    if (!['P2', 'P5'].includes(magic) || !width || !height || !maximum) throw new Error('不支持的 PGM 地图');
    let pixels;
    if (magic === 'P5') {
      if (maximum > 255) throw new Error('暂不支持 16 位 PGM');
      pixels = bytes.slice(cursor, cursor + width * height);
    } else {
      const text = new TextDecoder('ascii').decode(bytes.slice(cursor)).replace(/#[^\r\n]*/g, ' ');
      pixels = Uint8Array.from(text.trim().split(/\s+/).map(Number));
    }
    return {width, height, maximum, pixels};
  }

  function pixelToMap(px, py) {
    const map = state.map;
    const localX = px * map.resolution;
    const localY = (map.height - py) * map.resolution;
    const yaw = map.origin[2];
    return {
      x: map.origin[0] + Math.cos(yaw) * localX - Math.sin(yaw) * localY,
      y: map.origin[1] + Math.sin(yaw) * localX + Math.cos(yaw) * localY,
    };
  }

  function mapToPixel(x, y) {
    const map = state.map;
    const dx = x - map.origin[0];
    const dy = y - map.origin[1];
    const yaw = map.origin[2];
    const localX = Math.cos(yaw) * dx + Math.sin(yaw) * dy;
    const localY = -Math.sin(yaw) * dx + Math.cos(yaw) * dy;
    return {x: localX / map.resolution, y: map.height - localY / map.resolution};
  }

  function activeTransform() {
    return state.showDisplay && state.displayImage && state.displayTransform
      ? state.displayTransform : null;
  }

  function toDisplayPixel(px, py) {
    const transform = activeTransform();
    if (!transform) return {x: px, y: py};
    const m = transform.matrix;
    return {
      x: m[0][0] * px + m[0][1] * py + m[0][2],
      y: m[1][0] * px + m[1][1] * py + m[1][2],
    };
  }

  function toOriginalPixel(px, py) {
    const transform = activeTransform();
    if (!transform) return {x: px, y: py};
    const m = transform.matrix;
    const det = m[0][0] * m[1][1] - m[0][1] * m[1][0];
    const dx = px - m[0][2];
    const dy = py - m[1][2];
    return {
      x: (m[1][1] * dx - m[0][1] * dy) / det,
      y: (-m[1][0] * dx + m[0][0] * dy) / det,
    };
  }

  function mapToDisplay(x, y) {
    const pixel = mapToPixel(x, y);
    return toDisplayPixel(pixel.x, pixel.y);
  }

  function displayHeading(x, y, yaw, meters = 1.0) {
    const base = mapToDisplay(x, y);
    const tip = mapToDisplay(x + Math.cos(yaw) * meters, y + Math.sin(yaw) * meters);
    return Math.atan2(-(tip.y - base.y), tip.x - base.x);
  }

  function eventPixel(event) {
    const rect = canvas.getBoundingClientRect();
    return {
      x: Math.max(0, Math.min(canvas.width, (event.clientX - rect.left) * canvas.width / rect.width)),
      y: Math.max(0, Math.min(canvas.height, (event.clientY - rect.top) * canvas.height / rect.height)),
    };
  }

  function markerAt(pixel) {
    let nearest = null;
    let distance = 14;
    state.points.forEach((point) => {
      const candidate = mapToPixel(point.x, point.y);
      const currentDistance = Math.hypot(candidate.x - pixel.x, candidate.y - pixel.y);
      if (currentDistance < distance) { nearest = point; distance = currentDistance; }
    });
    return nearest;
  }

  function draw() {
    if (!state.mapPixels || !state.map) return;
    if (state.showDisplay && state.displayImage) {
      context.clearRect(0, 0, canvas.width, canvas.height);
      context.drawImage(state.displayImage, 0, 0, canvas.width, canvas.height);
    } else {
    const {width, height, maximum, pixels} = state.mapPixels;
    const image = context.createImageData(width, height);
    for (let i = 0; i < width * height; i += 1) {
      const value = Math.round((pixels[i] || 0) * 255 / maximum);
      const offset = i * 4;
      image.data[offset] = value;
      image.data[offset + 1] = value;
      image.data[offset + 2] = value;
      image.data[offset + 3] = 255;
    }
    context.putImageData(image, 0, 0);
    }
    context.save();
    context.imageSmoothingEnabled = true;
    state.points.forEach((point, index) => drawMarker(point, index));
    drawSpecialMarkers();
    if (state.initPose) drawInitPoseArrow(state.initPose);
    if (state.robotPose) drawRobot(state.robotPose);
    context.restore();
  }

  const SPECIAL_STYLE = {
    start: {color: "#2e9e6b", label: "起"},
    unload: {color: "#e08a2e", label: "卸"},
  };

  function drawSpecialMarkers() {
    Object.keys(SPECIAL_STYLE).forEach((role) => {
      const point = state.special[role];
      if (!point) return;
      const pixel = mapToDisplay(point.x, point.y);
      const style = SPECIAL_STYLE[role];
      context.beginPath();
      context.arc(pixel.x, pixel.y, 10, 0, Math.PI * 2);
      context.fillStyle = style.color;
      context.fill();
      context.lineWidth = 2;
      context.strokeStyle = "#ffffff";
      context.stroke();
      context.fillStyle = "#ffffff";
      context.font = "bold 11px Segoe UI";
      context.textAlign = "center";
      context.textBaseline = "middle";
      context.fillText(style.label, pixel.x, pixel.y + .5);
    });
  }

  async function loadSpecial(mapId) {
    try {
      const response = await authorizedFetch(
        "/api/maps/" + encodeURIComponent(mapId) + "/special-points");
      if (!response.ok) throw new Error("特殊点读取失败");
      const data = await response.json();
      state.special = data.special || {};
    } catch (_) {
      state.special = {};
    }
    updateSpecialUi();
  }

  function updateSpecialUi() {
    const start = state.special.start;
    const unload = state.special.unload;
    const parts = [];
    if (start) parts.push("初始点已设");
    if (unload) parts.push("卸货点已设");
    $("#specialState").textContent = parts.length ? parts.join(" · ") : "未设置";
    $("#gotoStartBtn").disabled = !start;
    $("#gotoUnloadBtn").disabled = !unload;
  }

  async function gotoSpecial(url) {
    try {
      await api(url, {method: "POST", body: "{}"});
      toast("任务已提交");
    } catch (error) {
      toast(error.message || "提交失败", true);
    }
  }

  function drawInitPoseArrow(ip) {
    const pixel = mapToDisplay(ip.x, ip.y);
    const relativeYaw = displayHeading(ip.x, ip.y, ip.yaw);
    context.beginPath();
    context.arc(pixel.x, pixel.y, 10, 0, Math.PI * 2);
    context.fillStyle = 'rgba(57, 169, 255, 0.25)';
    context.fill();
    context.strokeStyle = '#39a9ff';
    context.lineWidth = 2;
    context.stroke();
    context.beginPath();
    context.moveTo(pixel.x, pixel.y);
    context.lineTo(pixel.x + Math.cos(relativeYaw) * 32, pixel.y - Math.sin(relativeYaw) * 32);
    context.strokeStyle = '#39a9ff';
    context.lineWidth = 3;
    context.stroke();
    context.beginPath();
    context.arc(pixel.x, pixel.y, 3, 0, Math.PI * 2);
    context.fillStyle = '#39a9ff';
    context.fill();
  }

  function drawMarker(point, index) {
    const pixel = mapToDisplay(point.x, point.y);
    const selected = point.id === state.selectedId;
    context.beginPath();
    context.arc(pixel.x, pixel.y, selected ? 9 : 8, 0, Math.PI * 2);
    context.fillStyle = selected ? '#f2b84b' : '#24bd79';
    context.fill();
    context.lineWidth = 2;
    context.strokeStyle = '#101513';
    context.stroke();
    const relativeYaw = displayHeading(point.x, point.y, point.yaw);
    context.beginPath();
    context.moveTo(pixel.x, pixel.y);
    context.lineTo(pixel.x + Math.cos(relativeYaw) * 22, pixel.y - Math.sin(relativeYaw) * 22);
    context.strokeStyle = selected ? '#f2b84b' : '#24bd79';
    context.lineWidth = 3;
    context.stroke();
    context.fillStyle = '#07120d';
    context.font = 'bold 9px Segoe UI';
    context.textAlign = 'center';
    context.textBaseline = 'middle';
    context.fillText(String(index + 1), pixel.x, pixel.y + .5);
  }

  function drawRobot(pose) {
    const pixel = mapToDisplay(pose.x, pose.y);
    const relativeYaw = displayHeading(pose.x, pose.y, pose.yaw);
    context.save();
    context.translate(pixel.x, pixel.y);
    context.rotate(-relativeYaw);
    context.beginPath();
    context.moveTo(13, 0);
    context.lineTo(-9, -8);
    context.lineTo(-5, 0);
    context.lineTo(-9, 8);
    context.closePath();
    context.fillStyle = '#39a9ff';
    context.fill();
    context.strokeStyle = '#07233a';
    context.lineWidth = 2;
    context.stroke();
    context.restore();
  }

  function fitCanvasToViewport() {
    const viewport = $("#mapViewport");
    if (!viewport) return;
    const pad = 32;
    const availableWidth = Math.max(viewport.clientWidth - pad, 1);
    const availableHeight = Math.max(viewport.clientHeight - pad, 1);
    if (!canvas.width || !canvas.height) return;
    const scale = Math.min(availableWidth / canvas.width, availableHeight / canvas.height);
    canvas.style.width = `${Math.round(canvas.width * scale)}px`;
    canvas.style.height = `${Math.round(canvas.height * scale)}px`;
  }

  function applyCanvasSize() {
    const transform = activeTransform();
    if (transform) {
      canvas.width = transform.width;
      canvas.height = transform.height;
    } else if (state.mapPixels) {
      canvas.width = state.mapPixels.width;
      canvas.height = state.mapPixels.height;
    }
    fitCanvasToViewport();
  }

  async function loadMap(mapId) {
    const map = state.maps.find((item) => item.id === mapId);
    if (!map) return;
    const response = await authorizedFetch(`/api/maps/${encodeURIComponent(mapId)}/image`);
    if (!response.ok) throw new Error('地图图像读取失败');
    const parsed = parsePgm(await response.arrayBuffer());
    state.map = {...map, width: parsed.width, height: parsed.height};
    state.mapPixels = parsed;
    state.displayImage = null;
    state.displayTransform = null;
    try {
      const display = await authorizedFetch("/api/maps/" + encodeURIComponent(mapId) + "/display");
      if (display.ok) {
        state.displayImage = await createImageBitmap(await display.blob());
      }
      const transform = await authorizedFetch("/api/maps/" + encodeURIComponent(mapId) + "/display-transform");
      if (transform.ok) {
        const data = await transform.json();
        state.displayTransform = data.transform || null;
      }
    } catch (_) {
      state.displayImage = null;
      state.displayTransform = null;
    }
    await loadSpecial(mapId);
    applyCanvasSize();
    $('#mapMeta').textContent = `${canvas.width}×${canvas.height} · ${map.resolution} m/px`;
    $('#mapEmpty').classList.add('hidden');
    draw();
  }

  function addPoint(pixel) {
    const coordinates = pixelToMap(pixel.x, pixel.y);
    const point = {
      id: `point-${Date.now()}-${Math.floor(Math.random() * 1000)}`,
      name: `停车点 ${state.points.length + 1}`,
      label: '',
      x: Number(coordinates.x.toFixed(3)),
      y: Number(coordinates.y.toFixed(3)),
      yaw: 0,
      wait_seconds: 10,
    };
    state.points.push(point);
    selectPoint(point.id);
    renderPointList();
    markDirty();
  }

  function selectPoint(id) {
    state.selectedId = id;
    const point = state.points.find((item) => item.id === id);
    $('#pointEditor').classList.toggle('hidden', !point);
    if (point) {
      $('#pointName').value = point.name;
      $('#pointLabel').value = point.label || '';
      $('#pointX').value = point.x.toFixed(3);
      $('#pointY').value = point.y.toFixed(3);
      const degrees = Math.round(point.yaw * 180 / Math.PI);
      $('#pointYaw').value = degrees;
      $('#yawOutput').textContent = `${degrees}°`;
      $('#pointWait').value = point.wait_seconds;
    }
    renderPointList();
    draw();
  }

  function renderPointList() {
    const list = $('#pointList');
    list.replaceChildren();
    state.points.forEach((point, index) => {
      const row = document.createElement('div');
      row.className = `point-row${point.id === state.selectedId ? ' selected' : ''}`;
      row.innerHTML = `<span class="point-index">${index + 1}</span><div class="point-copy"><strong></strong><span></span></div><button class="reorder" title="上移">↑</button><button class="reorder" title="下移">↓</button>`;
      row.querySelector('strong').textContent = point.name;
      const labelPart = point.label ? `${point.label} · ` : '';
      row.querySelector('.point-copy span').textContent = `${labelPart}${point.x.toFixed(2)}, ${point.y.toFixed(2)} · ${point.wait_seconds}s`;
      row.querySelector('.point-copy').onclick = () => selectPoint(point.id);
      const buttons = row.querySelectorAll('button');
      buttons[0].disabled = index === 0;
      buttons[1].disabled = index === state.points.length - 1;
      buttons[0].onclick = () => movePoint(index, -1);
      buttons[1].onclick = () => movePoint(index, 1);
      list.appendChild(row);
    });
    $('#pointEmpty').classList.toggle('hidden', state.points.length > 0);
    $('#pointCount').textContent = `${state.points.length} 个停车点`;
  }

  function movePoint(index, delta) {
    const target = index + delta;
    if (target < 0 || target >= state.points.length) return;
    [state.points[index], state.points[target]] = [state.points[target], state.points[index]];
    renderPointList();
    draw();
    markDirty();
  }

  function updateSelected(field, value) {
    const point = state.points.find((item) => item.id === state.selectedId);
    if (!point) return;
    point[field] = value;
    renderPointList();
    draw();
    markDirty();
  }

  function missionPayload() {
    if (!state.map) throw new Error('尚未选择地图');
    if (!state.points.length) throw new Error('至少添加一个停车点');
    // 本地先校验坐标是否落在当前地图范围内，避免把服务端的
    // "outside map bounds" 抛给用户（那个提示看不出是哪张地图不匹配）
    const map = state.map;
    const maxX = map.origin[0] + map.width * map.resolution;
    const maxY = map.origin[1] + map.height * map.resolution;
    const outside = state.points.find((point) =>
      point.x < map.origin[0] || point.x >= maxX ||
      point.y < map.origin[1] || point.y >= maxY);
    if (outside) {
      throw new Error('停车点「' + (outside.label || outside.name)
        + '」不在当前地图「' + map.id + '」范围内（x=' + outside.x
        + ', y=' + outside.y + '）。这些坐标可能来自另一张地图，'
        + '请重新选择地图或重新添加停车点。');
    }
    return {
      id: `mission-${Date.now()}`,
      name: $('#routeName').value.trim() || '未命名路线',
      map_id: state.map.id,
      repeat: $('#repeatForever').checked ? -1 : Number($('#repeatCount').value),
      points: state.points.map((point) => ({...point})),
    };
  }

  async function command(name, payload = {}) {
    try {
      await api(`/api/mission/${name}`, {method: 'POST', body: JSON.stringify(payload)});
      await pollState();
    } catch (error) { toast(error.message, true); }
  }

  function renderSavedRoutes() {
    const select = $('#savedRoutes');
    select.replaceChildren(new Option('载入路线...', ''));
    state.savedMissions.forEach((mission, index) => select.add(new Option(mission.name, String(index))));
  }

  async function saveRoute() {
    try {
      const mission = missionPayload();
      const existing = state.savedMissions.findIndex((item) => item.name === mission.name);
      if (existing >= 0) state.savedMissions[existing] = mission;
      else state.savedMissions.push(mission);
      await api('/api/missions', {method: 'PUT', body: JSON.stringify({missions: state.savedMissions})});
      renderSavedRoutes();
      state.dirty = false;
      toast('路线已保存');
    } catch (error) { toast(error.message, true); }
  }

  async function loadSavedRoute(index) {
    const mission = state.savedMissions[Number(index)];
    if (!mission) return;
    $('#routeName').value = mission.name;
    $('#repeatForever').checked = mission.repeat === -1;
    $('#repeatCount').value = mission.repeat === -1 ? 1 : mission.repeat;
    $('#repeatCount').disabled = mission.repeat === -1;
    state.points = mission.points.map((point) => ({...point}));
    $('#mapSelect').value = mission.map_id;
    await loadMap(mission.map_id);
    selectPoint(state.points[0]?.id || null);
    state.dirty = false;
    toast('路线已载入');
  }

  async function pollState() {
    try {
      const payload = await api('/api/state');
      state.serverState = payload.state;
      state.robotPose = payload.state.robot_pose;
      $('#connectionDot').className = 'dot online';
      const nav2Online = payload.state.nav2_available;
      const status = payload.state.status;
      const active = ['running', 'navigating', 'waiting', 'holding', 'pausing', 'cancelling'].includes(status);
      $('#connectionText').textContent = active
        ? (nav2Online ? 'Nav2 在线 · 巡逻中' : '服务在线 · 等待 Nav2')
        : (nav2Online ? 'Nav2 在线' : '服务在线 · 等待 Nav2');
      $('#statusBadge').dataset.status = status;
      $('#statusBadge').textContent = statusLabels[status] || status;
      $('#statusMessage').textContent = payload.state.message;
      const total = payload.state.mission?.points?.length || 0;
      const curIdx = payload.state.current_index;
      $('#progressText').textContent = total ? `${Math.min(curIdx + 1, total)} / ${total}` : '0 / 0';
      // Current target point display
      const curPoint = payload.state.current_point;
      $('#targetPointDisplay').textContent = curPoint
        ? `目标: ${curPoint.label || curPoint.name || '点' + curIdx} (${curPoint.x.toFixed(2)}, ${curPoint.y.toFixed(2)})`
        : (total > 0 ? `目标: 点 ${curIdx + 1}` : '--');
      // 任务队列（先到先得，等待中的任务）
      const queue = payload.state.queue || [];
      $('#queueCount').textContent = `${queue.length} 个等待任务`;
      const queueList = $('#queueList');
      queueList.replaceChildren();
      queue.forEach((item, i) => {
        const row = document.createElement('div');
        row.className = 'queue-row';
        row.innerHTML = '<span class="queue-index"></span><div class="queue-copy"><strong></strong><span></span></div>';
        row.querySelector('.queue-index').textContent = String(i + 1);
        row.querySelector('strong').textContent = item.name;
        row.querySelector('.queue-copy span').textContent = `${item.point_count} 个停车点`;
        queueList.appendChild(row);
      });
      $('#queueEmpty').classList.toggle('hidden', queue.length > 0);
      $('#robotPosition').textContent = state.robotPose ? `小车 ${state.robotPose.x.toFixed(2)}, ${state.robotPose.y.toFixed(2)}` : '小车位置 --';
      // AMCL status display
      const amcl = payload.state.amcl || {};
      const amclDot = $('#amclDot');
      const amclText = $('#amclText');
      if (amclDot && amclText) {
        if (amcl.status === 'online') {
          amclDot.className = 'dot online';
          amclText.textContent = `AMCL ${(amcl.age_seconds || 0).toFixed(1)}s前`;
        } else if (amcl.status === 'idle') {
          // Motion-gated: static robot publishes no pose by design.
          amclDot.className = 'dot online';
          amclText.textContent = 'AMCL 静止待机';
        } else if (amcl.status === 'stale') {
          amclDot.className = 'dot stale';
          amclText.textContent = `AMCL ${(amcl.age_seconds || 0).toFixed(0)}s前(过期)`;
        } else {
          amclDot.className = 'dot';
          amclText.textContent = 'AMCL未连接';
        }
      }
      renderLocalization(payload.state.localization, active || status === 'paused');
      renderRelocalization(payload.state.relocalization, active || status === 'paused');
      $('#startButton').disabled = active;
      $('#pauseButton').disabled = !['running', 'navigating', 'waiting', 'holding', 'paused'].includes(status);
      $('#pauseButton').textContent = status === 'paused' ? '继续' : '暂停';
      $('#skipButton').disabled = !active || status === 'holding' || Boolean(
        payload.state.mission?.patrol_qr || payload.state.mission?.pickup_qr_expected);
      $('#cancelButton').disabled = !active && status !== 'paused';
      $('#cancelButton').textContent = payload.state.holding && (
        payload.state.mission?.patrol_qr || payload.state.mission?.pickup_qr_expected)
        ? '取消当前任务' : '取消任务';
      draw();
    } catch (_) {
      $('#connectionDot').className = 'dot off';
      $('#connectionText').textContent = '服务离线';
    }
  }

  function updateModeUi() {
    const isInit = state.mapMode === MAP_MODE_INITIAL_POSE;
    $('#initPoseBar').classList.toggle('hidden', !isInit);
    $('#addPointHint').classList.toggle('hidden', isInit);
    if (!isInit) state.initPose = null;
  }

  canvas.addEventListener('pointerdown', (event) => {
    if (!state.map) return;
    const display = eventPixel(event);
    const pixel = toOriginalPixel(display.x, display.y);
    if (state.mapMode === MAP_MODE_INITIAL_POSE) {
      const coordinates = pixelToMap(pixel.x, pixel.y);
      state.initPose = {
        x: Number(coordinates.x.toFixed(3)),
        y: Number(coordinates.y.toFixed(3)),
        yaw: 0,
      };
      state.initPoseDragging = true;
      canvas.setPointerCapture(event.pointerId);
      draw();
      $('#initPoseCoords').textContent = `x ${state.initPose.x.toFixed(2)} y ${state.initPose.y.toFixed(2)}`;
      $('#initPoseSend').disabled = false;
      $('#initPoseCancel').disabled = false;
      return;
    }
    const marker = markerAt(pixel);
    if (marker) {
      state.draggingId = marker.id;
      selectPoint(marker.id);
      canvas.setPointerCapture(event.pointerId);
    } else addPoint(pixel);
  });
  canvas.addEventListener('pointermove', (event) => {
    if (!state.map) return;
    const display = eventPixel(event);
    const pixel = toOriginalPixel(display.x, display.y);
    const coordinates = pixelToMap(pixel.x, pixel.y);
    $('#cursorPosition').textContent = `x ${coordinates.x.toFixed(2)} / y ${coordinates.y.toFixed(2)}`;
    if (state.mapMode === MAP_MODE_INITIAL_POSE && state.initPoseDragging && state.initPose) {
      const center = mapToPixel(state.initPose.x, state.initPose.y);
      state.initPose.yaw = Math.atan2(center.y - pixel.y, pixel.x - center.x) + (state.map.origin[2] || 0);
      draw();
      const degrees = Math.round(state.initPose.yaw * 180 / Math.PI);
      $('#initPoseCoords').textContent = `x ${state.initPose.x.toFixed(2)} y ${state.initPose.y.toFixed(2)} 朝向 ${degrees}°`;
      return;
    }
    if (!state.draggingId) return;
    const point = state.points.find((item) => item.id === state.draggingId);
    if (!point) return;
    point.x = Number(coordinates.x.toFixed(3));
    point.y = Number(coordinates.y.toFixed(3));
    $('#pointX').value = point.x.toFixed(3);
    $('#pointY').value = point.y.toFixed(3);
    renderPointList();
    draw();
    markDirty();
  });
  canvas.addEventListener('pointerup', () => { state.draggingId = null; state.initPoseDragging = false; });
  canvas.addEventListener('pointercancel', () => { state.draggingId = null; state.initPoseDragging = false; });

  $('#pointLabel').addEventListener('input', (event) => updateSelected('label', event.target.value));
  $('#pointX').addEventListener('change', (event) => updateSelected('x', Number(event.target.value)));
  $('#pointY').addEventListener('change', (event) => updateSelected('y', Number(event.target.value)));
  $('#pointWait').addEventListener('change', (event) => updateSelected('wait_seconds', Math.max(0, Number(event.target.value))));
  $('#pointYaw').addEventListener('input', (event) => {
    const degrees = Number(event.target.value);
    $('#yawOutput').textContent = `${degrees}°`;
    updateSelected('yaw', degrees * Math.PI / 180);
  });
  $('#deleteButton').onclick = () => {
    state.points = state.points.filter((item) => item.id !== state.selectedId);
    selectPoint(state.points[0]?.id || null);
    markDirty();
  };
  $('#clearButton').onclick = () => { state.points = []; selectPoint(null); markDirty(); };
  $('#repeatForever').onchange = (event) => { $('#repeatCount').disabled = event.target.checked; };
  $('#startButton').onclick = async () => {
    try {
      let payload = missionPayload();
      if (state.dirty || !state.savedMissions.length) {
        const choice = await showModal({
          title: state.dirty ? '停车点有未保存的修改' : '尚未保存巡逻路线',
          message: state.dirty
            ? '停车点已修改但尚未保存，蓝牙导航使用的是已保存路线。\n是否先保存更改？'
            : '当前还没有保存任何巡逻路线，蓝牙导航将不可用。\n是否先保存路线？',
          actions: [
            {label: '保存并开始', style: 'primary-button', value: 'save'},
            {label: '不保存直接开始', style: 'secondary-button', value: 'start'},
            {label: '取消', style: 'secondary-button', value: 'cancel'},
          ],
        });
        if (choice === 'cancel') return;
        if (choice === 'save') {
          await saveRoute();
          payload = missionPayload();
        }
      }
      await command('start', payload);
    } catch (error) { toast(error.message, true); }
  };
  $('#pauseButton').onclick = () => command(state.serverState?.status === 'paused' ? 'resume' : 'pause');
  $('#skipButton').onclick = () => command('skip');
  $('#cancelButton').onclick = () => command('cancel');
  $('#saveButton').onclick = saveRoute;
  $('#savedRoutes').onchange = async (event) => {
    const index = event.target.value;
    if (!index) return;
    if (state.dirty) {
      const choice = await showModal({
        title: '有未保存的修改',
        message: '当前停车点有未保存的修改，载入路线将覆盖这些修改。\n是否继续载入？',
        actions: [
          {label: '放弃修改并载入', style: 'primary-button', value: 'ok'},
          {label: '取消', style: 'secondary-button', value: 'cancel'},
        ],
      });
      if (choice !== 'ok') {
        $('#savedRoutes').value = '';
        return;
      }
    }
    try {
      await loadSavedRoute(index);
    } catch (error) { toast(error.message, true); }
  };
  // 停车点坐标是"地图坐标系"下的，换地图后旧坐标就没有意义了。
  // 之前切换地图既不清空也不提示，导致保存时用 A 图的坐标 + B 图的 map_id，
  // 服务端校验报 "Point N is unsafe: outside map bounds"。
  $('#mapSelect').onchange = async (event) => {
    const nextId = event.target.value;
    const previousId = state.map ? state.map.id : null;
    if (nextId !== previousId && state.points.length) {
      const confirmed = await showModal({
        title: '切换地图',
        message: '当前有 ' + state.points.length + ' 个停车点，它们的坐标属于地图「'
          + (previousId || '未知') + '」。切换地图会清空这些停车点。',
        actions: [
          {label: '取消', value: false},
          {label: '切换并清空停车点', value: true, style: 'danger-button'},
        ],
      });
      if (!confirmed) {
        $('#mapSelect').value = previousId || '';
        return;
      }
      state.points = [];
      state.selectedId = null;
      state.dirty = false;
      $('#pointEditor').classList.add('hidden');
      renderPointList();
    }
    try {
      await loadMap(nextId);
      $('#mapSelect').value = nextId;
    } catch (error) {
      toast(error.message, true);
    }
  };
  $("#fitButton").onclick = () => { fitCanvasToViewport(); canvas.scrollIntoView({block: "center", inline: "center"}); };
  window.addEventListener("resize", () => fitCanvasToViewport());
  $("#displayToggle").onclick = () => {
    state.showDisplay = !state.showDisplay;
    applyCanvasSize();
    draw();
  };
  $("#gotoStartBtn").onclick = () => gotoSpecial("/api/special/goto-start");
  $("#gotoUnloadBtn").onclick = () => gotoSpecial("/api/special/goto-unload");
  $('#authToken').value = authToken;
  $('#authButton').onclick = connectHttp;
  $('#authToken').addEventListener('keydown', (event) => {
    if (event.key === 'Enter') connectHttp();
  });
  // Map mode switching
  document.querySelectorAll('[data-map-mode]').forEach((btn) => {
    btn.onclick = () => {
      state.mapMode = btn.dataset.mapMode;
      document.querySelectorAll('[data-map-mode]').forEach((b) => b.classList.toggle('active', b === btn));
      updateModeUi();
      draw();
    };
  });
  // Initial pose controls
  $('#initPoseSend').onclick = async () => {
    if (!state.initPose) return;
    try {
      const payload = await api('/api/localization/initial-pose', {
        method: 'POST',
        body: JSON.stringify({
          x: state.initPose.x,
          y: state.initPose.y,
          yaw: state.initPose.yaw,
        }),
      });
      const poseMsg = payload.message || '初始位姿已发送';
      toast(poseMsg, payload.status === 'no_localization');
      state.initPose = null;
      state.mapMode = MAP_MODE_WAYPOINT;
      document.querySelectorAll('[data-map-mode]').forEach((b) => b.classList.toggle('active', b.dataset.mapMode === 'waypoint'));
      updateModeUi();
      draw();
    } catch (error) { toast(error.message, true); }
  };
  $('#initPoseCancel').onclick = () => {
    state.initPose = null;
    state.mapMode = MAP_MODE_WAYPOINT;
    document.querySelectorAll('[data-map-mode]').forEach((b) => b.classList.toggle('active', b.dataset.mapMode === 'waypoint'));
    updateModeUi();
    draw();
  };

  // ---- 栈控制：建图 / 导航 systemd 保活 ----
  const todayStamp = () => {
    const d = new Date();
    const p2 = (n) => String(n).padStart(2, '0');
    return `${d.getFullYear()}${p2(d.getMonth() + 1)}${p2(d.getDate())}`;
  };

  function updateMapNamePreview() {
    const prefix = $('#mapNameInput').value.trim();
    const full = prefix ? `${prefix}_${todayStamp()}` : '';
    $('#mapFullName').textContent = full || '未命名';
    const mappingActive = !$('#saveMapArea').classList.contains('hidden');
    $('#mapSaveButton').disabled = !(mappingActive && prefix);
  }

  function setHealthDot(dotId, age, stallSeconds) {
    const dot = $(dotId);
    if (!dot) return;
    dot.className = age == null ? 'off' : (Number(age) > stallSeconds ? 'stale' : 'online');
  }

  // 已就"选中地图 ≠ 活动地图"提醒过的组合，避免每秒重复弹窗
  let mapMismatchNotified = null;

  async function pollStack() {
    try {
      const payload = await api('/api/stack');
      const st = payload.stack || {};
      const mode = st.mode || 'idle';
      $('#stackModeBadge').textContent = mode === 'mapping' ? '建图中' : mode === 'navigation' ? '导航中' : '待机';
      $('#stackScanAge').textContent = st.scan_age == null ? '--' : `${st.scan_age.toFixed(1)}s`;
      $('#stackPoseAge').textContent = st.pose_age == null ? '--' : `${st.pose_age.toFixed(1)}s`;
      $('#stackMapAge').textContent = st.map_age == null ? '--' : `${st.map_age.toFixed(1)}s`;
      $('#stackRestartCount').textContent = st.restart_count ?? 0;
      $('#stackActiveMap').textContent = st.active_map || '--';
      // 画布/下拉框选中的地图 与 栈实际加载的地图 不一致时提醒一次
      // （不一致时画出来的停车点属于另一张图，启动任务会被拒或坐标错位）
      state.activeMap = st.active_map || null;
      const selectedMap = state.map ? state.map.id : null;
      if (state.activeMap && selectedMap && state.activeMap !== selectedMap) {
        const combo = selectedMap + '|' + state.activeMap;
        if (mapMismatchNotified !== combo) {
          mapMismatchNotified = combo;
          toast('注意：当前显示的地图「' + selectedMap
            + '」与导航栈实际使用的地图「' + state.activeMap
            + '」不一致。切图后需要重新启动导航栈才会生效。', true);
        }
      } else {
        mapMismatchNotified = null;
      }
      const motionText = st.motion === 'moving' ? '运动中' : st.motion === 'static' ? '静止' : '--';
      $('#stackMessage').textContent =
        `${motionText} · ${st.message || (mode === 'idle' ? '节点由 systemd 保活，互斥启动，假活自动重启' : '')}`;
      setHealthDot('#stackScanDot', st.scan_age, 12.0);
      setHealthDot('#stackPoseDot', st.pose_age, 45.0);
      setHealthDot('#stackMapDot', st.map_age, 25.0);
      const active = mode === 'mapping' || mode === 'navigation';
      $('#stackMappingBtn').disabled = active;
      $('#stackNavBtn').disabled = active;
      $('#stackStopBtn').disabled = !active;
      $('#saveMapArea').classList.toggle('hidden', mode !== 'mapping');
      $('#mapSaveButton').disabled = !(mode === 'mapping' && $('#mapNameInput').value.trim());
    } catch (_) { /* offline or no token yet; keep last rendered state */ }
  }

  async function stackStart(mode) {
    const body = {mode};
    if (mode === 'navigation' && state.maps && state.maps.length) {
      const mapId = $('#mapSelect').value;
      if (mapId) body.map = mapId;
    }
    try {
      await api('/api/stack/start', {method: 'POST', body: JSON.stringify(body)});
      toast(mode === 'mapping' ? '建图栈已启动' : '导航栈已启动');
      if (mode === 'mapping') {
        window.location.href = '/mapping';
        return;
      }
      await pollStack();
    } catch (error) {
      toast(error.message, true);
    }
  }

  async function stackStop() {
    try {
      await api('/api/stack/stop', {method: 'POST', body: '{}'});
      toast('已停止，回到待机');
      await pollStack();
    } catch (error) {
      toast(error.message, true);
    }
  }

  async function saveMap() {
    const prefix = $('#mapNameInput').value.trim();
    if (!prefix) { toast('请输入地图名称', true); return; }
    const name = `${prefix}_${todayStamp()}`;
    try {
      const payload = await api('/api/stack/save-map', {
        method: 'POST',
        body: JSON.stringify({name, overwrite: $('#mapOverwrite').checked})
      });
      toast(`地图已保存: ${name} (${payload.size})`);
      const mapsPayload = await api('/api/maps');
      state.maps = mapsPayload.maps;
      const select = $('#mapSelect');
      select.replaceChildren();
      state.maps.forEach((map) => select.add(new Option(map.name, map.id)));
      if (state.maps.length) await loadMap(name);
    } catch (error) {
      toast(error.message, true);
    }
  }

  $('#stackMappingBtn').onclick = () => stackStart('mapping');
  $('#stackNavBtn').onclick = () => stackStart('navigation');
  $('#stackStopBtn').onclick = stackStop;
  $('#mapSaveButton').onclick = saveMap;
  $('#mapNameInput').addEventListener('input', updateMapNamePreview);
  updateMapNamePreview();

  // ───────────────────────── 定位体检 ─────────────────────────
  // AMCL 不会怀疑自己，这里用"激光打到地图上是否吻合"做独立校验，
  // 并把「全局重定位」做成显式动作：只在车停稳时由人触发。
  const LOC_LABELS = {
    unknown: '定位未知', good: '定位良好', weak: '定位存疑',
    lost: '定位丢失', wrong: '定位错误',
  };
  let lastLocVerdict = null;

  function renderLocalization(loc, navigating) {
    const enabled = !!(loc && loc.enabled !== false);
    const verdict = enabled ? (loc.verdict || 'unknown') : 'unknown';
    const label = LOC_LABELS[verdict] || verdict;

    $('#locStatus').dataset.verdict = verdict;
    $('#locText').textContent = label;

    const badge = $('#locBadge');
    badge.dataset.verdict = verdict;
    $('#locLabel').textContent = label;
    $('#locDetail').textContent = enabled
      ? (loc.detail || '--') : '定位体检未启用';

    // 主指标是中位距离（米）：位姿正确时激光端点应正好落在墙上，距离接近 0
    const median = loc && typeof loc.median_distance_m === 'number'
      ? loc.median_distance_m : null;
    $('#locScore').textContent = median === null
      ? '--' : median.toFixed(2) + ' m';
    const considered = loc && typeof loc.considered === 'number' ? loc.considered : null;
    const hits = loc && typeof loc.hits === 'number' ? loc.hits : null;
    $('#locHits').textContent = considered === null
      ? '--' : (hits === null ? '--' : hits) + ' / ' + considered;
    $('#locAge').textContent = loc && typeof loc.age_seconds === 'number'
      ? loc.age_seconds.toFixed(1) + 's 前' : '--';

    // 激光真实几何：不能拿消息声明的 angle_min/angle_max 当视场角 ——
    // 例如本车驱动把 90°~270° 裁掉并填 inf，但声明的仍是 ±π。
    // 这里显示的是按"真的有回波"实测出来的覆盖角度。
    const scan = loc && loc.scan;
    if (scan) {
      let text = '实测覆盖 ' + Math.round(scan.covered_deg) + '° · 有效 '
        + scan.valid + '/' + scan.sampled + ' 条（每 ' + scan.beam_step + ' 条取 1）';
      const declared = Number(scan.declared_fov_deg);
      if (isFinite(declared) && declared - scan.covered_deg > 20) {
        text += ' · 驱动声明 ' + Math.round(declared) + '°，说明有角度裁剪';
      }
      $('#locScan').textContent = text;
    } else {
      $('#locScan').textContent = '激光几何 --';
    }

    const serviceReady = !!(loc && loc.service_ready);
    const busy = !!navigating;
    $('#relocalizeButton').disabled = !enabled || !serviceReady || busy;
    $('#nomotionButton').disabled = !enabled || !serviceReady || busy;

    let hint = '独立于 AMCL 的外部校验：把激光打到地图上看是否吻合。';
    if (!enabled) {
      hint = '定位体检未启用。';
    } else if (busy) {
      hint = '导航进行中：为避免位姿跳变导致误规划，请先「取消任务」再做全局重定位。';
    } else if (!serviceReady) {
      hint = 'AMCL 未就绪（找不到重定位服务），请确认导航栈已启动。';
    } else if (verdict === 'lost' || verdict === 'wrong') {
      hint = '定位很可能已经错了：点「全局重定位」让 AMCL 把粒子铺满地图重新找位置，'
        + '必要时再让小车原地慢转一圈。';
    } else if (verdict === 'weak') {
      hint = '定位存疑：如果旁边正好有人或料车遮挡，属正常现象；持续存疑请做全局重定位。';
    } else if (verdict === 'good') {
      hint = '激光与地图一致。注意：这只说明位姿与地图吻合，'
        + '不能排除环境相似区域造成的多解，移动前请留意。';
    }
    $('#locHint').textContent = hint;

    if (lastLocVerdict !== verdict) {
      const wasBad = lastLocVerdict === 'lost' || lastLocVerdict === 'wrong';
      if (!wasBad && (verdict === 'lost' || verdict === 'wrong')) {
        toast(label + '：' + ((loc && loc.detail) || ''), true);
      }
      lastLocVerdict = verdict;
    }
  }

  async function relocalize(mode) {
    const payload = mode === 'global'
      ? {mode: 'global', updates: 10}
      : {mode: 'nomotion', updates: 5};
    try {
      await api('/api/localization/global-relocalize', {
        method: 'POST', body: JSON.stringify(payload),
      });
      toast(mode === 'global'
        ? '已触发全局重定位，正在连续强制更新，请观察定位状态'
        : '已强制 AMCL 用当前扫描更新一次');
      await pollState();
    } catch (error) {
      toast(error.message, true);
    }
  }

  $('#relocalizeButton').addEventListener('click', () => relocalize('global'));
  $('#nomotionButton').addEventListener('click', () => relocalize('nomotion'));

  // ───────────── 全局重定位流程（整圈 → 搜索 → 判定 → 交接 → 复核） ─────────────
  // 这是唯一会让小车**自己动起来**的按钮，所以界面上必须写清楚；状态机在后端，
  // 这里只负责显示与触发（/api/relocalization 系列，管理员鉴权）。
  function renderRelocalization(reloc, busy) {
    const enabled = !!(reloc && reloc.enabled);
    const state = enabled ? (reloc.state || 'idle') : 'idle';
    const label = enabled ? (reloc.label || state) : '未启用';
    $('#relocState').textContent = label;

    const thresholds = (reloc && reloc.thresholds) || {};
    const rotation = reloc && typeof reloc.rotation_deg === 'number'
      ? reloc.rotation_deg : null;
    const target = thresholds.rotation_target_deg || 360;
    $('#relocRotation').textContent = rotation === null
      ? '--' : rotation.toFixed(0) + '° / ' + target.toFixed(0) + '°';

    const searches = reloc && typeof reloc.searches === 'number' ? reloc.searches : null;
    const explores = reloc && typeof reloc.explores === 'number' ? reloc.explores : null;
    const maxExplores = thresholds.max_explore_attempts;
    $('#relocCounts').textContent = searches === null
      ? '--' : searches + ' / ' + explores + '（上限 ' + maxExplores + '）';

    // 断层：最佳簇与次佳簇的 CAER 比值 —— 这是"敢不敢把位姿交出去"的核心依据
    const margin = reloc && typeof reloc.margin === 'number' ? reloc.margin : null;
    const minRatio = thresholds.margin_min_ratio || 2;
    $('#relocMargin').textContent = margin === null
      ? '--' : margin.toFixed(2) + '× ≥ ' + minRatio + '×';

    $('#relocStartButton').disabled = !enabled || !!busy
      || (reloc && reloc.active);
    $('#relocAbortButton').disabled = !enabled || !(reloc && reloc.active);

    let hint = '整圈旋转会让小车原地转一圈并累积激光，随后由搜索后端给出位姿，'
      + '经体检复核后才交接给 AMCL。';
    if (!enabled) {
      hint = '全局重定位流程未启用（relocalization_enabled=false）。';
    } else if (busy) {
      hint = '导航任务进行中：重定位会自己开车，必须先结束当前任务。';
    } else if (reloc && reloc.active) {
      hint = '进行中：' + (reloc.message || '') + '。中止会立刻停车。';
    } else if (reloc && reloc.result) {
      const result = reloc.result;
      if (result.final_state === 'done') {
        hint = '上次成功：(' + Number(result.x).toFixed(2) + ', '
          + Number(result.y).toFixed(2) + ', ' + Number(result.yaw_deg).toFixed(1)
          + '°)，CAER ' + Number(result.caer).toFixed(0) + '，分离度 '
          + (result.margin === null ? '无竞争簇' : Number(result.margin).toFixed(2) + '×')
          + '，用时 ' + result.elapsed + 's。';
      } else {
        hint = '上次未完成（' + result.final_state + '）：' + (result.reason || '')
          + '。车已停车。';
      }
    } else if (reloc && reloc.refusal) {
      hint = '上次被拒绝：' + reloc.refusal;
    }
    $('#relocHint').textContent = hint;
  }

  async function relocalizationAction(path, payload) {
    try {
      const response = await api(path, {
        method: 'POST', body: JSON.stringify(payload || {}),
      });
      const state = (response.relocalization && response.relocalization.state) || '';
      toast(path.endsWith('abort') ? '已中止全局重定位，车已停车'
        : '已开始全局重定位（' + state + '），请勿离开现场');
      await pollState();
    } catch (error) {
      // 预检拒绝（有任务/栈没起/搜索后端没起）会以 409 + 明确原因回来
      toast(error.message, true);
      await pollState();
    }
  }

  $('#relocStartButton').addEventListener('click', () => {
    if (!window.confirm('全局重定位会让小车原地转一整圈，并可能再直行探索 1~2 米。'
      + '请确认周围无人无障碍，并保留实体急停手段。是否继续？')) {
      return;
    }
    relocalizationAction('/api/relocalization/start', {});
  });
  $('#relocAbortButton').addEventListener('click',
    () => relocalizationAction('/api/relocalization/abort', {}));

  async function initialize() {
    try {
      // 关键：默认选中的必须是**导航栈正在使用的那张地图**，而不是列表第一张。
      // 地图列表按文件名排序，列表第一张未必是栈加载的那张 —— 选错会让画布与
      // 实际导航地图不一致：在这里画的停车点、保存的路线都会挂到另一张图上，
      // 启动任务时被服务端以"地图不匹配"拒绝（或更糟：坐标含义完全错位）。
      const [mapsPayload, missionsPayload, stackPayload] = await Promise.all([
        api('/api/maps'), api('/api/missions'), api('/api/stack')]);
      state.maps = mapsPayload.maps;
      state.savedMissions = missionsPayload.missions;
      state.activeMap = (stackPayload.stack || {}).active_map || null;
      const select = $('#mapSelect');
      select.replaceChildren();
      state.maps.forEach((map) => select.add(new Option(map.name, map.id)));
      renderSavedRoutes();
      renderPointList();
      if (state.maps.length) {
        const preferred = state.maps.find((map) => map.id === state.activeMap)
          ? state.activeMap : state.maps[0].id;
        select.value = preferred;
        await loadMap(preferred);
        if (state.activeMap && preferred !== state.activeMap) {
          toast('导航栈正在使用地图「' + state.activeMap
            + '」，但它不在可选列表里；当前显示的是「' + preferred + '」', true);
        }
      } else {
        $('#mapEmpty').textContent = '未找到可用的 YAML/PGM 地图';
      }
    } catch (error) {
      $('#mapEmpty').textContent = '无法连接停车点服务';
      toast(error.message, true);
    }
    await pollStack();
    await pollState();
    setInterval(() => { pollState(); pollStack(); }, 1000);
  }

  initialize();
})();
