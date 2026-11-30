/* 工位叫车终端。
 *
 * 与小车控制台（/）是同一个站点、同一个后端，但走独立的工位会话：
 * 所有请求都打到 /api/my/*，服务端只认会话里的工位身份，
 * 因此这里既看不到其它工位的数据，也够不到管理端接口。
 */
(() => {
  'use strict';

  const $ = (selector) => document.querySelector(selector);
  const TOKEN_KEY = 'station-token';
  const POLL_MS = 1500;

  const PHASES = {
    idle: {title: '空闲', detail: '计数到达数量后会按所选模式处理'},
    ready: {title: '已达到数量', detail: '请点击下方“呼叫小车”'},
    queued: {title: '已排队', detail: '小车完成任务后会自动前来，请不要离开太久'},
    heading: {title: '小车正在赶来', detail: '请清理工位通道，准备取放物品'},
    arrived: {title: '小车已到达', detail: '取放完成后请点击“已完成”，小车才会离开'},
  };

  let token = sessionStorage.getItem(TOKEN_KEY) || '';
  let state = null;
  let pollTimer = null;
  let toastTimer = null;
  let inflight = 0;

  // ── 基础工具 ──

  function toast(message, error = false) {
    const node = $('#toast');
    node.textContent = message;
    node.className = error ? 'show error' : 'show';
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => { node.className = ''; }, 2600);
  }

  async function api(path, options = {}) {
    const headers = new Headers(options.headers || {});
    if (token) headers.set('Authorization', 'Bearer ' + token);
    if (options.body) headers.set('Content-Type', 'application/json');
    const response = await fetch(path, {...options, headers});
    let payload = null;
    try { payload = await response.json(); } catch (_) { payload = null; }
    if (response.status === 401) {
      signOut();
      throw new Error('登录已失效，请重新登录');
    }
    if (!response.ok || (payload && payload.ok === false)) {
      throw new Error((payload && payload.error) || ('请求失败 (HTTP ' + response.status + ')'));
    }
    return payload || {};
  }

  function post(path, body) {
    return api(path, {method: 'POST', body: JSON.stringify(body || {})});
  }

  function setConnection(ok, detail) {
    $('#connectionText').textContent = ok
      ? (inflight > 0 ? '正在同步…' : '已连接')
      : (detail || '连接断开');
  }

  // ── 登录 ──

  function showLogin(message) {
    $('#loginView').classList.remove('hidden');
    $('#mainView').classList.add('hidden');
    if (message) $('#loginError').textContent = message;
    $('#loginUser').focus();
  }

  function signOut(message) {
    token = '';
    sessionStorage.removeItem(TOKEN_KEY);
    stopPolling();
    showLogin(message || '');
  }

  async function login(username, password) {
    const response = await fetch('/api/login', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({username, password}),
    });
    let payload = null;
    try { payload = await response.json(); } catch (_) { payload = null; }
    if (!response.ok || (payload && payload.ok === false)) {
      throw new Error((payload && payload.error) || '登录失败');
    }
    if (!payload || !payload.token) throw new Error('登录响应异常');
    token = payload.token;
    sessionStorage.setItem(TOKEN_KEY, token);
  }

  // ── 渲染 ──

  function renderItems() {
    const list = $('#itemList');
    const items = state.items || [];
    if (!items.length) {
      list.innerHTML = '<div class="item-empty">本工位还没有配置物品，请联系管理员</div>';
      return;
    }
    const seen = new Set();
    for (const item of items) {
      seen.add(item.id);
      let node = list.querySelector('[data-item="' + CSS.escape(item.id) + '"]');
      if (!node) {
        node = document.createElement('article');
        node.className = 'item';
        node.dataset.item = item.id;
        node.innerHTML =
          '<div class="item-head"><strong></strong><span class="threshold"></span></div>' +
          '<div class="item-count"><output>0</output><small></small></div>' +
          '<div class="item-buttons">' +
          '<button type="button" data-delta="-1">−1</button>' +
          '<button type="button" data-delta="1" class="plus">+1</button></div>';
        list.appendChild(node);
      }
      const threshold = item.threshold || 0;
      node.querySelector('strong').textContent = item.name;
      node.querySelector('.threshold').textContent =
        threshold > 0 ? ('目标 ' + threshold) : '不单独触发';
      node.querySelector('output').textContent = String(item.count);
      node.querySelector('small').textContent =
        threshold > 0 ? ('/ ' + threshold) : '';
      node.classList.toggle('ready', threshold > 0 && item.count >= threshold);
      for (const button of node.querySelectorAll('[data-delta]')) {
        button.disabled = false;
        button.onclick = () => bump(item.id, Number(button.dataset.delta));
      }
    }
    for (const node of Array.from(list.querySelectorAll('.item'))) {
      if (!seen.has(node.dataset.item)) node.remove();
    }
  }

  function renderBanner() {
    const phase = state.phase || 'idle';
    const meta = PHASES[phase] || PHASES.idle;
    const banner = $('#banner');
    banner.dataset.phase = phase;
    $('#bannerTitle').textContent = meta.title;
    let detail = meta.detail;
    if (phase === 'queued' && state.queue_position) {
      detail = '排队第 ' + state.queue_position + ' 位：' + detail;
    }
    if (state.job && state.job.message) detail = state.job.message;
    // 作业提示（例如"车已在前往途中，无法撤回"）：与阶段说明并列显示。
    // 它不是作业状态，而是对某个操作的解释，所以附加在后面而不是替换。
    if (state.job && state.job.notice) detail += ' · ' + state.job.notice;
    $('#bannerDetail').textContent = detail;
    $('#ackButton').classList.toggle('hidden', !state.can_ack);
    $('#ackButton').disabled = false;
  }

  function render() {
    const station = state.station || {};
    document.title = station.name ? (station.name + ' · 工位叫车终端') : '工位叫车终端';
    $('#stationName').textContent = station.name || '--';
    const points = (state.points || []).map(
      (point) => point.label || point.name);
    $('#stationPoints').textContent = points.length
      ? ('停车点：' + points.join('、'))
      : '尚未绑定停车点（请联系管理员）';

    for (const button of document.querySelectorAll('.segmented button')) {
      button.classList.toggle('active', button.dataset.mode === station.mode);
    }
    $('#modeHint').textContent = station.mode === 'auto'
      ? '自动模式：计数到达目标数量后自动呼叫小车。'
      : '手动模式：计数到达目标数量后只做提示，由你决定何时呼叫。';

    renderItems();
    renderBanner();

    const phase = state.phase || 'idle';
    const idleish = phase === 'idle' || phase === 'ready';
    const request = $('#requestButton');
    request.disabled = !idleish;
    request.textContent = phase === 'ready' ? '呼叫小车（已达数量）' : '呼叫小车';
    $('#cancelButton').classList.toggle('hidden', !state.can_cancel);

    const notice = $('#sharedNotice');
    if (state.shared_notice) {
      notice.classList.remove('hidden');
      notice.textContent = '共用该停车点的小车已到达：'
        + state.shared_notice.point_name + '（'
        + state.shared_notice.station_names.join('、') + ' 呼叫），'
        + '如需一并取放请尽快前往。';
    } else {
      notice.classList.add('hidden');
    }
    $('#serverTime').textContent = state.server_time
      ? new Date(state.server_time * 1000).toLocaleTimeString()
      : '';
  }

  function applyState(payload) {
    state = payload.state;
    $('#loginError').textContent = '';
    $('#loginView').classList.add('hidden');
    $('#mainView').classList.remove('hidden');
    render();
    setConnection(true);
  }

  // ── 动作 ──

  async function refresh() {
    if (!token) return;
    try {
      applyState(await api('/api/my/state'));
    } catch (error) {
      setConnection(false, error.message);
      if (!/登录/.test(error.message)) toast(error.message, true);
    }
  }

  async function bump(itemId, delta) {
    const node = $('#itemList [data-item="' + CSS.escape(itemId) + '"]');
    const output = node && node.querySelector('output');
    if (output) output.textContent = String(Math.max(0, Number(output.textContent) + delta));
    inflight += 1;
    try {
      await post('/api/my/count', {item_id: itemId, delta});
    } catch (error) {
      toast(error.message, true);
    } finally {
      inflight -= 1;
      refresh();
    }
  }

  async function callCar() {
    $('#requestButton').disabled = true;
    try {
      await post('/api/my/request', {});
      toast('已呼叫小车');
    } catch (error) {
      toast(error.message, true);
    }
    refresh();
  }

  async function acknowledge() {
    $('#ackButton').disabled = true;
    try {
      await post('/api/my/ack', {});
      toast('已确认完成');
    } catch (error) {
      toast(error.message, true);
    }
    refresh();
  }

  async function cancelRequest() {
    try {
      await post('/api/my/cancel', {});
      toast('已撤回请求');
    } catch (error) {
      toast(error.message, true);
    }
    refresh();
  }

  async function resetCounts() {
    if (!window.confirm('确认把本工位的所有计数清零？')) return;
    try {
      await post('/api/my/reset', {});
      toast('计数已清零');
    } catch (error) {
      toast(error.message, true);
    }
    refresh();
  }

  async function setMode(mode) {
    if (state && state.station && state.station.mode === mode) return;
    try {
      await post('/api/my/mode', {mode});
    } catch (error) {
      toast(error.message, true);
    }
    refresh();
  }

  // ── 轮询 ──

  function startPolling() {
    stopPolling();
    pollTimer = setInterval(refresh, POLL_MS);
  }

  function stopPolling() {
    if (pollTimer) clearInterval(pollTimer);
    pollTimer = null;
  }

  // ── 事件绑定 ──

  $('#loginForm').addEventListener('submit', async (event) => {
    event.preventDefault();
    $('#loginError').textContent = '';
    $('#loginButton').disabled = true;
    try {
      await login($('#loginUser').value.trim(), $('#loginPass').value);
      $('#loginPass').value = '';
      await refresh();
      startPolling();
    } catch (error) {
      $('#loginError').textContent = error.message;
    } finally {
      $('#loginButton').disabled = false;
    }
  });

  $('#logoutButton').addEventListener('click', async () => {
    try { await post('/api/logout', {}); } catch (_) { /* 忽略 */ }
    signOut('');
  });

  $('#ackButton').addEventListener('click', acknowledge);
  $('#requestButton').addEventListener('click', callCar);
  $('#cancelButton').addEventListener('click', cancelRequest);
  $('#resetButton').addEventListener('click', resetCounts);
  for (const button of document.querySelectorAll('.segmented button')) {
    button.addEventListener('click', () => setMode(button.dataset.mode));
  }

  document.addEventListener('visibilitychange', () => {
    if (document.hidden) {
      stopPolling();
    } else if (token) {
      refresh();
      startPolling();
    }
  });

  // ── 启动 ──

  if (token) {
    refresh().then(() => { if (token) startPolling(); });
  } else {
    showLogin('');
  }
})();
