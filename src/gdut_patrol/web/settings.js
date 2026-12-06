/* 设置页：特殊点放置、工位管理、登录安全、面板密码。从控制台拆分，接口与权限不变。 */
(() => {
  'use strict';

  const $ = (s) => document.querySelector(s);
  const canvas = $("#specialCanvas");
  const context = canvas.getContext("2d");
  const state = {
    maps: [], map: null, mapPixels: null, displayImage: null, displayTransform: null,
    special: {}, placing: null, activeMap: null,
  };
  let toastTimer;

  function toast(message, error = false) {
    const node = $("#toast");
    node.textContent = message;
    node.className = error ? "show error" : "show";
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => { node.className = ""; }, 2800);
  }

  function showModal({ title, message, actions }) {
    return new Promise((resolve) => {
      const overlay = $("#modalOverlay");
      $("#modalTitle").textContent = title;
      $("#modalMessage").textContent = message;
      const box = $("#modalActions");
      box.replaceChildren();
      actions.forEach((action) => {
        const button = document.createElement("button");
        button.textContent = action.label;
        button.className = action.style || "secondary-button";
        button.addEventListener("click", () => {
          overlay.classList.add("hidden");
          resolve(action.value);
        });
        box.appendChild(button);
      });
      overlay.classList.remove("hidden");
    });
  }

  let authToken = sessionStorage.getItem("patrol-token") || "";

  function requireAuth() {
    $("#authCard").classList.remove("hidden");
    $("#authTokenInput").focus();
  }

  function connectToken() {
    const value = $("#authTokenInput").value.trim();
    if (!value) { toast("请输入控制令牌", true); return; }
    authToken = value;
    sessionStorage.setItem("patrol-token", authToken);
    window.location.reload();
  }

  $("#authConnect").onclick = connectToken;
  $("#authTokenInput").addEventListener("keydown", (event) => {
    if (event.key === "Enter") connectToken();
  });

  async function api(path, options = {}) {
    const headers = new Headers({ "Content-Type": "application/json", ...(options.headers || {}) });
    if (authToken) headers.set("Authorization", "Bearer " + authToken);
    const response = await fetch(path, { ...options, headers });
    const payload = await response.json();
    if (response.status === 401) { requireAuth(); throw new Error("控制令牌无效"); }
    if (!response.ok || payload.ok === false) throw new Error(payload.error || "HTTP " + response.status);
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
      return new TextDecoder("ascii").decode(bytes.slice(start, cursor));
    };
    const magic = token();
    const width = Number(token());
    const height = Number(token());
    const maximum = Number(token());
    while (cursor < bytes.length && bytes[cursor] <= 32) cursor += 1;
    if (!["P2", "P5"].includes(magic) || !width || !height || !maximum) throw new Error("不支持的 PGM 地图");
    let pixels;
    if (magic === "P5") {
      pixels = bytes.slice(cursor, cursor + width * height);
    } else {
      const text = new TextDecoder("ascii").decode(bytes.slice(cursor)).replace(/#[^\r\n]*/g, " ");
      pixels = Uint8Array.from(text.trim().split(/\s+/).map(Number));
    }
    return { width, height, maximum, pixels };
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
    return { x: localX / map.resolution, y: map.height - localY / map.resolution };
  }

  function activeTransform() {
    return state.displayImage && state.displayTransform ? state.displayTransform : null;
  }

  function toDisplayPixel(px, py) {
    const transform = activeTransform();
    if (!transform) return { x: px, y: py };
    const m = transform.matrix;
    return { x: m[0][0] * px + m[0][1] * py + m[0][2], y: m[1][0] * px + m[1][1] * py + m[1][2] };
  }

  function toOriginalPixel(px, py) {
    const transform = activeTransform();
    if (!transform) return { x: px, y: py };
    const m = transform.matrix;
    const det = m[0][0] * m[1][1] - m[0][1] * m[1][0];
    const dx = px - m[0][2];
    const dy = py - m[1][2];
    return { x: (m[1][1] * dx - m[0][1] * dy) / det, y: (-m[1][0] * dx + m[0][0] * dy) / det };
  }

  function eventPixel(event) {
    const rect = canvas.getBoundingClientRect();
    return {
      x: Math.max(0, Math.min(canvas.width, (event.clientX - rect.left) * canvas.width / rect.width)),
      y: Math.max(0, Math.min(canvas.height, (event.clientY - rect.top) * canvas.height / rect.height)),
    };
  }

  const SPECIAL_STYLE = {
    start: { color: "#2e9e6b", label: "起" },
    unload: { color: "#e08a2e", label: "卸" },
  };

  function draw() {
    if (!state.mapPixels || !state.map) return;
    if (activeTransform()) {
      context.clearRect(0, 0, canvas.width, canvas.height);
      context.drawImage(state.displayImage, 0, 0, canvas.width, canvas.height);
    } else {
      const { width, height, maximum, pixels } = state.mapPixels;
      const image = context.createImageData(width, height);
      for (let i = 0; i < width * height; i += 1) {
        const value = Math.round((pixels[i] || 0) * 255 / maximum);
        const offset = i * 4;
        image.data[offset] = value; image.data[offset + 1] = value;
        image.data[offset + 2] = value; image.data[offset + 3] = 255;
      }
      context.putImageData(image, 0, 0);
    }
    Object.keys(SPECIAL_STYLE).forEach((role) => {
      const point = state.special[role];
      if (!point) return;
      const base = mapToPixel(point.x, point.y);
      const pixel = toDisplayPixel(base.x, base.y);
      const style = SPECIAL_STYLE[role];
      context.beginPath();
      context.arc(pixel.x, pixel.y, 11, 0, Math.PI * 2);
      context.fillStyle = style.color;
      context.fill();
      context.lineWidth = 2;
      context.strokeStyle = "#ffffff";
      context.stroke();
      context.fillStyle = "#ffffff";
      context.font = "bold 12px Segoe UI";
      context.textAlign = "center";
      context.textBaseline = "middle";
      context.fillText(style.label, pixel.x, pixel.y + .5);
    });
  }

  function fitCanvas() {
    const transform = activeTransform();
    if (transform) { canvas.width = transform.width; canvas.height = transform.height; }
    else if (state.mapPixels) { canvas.width = state.mapPixels.width; canvas.height = state.mapPixels.height; }
  }

  async function loadSpecial(mapId) {
    try {
      const data = await api("/api/maps/" + encodeURIComponent(mapId) + "/special-points");
      state.special = data.special || {};
    } catch (_) {
      state.special = {};
    }
    updateSpecialUi();
  }

  function updateSpecialUi() {
    const parts = [];
    if (state.special.start) parts.push("初始点已设");
    if (state.special.unload) parts.push("卸货点已设");
    $("#specialState").textContent = parts.length ? parts.join(" · ") : "未设置";
  }

  async function loadMap(mapId) {
    const map = state.maps.find((item) => item.id === mapId);
    if (!map) return;
    const headers = authToken ? { Authorization: "Bearer " + authToken } : {};
    const raw = await fetch("/api/maps/" + encodeURIComponent(mapId) + "/image", { headers });
    if (!raw.ok) throw new Error("地图图像读取失败");
    const parsed = parsePgm(await raw.arrayBuffer());
    state.map = { ...map, width: parsed.width, height: parsed.height };
    state.mapPixels = parsed;
    state.displayImage = null;
    state.displayTransform = null;
    try {
      const display = await fetch("/api/maps/" + encodeURIComponent(mapId) + "/display", { headers });
      if (display.ok) state.displayImage = await createImageBitmap(await display.blob());
      const transform = await api("/api/maps/" + encodeURIComponent(mapId) + "/display-transform");
      state.displayTransform = transform.transform || null;
    } catch (_) {
      state.displayImage = null;
      state.displayTransform = null;
    }
    await loadSpecial(mapId);
    fitCanvas();
    $("#specialEmpty").classList.add("hidden");
    draw();
  }

  canvas.addEventListener("pointerdown", async (event) => {
    if (!state.map || !state.placing) return;
    const display = eventPixel(event);
    const pixel = toOriginalPixel(display.x, display.y);
    const coordinates = pixelToMap(pixel.x, pixel.y);
    const role = state.placing;
    state.placing = null;
    $("#specialHint").textContent = "点按钮后在地图上点选位置；初始点与卸货点至少相距 0.5 m。";
    const payload = Object.assign({}, state.special);
    payload[role] = {
      x: Number(coordinates.x.toFixed(3)),
      y: Number(coordinates.y.toFixed(3)),
      yaw: 0,
      name: role === "start" ? "初始点" : "卸货点",
    };
    try {
      const data = await api("/api/maps/" + encodeURIComponent(state.map.id) + "/special-points",
        { method: "PUT", body: JSON.stringify(payload) });
      state.special = data.special || payload;
      updateSpecialUi();
      draw();
      toast(role === "start" ? "初始点已保存" : "卸货点已保存");
    } catch (error) {
      toast(error.message || "特殊点保存失败", true);
    }
  });

  $("#setStartBtn").onclick = () => {
    state.placing = "start";
    $("#specialHint").textContent = "现在点击地图上要设为初始点的位置。";
    toast("点击地图设置初始点");
  };
  $("#setUnloadBtn").onclick = () => {
    state.placing = "unload";
    $("#specialHint").textContent = "现在点击地图上要设为卸货点的位置。";
    toast("点击地图设置卸货点");
  };
  $("#clearSpecialBtn").onclick = async () => {
    if (!state.map) return;
    try {
      const data = await api("/api/maps/" + encodeURIComponent(state.map.id) + "/special-points",
        { method: "PUT", body: JSON.stringify({ start: null, unload: null }) });
      state.special = data.special || {};
      updateSpecialUi();
      draw();
      toast("特殊点已清除");
    } catch (error) {
      toast(error.message || "清除失败", true);
    }
  };

  $("#panelPasswordSave").onclick = async () => {
    const password = $("#panelPasswordInput").value.trim();
    if (password.length < 6) { toast("面板密码至少 6 位", true); return; }
    try {
      await api("/api/panel/password", { method: "POST", body: JSON.stringify({ password }) });
      $("#panelPasswordInput").value = "";
      toast("面板密码已更新");
    } catch (error) {
      toast(error.message || "保存失败", true);
    }
  };

  const pickupQrEnabled = $("#pickupQrEnabled");
  pickupQrEnabled.onchange = async () => {
    const enabled = pickupQrEnabled.checked;
    pickupQrEnabled.disabled = true;
    try {
      const saved = await api("/api/settings/pickup-qr", {
        method: "PUT", body: JSON.stringify({ enabled }),
      });
      pickupQrEnabled.checked = saved.enabled;
      toast(saved.enabled ? "已开启取货和巡逻二维码核验" : "已关闭取货和巡逻二维码核验");
    } catch (error) {
      pickupQrEnabled.checked = !enabled;
      toast(error.message, true);
    } finally {
      pickupQrEnabled.disabled = false;
    }
  };

  const stationAdmin = { list: [], jobs: [], points: [], editingId: null, draft: null, isNew: false };
  const STATION_PHASE_LABELS = {
    idle: "空闲", ready: "待呼叫", queued: "排队中", heading: "小车前往中",
    arrived: "已到达待确认", done: "已完成", aborted: "已中止", failed: "发起失败",
  };
  const STATION_ACTIVE_PHASES = ["queued", "navigating", "arrived"];

  function stationPointLabel(pointId) {
    const point = stationAdmin.points.find((item) => item.id === pointId);
    if (!point) return "未知停车点";
    return point.label ? point.name + "（" + point.label + "）" : point.name;
  }

  function stationPayload(station) {
    return {
      id: station.id, name: station.name, username: station.username, mode: station.mode,
      threshold: Number(station.threshold) || 0,
      cooldown_seconds: Number(station.cooldown_seconds) || 0,
      point_ids: station.point_ids || [], items: station.items || [],
    };
  }

  function stationPhaseText(station) {
    const job = station.active_job;
    if (job) return STATION_PHASE_LABELS[job.phase] || job.phase;
    if ((station.ready_points || []).length) return "待呼叫";
    return "空闲";
  }

  async function pollStations() {
    try {
      const payload = await api("/api/stations");
      stationAdmin.list = payload.stations || [];
      stationAdmin.jobs = payload.jobs || [];
      stationAdmin.points = payload.points || [];
      $("#connectionDot").className = "dot online";
      $("#connectionText").textContent = "已连接";
      renderStationList();
      renderStationJobs();
    } catch (_) {
      $("#connectionDot").className = "dot off";
      $("#connectionText").textContent = "连接断开";
    }
  }

  function renderStationList() {
    $("#stationCount").textContent = stationAdmin.list.length + " 个工位";
    const list = $("#stationList");
    list.replaceChildren();
    stationAdmin.list.forEach((station) => {
      const row = document.createElement("button");
      row.type = "button";
      row.className = "station-row";
      if (station.id === stationAdmin.editingId) row.classList.add("active");
      row.innerHTML = `<div class="station-copy"><strong></strong><span></span></div><span class="station-mode"></span>`;
      const summary = (station.items || [])
        .map((item) => item.name + " " + item.count + (item.threshold > 0 ? "/" + item.threshold : "")).join("、");
      const points = (station.point_ids || []).map(stationPointLabel);
      row.querySelector("strong").textContent = station.name;
      row.querySelector(".station-copy span").textContent =
        (points.length ? points.join("、") : "未绑定停车点") + " · " + (summary || "无物品") + " · " + stationPhaseText(station);
      row.querySelector(".station-mode").textContent = station.mode === "auto" ? "自动" : "手动";
      row.addEventListener("click", () => openStationEditor(station.id));
      list.appendChild(row);
    });
    $("#stationEmpty").classList.toggle("hidden", stationAdmin.list.length > 0);
  }

  function renderStationJobs() {
    const container = $("#stationJobs");
    const active = stationAdmin.jobs.filter((job) => STATION_ACTIVE_PHASES.includes(job.phase));
    container.replaceChildren();
    active.forEach((job) => {
      const row = document.createElement("div");
      row.className = "station-job";
      row.innerHTML = `<div class="station-copy"><strong></strong><span></span></div><div class="station-job-actions"></div>`;
      row.querySelector("strong").textContent = job.station_names.join("、") + " → " + job.point_name;
      row.querySelector(".station-copy span").textContent =
        (STATION_PHASE_LABELS[job.phase] || job.phase) + " · " + (job.message || "")
        + (job.notice ? " · " + job.notice : "");
      const actions = row.querySelector(".station-job-actions");
      const complete = document.createElement("button");
      complete.type = "button";
      complete.className = "quiet-button";
      complete.textContent = "强制完成";
      complete.disabled = job.phase !== "arrived";
      complete.addEventListener("click", () => stationJobAction("complete", job.id));
      const cancel = document.createElement("button");
      cancel.type = "button";
      cancel.className = "quiet-button";
      cancel.textContent = "取消";
      cancel.addEventListener("click", () => stationJobAction("cancel", job.id));
      actions.append(complete, cancel);
      container.appendChild(row);
    });
    $("#jobsEmpty").classList.toggle("hidden", active.length > 0);
  }

  async function stationJobAction(action, jobId) {
    try {
      await api("/api/station/jobs/" + action, { method: "POST", body: JSON.stringify({ job_id: jobId }) });
      toast(action === "complete" ? "已强制完成该叫车作业" : "已取消该叫车作业");
      await pollStations();
    } catch (error) { toast(error.message, true); }
  }

  function openStationEditor(stationId) {
    const station = stationAdmin.list.find((item) => item.id === stationId) || null;
    stationAdmin.isNew = !station;
    stationAdmin.editingId = station ? station.id : null;
    stationAdmin.draft = station
      ? {
        id: station.id, name: station.name, username: station.username, mode: station.mode,
        threshold: station.threshold, cooldown_seconds: station.cooldown_seconds,
        point_ids: [...(station.point_ids || [])],
        items: (station.items || []).map((item) => ({ ...item })),
      }
      : {
        id: "station-" + Date.now(), name: "", username: "", mode: "manual",
        threshold: 0, cooldown_seconds: 30, point_ids: [], items: [],
      };
    renderStationEditor();
    $("#stationEditor").classList.remove("hidden");
    renderStationList();
  }

  function closeStationEditor() {
    stationAdmin.draft = null;
    stationAdmin.editingId = null;
    $("#stationEditor").classList.add("hidden");
    renderStationList();
  }

  function renderStationEditor() {
    const draft = stationAdmin.draft;
    if (!draft) return;
    $("#stationEditorTitle").textContent = stationAdmin.isNew
      ? "新建工位" : "工位设置 · " + (draft.name || "");
    $("#stationNameInput").value = draft.name;
    $("#stationUsernameInput").value = draft.username;
    $("#stationPasswordInput").value = "";
    $("#stationModeInput").value = draft.mode;
    $("#stationCooldownInput").value = draft.cooldown_seconds;
    $("#stationThresholdInput").value = draft.threshold;
    $("#stationDeleteButton").classList.toggle("hidden", stationAdmin.isNew);

    const container = $("#stationPointsInput");
    container.replaceChildren();
    if (!stationAdmin.points.length) {
      const empty = document.createElement("span");
      empty.className = "station-item-empty";
      empty.textContent = "还没有停车点：请先在地图上添加停车点并保存路线";
      container.appendChild(empty);
    }
    stationAdmin.points.forEach((point) => {
      const label = document.createElement("label");
      label.className = "check";
      const input = document.createElement("input");
      input.type = "checkbox";
      input.checked = draft.point_ids.includes(point.id);
      input.addEventListener("change", () => {
        draft.point_ids = input.checked
          ? [...draft.point_ids, point.id]
          : draft.point_ids.filter((value) => value !== point.id);
      });
      const span = document.createElement("span");
      span.textContent = point.label ? point.name + "（" + point.label + "）" : point.name;
      label.append(input, span);
      container.appendChild(label);
    });

    const items = $("#stationItemList");
    items.replaceChildren();
    if (!draft.items.length) {
      const empty = document.createElement("div");
      empty.className = "station-item-empty";
      empty.textContent = "还没有物品，点“添加物品”";
      items.appendChild(empty);
    }
    draft.items.forEach((item, index) => {
      const row = document.createElement("div");
      row.className = "station-item-card";
      row.innerHTML = `
        <div class="station-item-head">
          <input class="item-name" maxlength="60" placeholder="物品名称（必填）">
          <button type="button" class="danger-icon" title="删除物品">×</button>
        </div>
        <div class="station-item-fields">
          <label class="station-item-field"><span>目标阈值</span>
            <input class="item-threshold" type="number" min="0" max="1000000" placeholder="0"></label>
          <label class="station-item-field"><span>当前计数</span>
            <input class="item-count" type="number" min="0" max="1000000" placeholder="0"></label>
        </div>
        <label class="station-item-field"><span>该物品的停车点</span>
          <select class="item-point"></select></label>
        <p class="station-item-note"></p>`;
      const nameInput = row.querySelector(".item-name");
      const thresholdInput = row.querySelector(".item-threshold");
      const countInput = row.querySelector(".item-count");
      const pointSelect = row.querySelector(".item-point");
      nameInput.value = item.name || "";
      thresholdInput.value = item.threshold || 0;
      countInput.value = item.count || 0;
      pointSelect.add(new Option("跟随工位停车点", ""));
      draft.point_ids.forEach((pointId) => {
        pointSelect.add(new Option(stationPointLabel(pointId), pointId));
      });
      pointSelect.value = item.point_id || "";
      const note = row.querySelector(".station-item-note");
      const refreshNote = () => {
        const target = item.point_id ? stationPointLabel(item.point_id) : "跟随工位停车点";
        const threshold = item.threshold || 0;
        note.textContent = threshold > 0
          ? "计数达到 " + threshold + " 时触发叫车 · 前往 " + target
          : "不单独触发，只按工位总阈值 · 前往 " + target;
      };
      nameInput.addEventListener("input", () => { item.name = nameInput.value; });
      thresholdInput.addEventListener("input", () => {
        item.threshold = Math.max(0, Number(thresholdInput.value) || 0);
        refreshNote();
      });
      countInput.addEventListener("input", () => {
        item.count = Math.max(0, Number(countInput.value) || 0);
      });
      pointSelect.addEventListener("change", () => { item.point_id = pointSelect.value; refreshNote(); });
      refreshNote();
      row.querySelector(".danger-icon").addEventListener("click", () => {
        draft.items.splice(index, 1);
        renderStationEditor();
      });
      items.appendChild(row);
    });
  }

  async function saveStation() {
    const draft = stationAdmin.draft;
    if (!draft) return;
    if (!draft.name.trim()) { toast("请填写工位名称", true); return; }
    if (!draft.username.trim()) { toast("请填写登录账号", true); return; }
    const payload = stationPayload(draft);
    const password = $("#stationPasswordInput").value;
    if (password) payload.password = password;
    const list = stationAdmin.list
      .filter((station) => station.id !== draft.id)
      .map(stationPayload);
    list.push(payload);
    try {
      const result = await api("/api/stations", { method: "PUT", body: JSON.stringify({ stations: list }) });
      stationAdmin.isNew = false;
      stationAdmin.editingId = payload.id;
      stationAdmin.list = result.stations || [];
      renderStationList();
      await pollStations();
      toast(password ? "工位已保存，该工位需重新登录" : "工位已保存");
    } catch (error) { toast(error.message, true); }
  }

  async function deleteStation() {
    const draft = stationAdmin.draft;
    if (!draft) return;
    const confirmed = await showModal({
      title: "删除工位",
      message: "确认删除工位“" + draft.name + "”？该工位账号会立即失效。",
      actions: [
        { label: "取消", value: false },
        { label: "删除", value: true, style: "danger-button" },
      ],
    });
    if (!confirmed) return;
    const list = stationAdmin.list
      .filter((station) => station.id !== draft.id)
      .map(stationPayload);
    try {
      await api("/api/stations", { method: "PUT", body: JSON.stringify({ stations: list }) });
      toast("工位已删除");
      closeStationEditor();
      await pollStations();
    } catch (error) { toast(error.message, true); }
  }

  $("#stationAddButton").addEventListener("click", () => openStationEditor(null));
  $("#stationEditorClose").addEventListener("click", closeStationEditor);
  $("#stationSaveButton").addEventListener("click", saveStation);
  $("#stationDeleteButton").addEventListener("click", deleteStation);
  $("#stationItemAdd").addEventListener("click", () => {
    if (!stationAdmin.draft) return;
    stationAdmin.draft.items.push({
      id: "item-" + Date.now(), name: "", count: 0, threshold: 0, point_id: "",
    });
    renderStationEditor();
  });
  $("#stationNameInput").addEventListener("input", (event) => {
    if (stationAdmin.draft) stationAdmin.draft.name = event.target.value;
  });
  $("#stationUsernameInput").addEventListener("input", (event) => {
    if (stationAdmin.draft) stationAdmin.draft.username = event.target.value;
  });
  $("#stationModeInput").addEventListener("change", (event) => {
    if (stationAdmin.draft) stationAdmin.draft.mode = event.target.value;
  });
  $("#stationCooldownInput").addEventListener("input", (event) => {
    if (stationAdmin.draft) {
      stationAdmin.draft.cooldown_seconds = Math.max(0, Number(event.target.value) || 0);
    }
  });
  $("#stationThresholdInput").addEventListener("input", (event) => {
    if (stationAdmin.draft) {
      stationAdmin.draft.threshold = Math.max(0, Number(event.target.value) || 0);
    }
  });

  const AUTH_RESULT_LABELS = { success: "成功", failure: "失败", locked: "锁定", unlock: "解锁" };
  const authState = { events: [], locks: [], policy: null };

  function formatDuration(seconds) {
    const total = Math.max(0, Math.round(Number(seconds) || 0));
    const minutes = Math.floor(total / 60);
    return minutes > 0 ? minutes + " 分 " + (total % 60) + " 秒" : total + " 秒";
  }

  async function pollAuth() {
    try {
      const payload = await api("/api/auth/events");
      authState.events = payload.events || [];
      authState.locks = payload.locks || [];
      authState.policy = payload.policy || null;
      renderAuthSecurity();
    } catch (_) {}
  }

  function renderAuthSecurity() {
    const policy = authState.policy || {};
    $("#authPolicy").textContent = policy.min_password_length
      ? "密码≥" + policy.min_password_length + "位 · 失败" + policy.max_failures + "次锁"
        + Math.round((policy.base_lock_seconds || 0) / 60) + "分钟" : "--";
    const locks = authState.locks || [];
    const lockBox = $("#authLocks");
    lockBox.replaceChildren();
    locks.forEach((lock) => {
      const row = document.createElement("div");
      row.className = "auth-lock";
      row.innerHTML = `<div class="station-copy"><strong></strong><span></span></div><button type="button" class="quiet-button">解锁</button>`;
      row.querySelector("strong").textContent =
        (lock.scope === "user" ? "账号 " : "来源 IP ") + lock.target;
      row.querySelector("span").textContent = "已锁定，还需 " + formatDuration(lock.remaining_seconds);
      row.querySelector("button").addEventListener("click", () => unlockLogin(lock));
      lockBox.appendChild(row);
    });
    lockBox.classList.toggle("hidden", locks.length === 0);
    const box = $("#authEvents");
    box.replaceChildren();
    const recent = (authState.events || []).slice(0, 12);
    if (!recent.length) {
      const empty = document.createElement("div");
      empty.className = "station-item-empty";
      empty.textContent = "暂无登录记录";
      box.appendChild(empty);
      return;
    }
    recent.forEach((event) => {
      const row = document.createElement("div");
      row.className = "auth-event";
      row.dataset.result = event.result;
      row.innerHTML = `<span class="auth-time"></span><span class="auth-result"></span>
        <span class="auth-who"></span><span class="auth-detail"></span>`;
      row.querySelector(".auth-time").textContent =
        new Date((event.at || 0) * 1000).toLocaleTimeString();
      row.querySelector(".auth-result").textContent =
        AUTH_RESULT_LABELS[event.result] || event.result;
      row.querySelector(".auth-who").textContent =
        (event.username || "-") + (event.ip ? " @" + event.ip : "");
      row.querySelector(".auth-detail").textContent = event.detail || "";
      box.appendChild(row);
    });
  }

  async function unlockLogin(lock) {
    const body = lock.scope === "user" ? { username: lock.target } : { ip: lock.target };
    try {
      await api("/api/auth/unlock", { method: "POST", body: JSON.stringify(body) });
      toast("已解锁 " + lock.target);
      await pollAuth();
    } catch (error) { toast(error.message, true); }
  }

  $("#mapSelect").onchange = async (event) => {
    try { await loadMap(event.target.value); }
    catch (error) { toast(error.message, true); }
  };

  async function initialize() {
    if (!authToken) requireAuth();
    api("/api/settings/pickup-qr").then(({ enabled }) => {
      pickupQrEnabled.checked = enabled;
      pickupQrEnabled.disabled = false;
    }).catch(() => {});
    try {
      const [mapsPayload, stackPayload] = await Promise.all([api("/api/maps"), api("/api/stack")]);
      state.maps = mapsPayload.maps;
      state.activeMap = (stackPayload.stack || {}).active_map || null;
      const select = $("#mapSelect");
      select.replaceChildren();
      state.maps.forEach((map) => select.add(new Option(map.name, map.id)));
      if (state.maps.length) {
        const preferred = state.maps.find((map) => map.id === state.activeMap)
          ? state.activeMap : state.maps[0].id;
        select.value = preferred;
        await loadMap(preferred);
      } else {
        $("#specialEmpty").textContent = "未找到可用的 YAML/PGM 地图";
      }
    } catch (error) {
      $("#specialEmpty").textContent = "无法连接服务";
      toast(error.message, true);
    }
    await pollStations();
    await pollAuth();
    setInterval(() => { pollStations(); pollAuth(); }, 3000);
  }

  initialize();
})();
