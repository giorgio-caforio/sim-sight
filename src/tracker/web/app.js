"use strict";

const { t, applyTranslations, getLanguage } = window.SimSightI18n;

const AXES_META = [
  { key: "yaw", labelKey: "axis_yaw", max: 80 },
  { key: "pitch", labelKey: "axis_pitch", max: 50 },
  { key: "roll", labelKey: "axis_roll", max: 35 },
  { key: "x", labelKey: "axis_x", max: 30 },
  { key: "y", labelKey: "axis_y", max: 20 },
  { key: "z", labelKey: "axis_z", max: 30 },
];

let appConfig = null;
let latestTelemetry = null;
let selectedAxis = "yaw";
let previewEnabled = true;
let saveTimer = null;
let wizardCancelled = false;
let wizardBriefingResolve = null;

const el = (id) => document.getElementById(id);

async function apiJson(url, options = {}) {
  const res = await fetch(url, {
    headers: { "Content-Type": "application/json" },
    ...options,
  });
  if (!res.ok) {
    const err = await res.text();
    throw new Error(err || `HTTP ${res.status}`);
  }
  return res.json();
}

function initTabs() {
  document.querySelectorAll(".tab").forEach((btn) => {
    btn.addEventListener("click", () => {
      document.querySelectorAll(".tab").forEach((b) => b.classList.remove("active"));
      document.querySelectorAll(".tab-panel").forEach((p) => p.classList.remove("active"));
      btn.classList.add("active");
      el(`tab-${btn.dataset.tab}`).classList.add("active");
      if (btn.dataset.tab === "curves") drawCurveCanvas();
    });
  });
}

function buildAxesBars() {
  const host = el("axesBars");
  host.innerHTML = AXES_META.map(
    (a) => `
    <div class="axis-bar-row">
      <span data-i18n="${a.labelKey}">${t(a.labelKey)}</span>
      <div class="axis-track">
        <div class="axis-center-line"></div>
        <div id="bar_${a.key}" class="axis-fill" style="left:50%;width:0%"></div>
      </div>
      <span id="val_out_${a.key}" class="axis-val">0.0</span>
    </div>`
  ).join("");
}

function refreshDynamicLanguageUI() {
  el("btnTogglePreview").textContent = previewEnabled ? t("btn_preview_off") : t("btn_preview_on");
  if (appConfig) syncControlsFromConfig();
  if (latestTelemetry) updateTelemetryUI(latestTelemetry);
}

function applyStatusPayload(status) {
  appConfig = status.config;
  latestTelemetry = status.telemetry;

  // Profiles
  const sel = el("profileSelect");
  sel.innerHTML = status.profiles
    .map((p) => `<option value="${p}" ${p === status.active_profile ? "selected" : ""}>${p}</option>`)
    .join("");

  // Hotkey badges
  el("lblHotkeyRecenter").textContent = status.hotkey_labels.recenter || appConfig.hotkeys.recenter_binding;
  el("lblHotkeyPause").textContent = status.hotkey_labels.pause || appConfig.hotkeys.pause_binding;

  syncControlsFromConfig();
  updateTelemetryUI(latestTelemetry);
  drawCurveCanvas();
}

function syncControlsFromConfig() {
  if (!appConfig) return;
  const c = appConfig;

  // Calibration
  el("cal_auto_startup").checked = c.calibration.auto_calibrate_on_startup;
  el("cal_audio_beep").checked = c.calibration.audio_beep;
  el("cal_duration").value = c.calibration.startup_duration_s;
  el("val_cal_duration").textContent = Number(c.calibration.startup_duration_s).toFixed(1);
  el("cal_stab_deg").value = c.calibration.stability_deg_threshold;
  el("val_cal_stab_deg").textContent = Number(c.calibration.stability_deg_threshold).toFixed(1);
  el("cam_pitch_off").value = c.calibration.camera_pitch_offset_deg;
  el("val_cam_pitch_off").textContent = Number(c.calibration.camera_pitch_offset_deg).toFixed(1);
  el("cam_yaw_off").value = c.calibration.camera_yaw_offset_deg;
  el("val_cam_yaw_off").textContent = Number(c.calibration.camera_yaw_offset_deg).toFixed(1);
  el("cal_fov_h").value = c.calibration.calib_screen_fov_h_deg;
  el("val_fov_h").textContent = Math.round(c.calibration.calib_screen_fov_h_deg);
  el("cal_fov_v").value = c.calibration.calib_screen_fov_v_deg;
  el("val_fov_v").textContent = Math.round(c.calibration.calib_screen_fov_v_deg);
  el("gazeMatrixPreview").textContent = c.calibration.gaze_matrix
    ? t("gaze_matrix_active", { matrix: JSON.stringify(c.calibration.gaze_matrix) })
    : t("gaze_matrix_none");

  // Camera
  el("cam_device").value = String(c.camera.device_index);
  el("cam_res").value = `${c.camera.width}x${c.camera.height}`;
  el("cam_fps").value = String(c.camera.fps);
  el("cam_flip").checked = c.camera.flip_horizontal;
  el("cam_auto_exp").checked = c.camera.auto_exposure;
  el("cam_exposure").value = c.camera.exposure;
  el("val_cam_exp").textContent = Number(c.camera.exposure).toFixed(1);
  el("cam_exposure").disabled = c.camera.auto_exposure;
  el("cam_gain").value = c.camera.gain;
  el("val_cam_gain").textContent = Math.round(c.camera.gain);

  // Filters
  const f = c.filters;
  el("flt_eye_inv_yaw").checked = Boolean(f.eye_invert_yaw);
  el("inv_eye_yaw").checked = Boolean(f.eye_invert_yaw);
  el("flt_eye_inv_pitch").checked = Boolean(f.eye_invert_pitch);
  el("inv_eye_pitch").checked = Boolean(f.eye_invert_pitch);
  el("flt_head_cutoff").value = f.head_min_cutoff;
  el("val_head_cutoff").textContent = Number(f.head_min_cutoff).toFixed(2);
  el("flt_head_beta").value = f.head_beta;
  el("val_head_beta").textContent = Number(f.head_beta).toFixed(3);
  el("flt_eye_cutoff").value = f.eye_min_cutoff;
  el("val_eye_cutoff").textContent = Number(f.eye_min_cutoff).toFixed(2);
  el("flt_eye_beta").value = f.eye_beta;
  el("val_eye_beta").textContent = Number(f.eye_beta).toFixed(3);
  el("flt_face_loss").value = f.face_loss_return_s;
  el("val_face_loss").textContent = Number(f.face_loss_return_s).toFixed(1);
  el("flt_eye_dz").value = f.eye_deadzone_deg;
  el("val_eye_dz").textContent = Number(f.eye_deadzone_deg).toFixed(2);
  el("flt_eye_wy").value = f.eye_yaw_weight;
  el("val_eye_wy").textContent = Number(f.eye_yaw_weight).toFixed(2);
  el("flt_eye_wp").value = f.eye_pitch_weight;
  el("val_eye_wp").textContent = Number(f.eye_pitch_weight).toFixed(2);
  el("flt_eye_max_y").value = f.eye_max_yaw_deg;
  el("val_eye_max_y").textContent = Number(f.eye_max_yaw_deg).toFixed(1);
  el("flt_eye_max_p").value = f.eye_max_pitch_deg;
  el("val_eye_max_p").textContent = Number(f.eye_max_pitch_deg).toFixed(1);
  el("flt_blink_ratio").value = f.blink_ear_ratio_threshold;
  el("val_blink_ratio").textContent = Number(f.blink_ear_ratio_threshold).toFixed(2);
  el("flt_blink_hold").value = f.blink_hold_ms;
  el("val_blink_hold").textContent = String(f.blink_hold_ms);

  // Outputs
  el("out_udp_enabled").checked = c.output.opentrack_udp_enabled;
  el("out_udp_host").value = c.output.opentrack_host;
  el("out_udp_port").value = c.output.opentrack_port;
  el("out_ft_enabled").checked = c.output.freetrack_shm_enabled;

  // Interpolation
  const interp = c.interpolation || { mode: "spring", target_rate_hz: 240, smooth_time_ms: 28, prediction_ms: 4.0 };
  el("interp_mode").value = interp.mode;
  const rateSel = el("interp_rate");
  const rateVal = String(interp.target_rate_hz);
  if (!Array.from(rateSel.options).some((opt) => opt.value === rateVal)) {
    const opt = document.createElement("option");
    opt.value = rateVal;
    opt.textContent = `${rateVal} Hz`;
    rateSel.appendChild(opt);
  }
  rateSel.value = rateVal;
  el("interp_smooth").value = interp.smooth_time_ms;
  el("val_interp_smooth").textContent = Math.round(interp.smooth_time_ms);
  el("interp_pred").value = interp.prediction_ms;
  el("val_interp_pred").textContent = Number(interp.prediction_ms).toFixed(1);
  updateInterpolationControlStates(interp.mode);

  AXES_META.forEach((a) => {
    el(`inv_head_${a.key}`).checked = Boolean(c.curves[a.key].invert);
  });
  syncSelectedAxisControls();
}

function updateInterpolationControlStates(mode) {
  el("interp_pred").disabled = mode !== "spring";
  el("interp_rate").disabled = mode === "off";
  el("interp_smooth").disabled = mode === "off";
}

function syncSelectedAxisControls() {
  if (!appConfig) return;
  const ax = appConfig.curves[selectedAxis];
  el("cur_enabled").checked = ax.enabled;
  el("cur_invert").checked = ax.invert;
  el("cur_gain").value = ax.gain;
  el("val_cur_gain").textContent = Number(ax.gain).toFixed(2);
  el("cur_exp").value = ax.exponent;
  el("val_cur_exp").textContent = Number(ax.exponent).toFixed(2);
  el("cur_dz").value = ax.deadzone;
  el("val_cur_dz").textContent = Number(ax.deadzone).toFixed(1);
  el("cur_max").value = ax.max_output;
  el("val_cur_max").textContent = Math.round(ax.max_output);
}

function scheduleConfigSave() {
  if (!appConfig) return;
  clearTimeout(saveTimer);
  saveTimer = setTimeout(async () => {
    try {
      const updated = await apiJson("/api/config", {
        method: "PUT",
        body: JSON.stringify(appConfig),
      });
      appConfig = updated.config;
    } catch (err) {
      console.error("Config save failed:", err);
    }
  }, 90);
}

function softDeadzoneC1(val, dz, kneeRatio = 0.5) {
  if (dz <= 0) return val;
  const absV = Math.abs(val);
  if (absV <= dz) return 0;
  const u = absV - dz;
  const knee = Math.max(1e-6, dz * kneeRatio);
  const mag = u < knee ? (u * u) / (2.0 * knee) : u - 0.5 * knee;
  return Math.sign(val) * mag;
}

function evalAxisCurve(val, cfg) {
  if (!cfg.enabled) return 0;
  const u = softDeadzoneC1(val, cfg.deadzone);
  if (u === 0) return 0;
  const norm = Math.min(Math.abs(u) / 25.0, 4.0);
  const curved = Math.sign(u) * (25.0 * Math.pow(norm, cfg.exponent)) * cfg.gain;
  const clamped = Math.max(-cfg.max_output, Math.min(cfg.max_output, curved));
  return clamped;
}

function drawCurveCanvas() {
  const canvas = el("curveCanvas");
  if (!canvas || !appConfig) return;
  const ctx = canvas.getContext("2d");
  const w = canvas.width;
  const h = canvas.height;
  const cfg = appConfig.curves[selectedAxis];
  const maxIn = 40.0;
  const maxOut = Math.max(10.0, cfg.max_output * 1.1);

  ctx.clearRect(0, 0, w, h);

  // Grid
  ctx.strokeStyle = "#1d273b";
  ctx.lineWidth = 1;
  for (let i = 1; i < 4; i++) {
    const gx = (w * i) / 4;
    const gy = (h * i) / 4;
    ctx.beginPath(); ctx.moveTo(gx, 0); ctx.lineTo(gx, h); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(0, gy); ctx.lineTo(w, gy); ctx.stroke();
  }
  ctx.strokeStyle = "#334463";
  ctx.beginPath(); ctx.moveTo(w / 2, 0); ctx.lineTo(w / 2, h); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(0, h / 2); ctx.lineTo(w, h / 2); ctx.stroke();

  const toX = (xin) => ((xin + maxIn) / (2 * maxIn)) * w;
  const toY = (yout) => h - ((yout + maxOut) / (2 * maxOut)) * h;

  // Curve line
  ctx.strokeStyle = "#22d3ee";
  ctx.lineWidth = 2.5;
  ctx.beginPath();
  for (let i = 0; i <= 80; i++) {
    const xin = -maxIn + (2 * maxIn * i) / 80;
    const yout = evalAxisCurve(xin, cfg);
    const px = toX(xin);
    const py = toY(yout);
    if (i === 0) ctx.moveTo(px, py);
    else ctx.lineTo(px, py);
  }
  ctx.stroke();

  // Live moving dot
  if (latestTelemetry && latestTelemetry.fused_input) {
    const curIn = Math.max(-maxIn, Math.min(maxIn, latestTelemetry.fused_input[selectedAxis] || 0));
    const curOut = latestTelemetry.output[selectedAxis] || 0;
    ctx.fillStyle = "#f59e0b";
    ctx.beginPath();
    ctx.arc(toX(curIn), toY(curOut), 6, 0, Math.PI * 2);
    ctx.fill();
  }
}

function drawCockpitReticle(t) {
  const canvas = el("cockpitCanvas");
  if (!canvas || !t) return;
  const ctx = canvas.getContext("2d");
  const w = canvas.width;
  const h = canvas.height;
  ctx.clearRect(0, 0, w, h);

  // Horizon grid
  ctx.strokeStyle = "#1e293b";
  ctx.lineWidth = 1;
  ctx.beginPath(); ctx.moveTo(w / 2, 0); ctx.lineTo(w / 2, h); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(0, h / 2); ctx.lineTo(w, h / 2); ctx.stroke();
  ctx.beginPath(); ctx.arc(w / 2, h / 2, 48, 0, Math.PI * 2); ctx.stroke();

  const out = t.output || {};
  const eye = t.eye_gaze || {};
  const hx = w / 2 + ((out.yaw || 0) / 75.0) * (w * 0.42);
  const hy = h / 2 - ((out.pitch || 0) / 45.0) * (h * 0.42);
  const ex = w / 2 + ((eye.yaw || 0) / 15.0) * (w * 0.25);
  const ey = h / 2 - ((eye.pitch || 0) / 12.0) * (h * 0.25);

  // Eye vector (amber)
  ctx.fillStyle = "#f59e0b";
  ctx.beginPath(); ctx.arc(ex, ey, 5, 0, Math.PI * 2); ctx.fill();

  // Final cockpit reticle (cyan)
  ctx.strokeStyle = "#22d3ee";
  ctx.lineWidth = 2.5;
  ctx.beginPath(); ctx.arc(hx, hy, 10, 0, Math.PI * 2); ctx.stroke();
  ctx.beginPath(); ctx.moveTo(hx - 15, hy); ctx.lineTo(hx + 15, hy); ctx.stroke();
}

function updateTelemetryUI(t) {
  if (!t) return;
  latestTelemetry = t;

  el("metricFps").textContent = Number((t.camera_fps ?? t.fps) || 0).toFixed(1);
  el("metricOutHz").textContent = `${Math.round(t.output_hz || 0)} Hz`;
  el("metricLatency").textContent = `${Number(t.loop_latency_ms || 0).toFixed(1)} ms`;

  const pill = el("statusPill");
  if (t.paused) {
    pill.textContent = t("status_paused");
    pill.className = "pill pill-warn";
  } else if (t.calibration_state === "AUTO_CALIBRATING") {
    pill.textContent = t("status_autocal", { pct: Math.round((t.calibration_progress || 0) * 100) });
    pill.className = "pill pill-warn";
  } else if (!t.face_detected) {
    pill.textContent = t("status_no_face");
    pill.className = "pill pill-err";
  } else {
    pill.textContent = t("status_tracking");
    pill.className = "pill pill-ok";
  }

  const blink = el("blinkPill");
  if (t.blink_active) {
    blink.textContent = t("blink_hold");
    blink.className = "pill pill-warn";
  } else {
    blink.textContent = t("blink_ok");
    blink.className = "pill pill-muted";
  }

  el("gazeCalStatus").textContent = t.gaze_calibrated ? t("gaze_5pt_ok") : t("gaze_default");
  el("gazeCalStatus").className = t.gaze_calibrated ? "pill pill-ok" : "pill pill-muted";

  const banner = el("autoCalBanner");
  if (t.calibration_state === "AUTO_CALIBRATING" && t.face_detected) {
    banner.classList.remove("hidden");
    el("autoCalSec").textContent = appConfig ? Number(appConfig.calibration.startup_duration_s).toFixed(1) : "1.5";
    el("autoCalBar").style.width = `${Math.round((t.calibration_progress || 0) * 100)}%`;
  } else {
    banner.classList.add("hidden");
  }

  el("lowFpsBanner").classList.toggle("hidden", !t.low_fps_auto_exposure_warn);
  el("gazeGainWarn").classList.toggle("hidden", !t.gaze_high_gain_warn);

  el("btnPause").textContent = t.paused ? t("btn_resume") : t("btn_pause");

  AXES_META.forEach((a) => {
    const val = (t.output && t.output[a.key]) || 0;
    const pct = Math.max(-50, Math.min(50, (val / a.max) * 50));
    const bar = el(`bar_${a.key}`);
    if (bar) {
      if (pct >= 0) {
        bar.style.left = "50%";
        bar.style.width = `${pct}%`;
      } else {
        bar.style.left = `${50 + pct}%`;
        bar.style.width = `${-pct}%`;
      }
      el(`val_out_${a.key}`).textContent = Number(val).toFixed(1);
    }
  });

  drawCockpitReticle(t);
  if (el("tab-curves").classList.contains("active")) {
    drawCurveCanvas();
  }
}

function connectWebSocket() {
  const proto = location.protocol === "https:" ? "wss:" : "ws:";
  const ws = new WebSocket(`${proto}//${location.host}/ws/telemetry`);
  ws.onmessage = (ev) => {
    try {
      updateTelemetryUI(JSON.parse(ev.data));
    } catch (_) {}
  };
  ws.onclose = () => {
    setTimeout(connectWebSocket, 1500);
  };
}

function bindEvents() {
  el("langSelect").addEventListener("change", (e) => {
    applyTranslations(e.target.value);
    refreshDynamicLanguageUI();
  });

  el("btnRecenter").addEventListener("click", async () => {
    const res = await apiJson("/api/recenter", { method: "POST" });
    updateTelemetryUI(res.telemetry);
  });

  el("btnPause").addEventListener("click", async () => {
    const res = await apiJson("/api/pause", { method: "POST" });
    updateTelemetryUI(res.telemetry);
  });

  el("btnAutoCalNow").addEventListener("click", async () => {
    const res = await apiJson("/api/autocalibrate", { method: "POST" });
    updateTelemetryUI(res.telemetry);
  });

  el("btnFixAutoExp").addEventListener("click", () => {
    if (!appConfig) return;
    appConfig.camera.auto_exposure = false;
    syncControlsFromConfig();
    scheduleConfigSave();
    el("lowFpsBanner").classList.add("hidden");
  });

  el("btnTogglePreview").addEventListener("click", () => {
    previewEnabled = !previewEnabled;
    const img = el("videoFeed");
    const off = el("videoOffPlaceholder");
    if (previewEnabled) {
      img.src = `/api/video.mjpg?t=${Date.now()}`;
      img.classList.remove("hidden");
      off.classList.add("hidden");
      el("btnTogglePreview").textContent = t("btn_preview_off");
    } else {
      img.src = "";
      img.classList.add("hidden");
      off.classList.remove("hidden");
      el("btnTogglePreview").textContent = t("btn_preview_on");
    }
  });

  // Profiles
  el("profileSelect").addEventListener("change", async (e) => {
    applyStatusPayload(await apiJson(`/api/profiles/${encodeURIComponent(e.target.value)}/load`, { method: "POST" }));
  });
  el("btnNewProfile").addEventListener("click", async () => {
    const name = prompt(t("prompt_new_profile"));
    if (!name) return;
    applyStatusPayload(await apiJson(`/api/profiles/${encodeURIComponent(name)}/save`, { method: "POST" }));
  });
  el("btnDelProfile").addEventListener("click", async () => {
    const name = el("profileSelect").value;
    if (name === "default") return alert(t("alert_del_default"));
    if (!confirm(t("confirm_del_profile", { name }))) return;
    applyStatusPayload(await apiJson(`/api/profiles/${encodeURIComponent(name)}`, { method: "DELETE" }));
  });

  // Presets
  document.querySelectorAll(".preset-btn").forEach((btn) => {
    btn.addEventListener("click", async () => {
      applyStatusPayload(await apiJson(`/api/preset/${btn.dataset.preset}`, { method: "POST" }));
    });
  });

  // Axis selector
  document.querySelectorAll(".axis-btn").forEach((btn) => {
    btn.addEventListener("click", () => {
      document.querySelectorAll(".axis-btn").forEach((b) => b.classList.remove("active"));
      btn.classList.add("active");
      selectedAxis = btn.dataset.axis;
      syncSelectedAxisControls();
      drawCurveCanvas();
    });
  });

  // Cameras scan
  el("btnScanCams").addEventListener("click", async () => {
    const data = await apiJson("/api/cameras");
    const sel = el("cam_device");
    if (data.cameras && data.cameras.length > 0) {
      sel.innerHTML = data.cameras
        .map((c) => `<option value="${c.index}">${c.name} (${c.width}x${c.height})</option>`)
        .join("");
      sel.value = String(appConfig.camera.device_index);
    }
  });

  // Hotkey learning
  async function learnHotkey(action) {
    const box = el("learnStatus");
    box.classList.remove("hidden");
    box.textContent = t("learn_listening");
    const res = await apiJson("/api/hotkeys/learn", {
      method: "POST",
      body: JSON.stringify({ action, timeout_s: 5.0 }),
    });
    if (res.captured && res.status) {
      box.textContent = t("learn_assigned", { label: res.label, binding: res.binding });
      applyStatusPayload(res.status);
    } else {
      box.textContent = t("learn_timeout");
    }
  }
  el("btnLearnRecenter").addEventListener("click", () => learnHotkey("recenter"));
  el("btnLearnPause").addEventListener("click", () => learnHotkey("pause"));

  // Config bindings
  const bindNum = (id, pathFn, labelId, fmt = (v) => v) => {
    el(id).addEventListener("input", (e) => {
      const val = parseFloat(e.target.value);
      if (labelId) el(labelId).textContent = fmt(val);
      pathFn(val);
      scheduleConfigSave();
      drawCurveCanvas();
    });
  };
  const bindBool = (id, pathFn, extra = null) => {
    el(id).addEventListener("change", (e) => {
      pathFn(e.target.checked);
      if (extra) extra(e.target.checked);
      scheduleConfigSave();
      drawCurveCanvas();
    });
  };

  bindBool("cal_auto_startup", (v) => (appConfig.calibration.auto_calibrate_on_startup = v));
  bindBool("cal_audio_beep", (v) => (appConfig.calibration.audio_beep = v));
  bindNum("cal_duration", (v) => (appConfig.calibration.startup_duration_s = v), "val_cal_duration", (v) => v.toFixed(1));
  bindNum("cal_stab_deg", (v) => (appConfig.calibration.stability_deg_threshold = v), "val_cal_stab_deg", (v) => v.toFixed(1));
  bindNum("cam_pitch_off", (v) => (appConfig.calibration.camera_pitch_offset_deg = v), "val_cam_pitch_off", (v) => v.toFixed(1));
  bindNum("cam_yaw_off", (v) => (appConfig.calibration.camera_yaw_offset_deg = v), "val_cam_yaw_off", (v) => v.toFixed(1));
  bindNum("cal_fov_h", (v) => (appConfig.calibration.calib_screen_fov_h_deg = v), "val_fov_h", (v) => Math.round(v));
  bindNum("cal_fov_v", (v) => (appConfig.calibration.calib_screen_fov_v_deg = v), "val_fov_v", (v) => Math.round(v));

  el("cam_device").addEventListener("change", (e) => { appConfig.camera.device_index = parseInt(e.target.value, 10); scheduleConfigSave(); });
  el("cam_res").addEventListener("change", (e) => {
    const [w, h] = e.target.value.split("x").map(Number);
    appConfig.camera.width = w; appConfig.camera.height = h;
    scheduleConfigSave();
  });
  el("cam_fps").addEventListener("change", (e) => { appConfig.camera.fps = parseInt(e.target.value, 10); scheduleConfigSave(); });
  bindBool("cam_flip", (v) => (appConfig.camera.flip_horizontal = v));
  bindBool("cam_auto_exp", (v) => (appConfig.camera.auto_exposure = v), (v) => (el("cam_exposure").disabled = v));
  bindNum("cam_exposure", (v) => (appConfig.camera.exposure = v), "val_cam_exp", (v) => v.toFixed(1));
  bindNum("cam_gain", (v) => (appConfig.camera.gain = v), "val_cam_gain", (v) => Math.round(v));

  const setEyeInvYaw = (v) => {
    appConfig.filters.eye_invert_yaw = v;
    el("flt_eye_inv_yaw").checked = v;
    el("inv_eye_yaw").checked = v;
  };
  const setEyeInvPitch = (v) => {
    appConfig.filters.eye_invert_pitch = v;
    el("flt_eye_inv_pitch").checked = v;
    el("inv_eye_pitch").checked = v;
  };
  bindBool("flt_eye_inv_yaw", setEyeInvYaw);
  bindBool("inv_eye_yaw", setEyeInvYaw);
  bindBool("flt_eye_inv_pitch", setEyeInvPitch);
  bindBool("inv_eye_pitch", setEyeInvPitch);
  bindNum("flt_head_cutoff", (v) => (appConfig.filters.head_min_cutoff = v), "val_head_cutoff", (v) => v.toFixed(2));
  bindNum("flt_head_beta", (v) => (appConfig.filters.head_beta = v), "val_head_beta", (v) => v.toFixed(3));
  bindNum("flt_eye_cutoff", (v) => (appConfig.filters.eye_min_cutoff = v), "val_eye_cutoff", (v) => v.toFixed(2));
  bindNum("flt_eye_beta", (v) => (appConfig.filters.eye_beta = v), "val_eye_beta", (v) => v.toFixed(3));
  bindNum("flt_face_loss", (v) => (appConfig.filters.face_loss_return_s = v), "val_face_loss", (v) => v.toFixed(1));
  bindNum("flt_eye_dz", (v) => (appConfig.filters.eye_deadzone_deg = v), "val_eye_dz", (v) => v.toFixed(2));
  bindNum("flt_eye_wy", (v) => (appConfig.filters.eye_yaw_weight = v), "val_eye_wy", (v) => v.toFixed(2));
  bindNum("flt_eye_wp", (v) => (appConfig.filters.eye_pitch_weight = v), "val_eye_wp", (v) => v.toFixed(2));
  bindNum("flt_eye_max_y", (v) => (appConfig.filters.eye_max_yaw_deg = v), "val_eye_max_y", (v) => v.toFixed(1));
  bindNum("flt_eye_max_p", (v) => (appConfig.filters.eye_max_pitch_deg = v), "val_eye_max_p", (v) => v.toFixed(1));
  bindNum("flt_blink_ratio", (v) => (appConfig.filters.blink_ear_ratio_threshold = v), "val_blink_ratio", (v) => v.toFixed(2));
  bindNum("flt_blink_hold", (v) => (appConfig.filters.blink_hold_ms = Math.round(v)), "val_blink_hold", (v) => Math.round(v));

  el("interp_mode").addEventListener("change", (e) => {
    appConfig.interpolation.mode = e.target.value;
    updateInterpolationControlStates(e.target.value);
    scheduleConfigSave();
  });
  el("interp_rate").addEventListener("change", (e) => {
    appConfig.interpolation.target_rate_hz = parseInt(e.target.value, 10);
    scheduleConfigSave();
  });
  bindNum("interp_smooth", (v) => (appConfig.interpolation.smooth_time_ms = v), "val_interp_smooth", (v) => Math.round(v));
  bindNum("interp_pred", (v) => (appConfig.interpolation.prediction_ms = v), "val_interp_pred", (v) => v.toFixed(1));

  bindBool("cur_enabled", (v) => (appConfig.curves[selectedAxis].enabled = v));
  bindBool("cur_invert", (v) => {
    appConfig.curves[selectedAxis].invert = v;
    el(`inv_head_${selectedAxis}`).checked = v;
  });
  AXES_META.forEach((a) => {
    bindBool(`inv_head_${a.key}`, (v) => {
      appConfig.curves[a.key].invert = v;
      if (selectedAxis === a.key) {
        el("cur_invert").checked = v;
      }
    });
  });
  bindNum("cur_gain", (v) => (appConfig.curves[selectedAxis].gain = v), "val_cur_gain", (v) => v.toFixed(2));
  bindNum("cur_exp", (v) => (appConfig.curves[selectedAxis].exponent = v), "val_cur_exp", (v) => v.toFixed(2));
  bindNum("cur_dz", (v) => (appConfig.curves[selectedAxis].deadzone = v), "val_cur_dz", (v) => v.toFixed(1));
  bindNum("cur_max", (v) => (appConfig.curves[selectedAxis].max_output = v), "val_cur_max", (v) => Math.round(v));

  bindBool("out_udp_enabled", (v) => (appConfig.output.opentrack_udp_enabled = v));
  el("out_udp_host").addEventListener("change", (e) => { appConfig.output.opentrack_host = e.target.value.trim(); scheduleConfigSave(); });
  el("out_udp_port").addEventListener("change", (e) => { appConfig.output.opentrack_port = parseInt(e.target.value, 10); scheduleConfigSave(); });
  bindBool("out_ft_enabled", (v) => (appConfig.output.freetrack_shm_enabled = v));

  // 5-Point Wizard
  el("btnReset5Pt").addEventListener("click", async () => {
    applyStatusPayload(await apiJson("/api/calibration/5point/reset", { method: "POST" }));
  });
  el("btnStartWizard").addEventListener("click", start5PointWizard);
  el("btnCancelBriefing").addEventListener("click", () => { wizardCancelled = true; closeWizard(); });
  el("btnCancelWizard").addEventListener("click", () => { wizardCancelled = true; closeWizard(); });
  document.addEventListener("keydown", (e) => {
    if (e.key === "Escape" && !el("wizardOverlay").classList.contains("hidden")) {
      wizardCancelled = true;
      closeWizard();
    }
  });
}

function closeWizard() {
  el("wizardOverlay").classList.add("hidden");
  if (wizardBriefingResolve) {
    const resolve = wizardBriefingResolve;
    wizardBriefingResolve = null;
    resolve(false);
  }
  if (document.fullscreenElement) {
    document.exitFullscreen().catch(() => {});
  }
}

function waitForWizardBriefing() {
  return new Promise((resolve) => {
    const btnBegin = el("btnBeginWizardSteps");
    const cleanup = () => {
      btnBegin.removeEventListener("click", onBegin);
      document.removeEventListener("keydown", onKey);
      wizardBriefingResolve = null;
    };
    const finish = (started) => {
      cleanup();
      resolve(started);
    };
    const onBegin = () => finish(true);
    const onKey = (e) => {
      if (e.key === " " || e.key === "Enter") {
        e.preventDefault();
        finish(true);
      }
    };
    wizardBriefingResolve = (val) => finish(val);
    btnBegin.addEventListener("click", onBegin);
    document.addEventListener("keydown", onKey);
  });
}

async function start5PointWizard() {
  if (!appConfig) return;
  wizardCancelled = false;
  const overlay = el("wizardOverlay");
  const briefing = el("wizardBriefing");
  const hud = el("wizardHud");
  const dot = el("wizardDot");
  const dotLabel = el("wizardDotLabel");

  overlay.classList.remove("hidden");
  briefing.classList.remove("hidden");
  hud.classList.add("hidden");
  dot.classList.add("hidden");
  if (overlay.requestFullscreen) {
    try { await overlay.requestFullscreen(); } catch (_) {}
  }

  const started = await waitForWizardBriefing();
  if (!started || wizardCancelled) return;

  briefing.classList.add("hidden");
  hud.classList.remove("hidden");
  dot.classList.remove("hidden");

  await apiJson("/api/calibration/5point/reset", { method: "POST" });
  await apiJson("/api/recenter", { method: "POST" });
  if (wizardCancelled) return;

  const halfH = appConfig.calibration.calib_screen_fov_h_deg / 2.0;
  const halfV = appConfig.calibration.calib_screen_fov_v_deg / 2.0;
  const points = [
    { nameKey: "wiz_pt_center", x: "50%", y: "50%", lx: "center", ly: "below", yaw: 0, pitch: 0 },
    { nameKey: "wiz_pt_tl", x: "12%", y: "15%", lx: "right", ly: "below", yaw: -halfH, pitch: -halfV },
    { nameKey: "wiz_pt_tr", x: "88%", y: "15%", lx: "left", ly: "below", yaw: halfH, pitch: -halfV },
    { nameKey: "wiz_pt_br", x: "88%", y: "85%", lx: "left", ly: "above", yaw: halfH, pitch: halfV },
    { nameKey: "wiz_pt_bl", x: "12%", y: "85%", lx: "right", ly: "above", yaw: -halfH, pitch: halfV },
  ];

  for (let i = 0; i < points.length; i++) {
    if (wizardCancelled) return;
    const p = points[i];
    dot.className = "wizard-dot";
    dot.style.left = p.x;
    dot.style.top = p.y;
    dotLabel.className = `wizard-dot-label label-${p.lx} label-${p.ly}`;
    dotLabel.textContent = t("wiz_dot_move_eyes");
    el("wizardTitle").textContent = t("wiz_point_title", { idx: i + 1, name: t(p.nameKey) });
    el("wizardInstr").textContent = t("wiz_hud_instr_default");

    let headWarn = false;
    let stableMs = 0;
    while (stableMs < 900) {
      if (wizardCancelled) return;
      await new Promise((r) => setTimeout(r, 80));
      if (wizardCancelled) return;

      const rh = latestTelemetry?.raw_head;
      const headYaw = Math.abs(rh?.yaw || 0);
      const headPitch = Math.abs(rh?.pitch || 0);

      if (!headWarn && (headYaw > 5.5 || headPitch > 5.5)) {
        headWarn = true;
      } else if (headWarn && headYaw <= 4.5 && headPitch <= 4.5) {
        headWarn = false;
      }

      if (headWarn) {
        stableMs = 0;
        dot.classList.add("warn");
        dotLabel.textContent = t("wiz_dot_warn");
        el("wizardInstr").textContent = t("wiz_dot_warn");
      } else {
        dot.classList.remove("warn");
        dotLabel.textContent = t("wiz_dot_move_eyes");
        el("wizardInstr").textContent = t("wiz_hud_instr_default");
        stableMs += 80;
      }
    }

    dotLabel.textContent = t("wiz_dot_sampling");
    await apiJson("/api/calibration/5point/sample", {
      method: "POST",
      body: JSON.stringify({ target_yaw_deg: p.yaw, target_pitch_deg: p.pitch, duration_s: 0.6 }),
    });
    if (wizardCancelled) return;

    dot.classList.remove("warn");
    dot.classList.add("ok");
    dotLabel.textContent = t("wiz_dot_ok");
    await new Promise((r) => setTimeout(r, 280));
  }

  if (wizardCancelled) return;
  const fin = await apiJson("/api/calibration/5point/finish", { method: "POST" });
  applyStatusPayload(fin.status);
  closeWizard();
}

(async function bootstrap() {
  const initialLang = getLanguage();
  el("langSelect").value = initialLang;
  applyTranslations(initialLang);

  initTabs();
  buildAxesBars();
  bindEvents();
  try {
    const status = await apiJson("/api/status");
    applyStatusPayload(status);
  } catch (err) {
    console.error("Initial load error:", err);
  }
  connectWebSocket();
})();
