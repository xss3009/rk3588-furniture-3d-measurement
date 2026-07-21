const $ = (id) => document.getElementById(id);
const API_ROOT = window.location.protocol === "file:" ? "" : "";
const IS_FILE_PREVIEW = window.location.protocol === "file:";
const PREVIEW_RGB = "./assets/contest-logo-transparent.png";
const PREVIEW_POINTCLOUD = "./assets/contest-logo-transparent.png";
const MSH_HISTORY_STORAGE_KEY = "rtpa.msh.history";
const MSH_READY_TEXT = "共享内存 MSH / 串口日志镜像已就绪。\n串口 uart3 控制台保留，网页同步显示共享内存命令结果和 RT console 日志镜像。\n";
const MSH_SCROLL_BOTTOM_EPSILON = 24;
const MSH_OUTPUT_MAX_CHARS = 120000;
const MSH_OUTPUT_MAX_NODES = 4000;
const MSH_TRUNCATION_NOTICE = "\n[\u65e7\u65e5\u5fd7\u5df2\u88c1\u526a\uff0c\u4ec5\u4fdd\u7559\u6700\u65b0\u8f93\u51fa]\n";
const UI_EVENT_LIMIT = 100;
const RENDERED_EVENT_LIMIT = 200;
const RESULTS_PAGE_SIZE = 5;
const PAN_MIN_DEG = -78;
const PAN_MAX_DEG = 78;
const TILT_MIN_DEG = -53;
const TILT_MAX_DEG = 83;
const TURNTABLE_MIN_DEG = -180;
const TURNTABLE_MAX_DEG = 180;
const HEIGHT_MIN_MM = 0;
const HEIGHT_MAX_MM = 399;

document.body.classList.toggle("file-preview", IS_FILE_PREVIEW);

const previewStatus = {
  time: "--",
  host: "static-preview",
  ips: ["打开 http://192.168.137.20:8088 可查看实时数据"],
  uptime_s: 0,
  thermal: { littlecore: 35.2, gpu: 35.0, npu: 34.8 },
  memory: { MemTotal: 16309248, MemAvailable: 14126080 },
  system: {
    cpu: {
      usage_percent: 0,
      freq_khz: {},
    },
    loadavg: { "1m": 0, "5m": 0, "15m": 0 },
    peripherals: {
      gpu: { available: false, load_percent: null, driver_load_percent: null, cur_freq_hz: null, governor: "", active: false, users: [] },
      npu: { available: false, load_percent: null, driver_load_percent: null, cur_freq_hz: null, governor: "", active: false, users: [] },
    },
  },
  rtthread: {
    amp: "mock-fallback",
    shared_memory: "preview only",
    stepper_abi: "mock",
    gimbal_abi: "mock",
    runtime: {
      available: false,
      heartbeat: 0,
      cpu_usage_percent: null,
      cpu_idle_percent: null,
      thread_count: 0,
      heap_usage_percent: null,
      uptime_s: 0,
      tick_hz: 0,
      boot_count: 0,
    },
  },
  motion: {
    turntable: { target: 0, actual: 0, error: 0, unit: "deg", enabled: false, moving: false, fault: false },
    height: { target: 0, actual: 0, error: 0, unit: "mm", enabled: false, moving: false, fault: false },
    pan: { target: 0, actual: 0, error: 0, unit: "deg", enabled: false, moving: false, fault: false },
    tilt: { target: 0, actual: 0, error: 0, unit: "deg", enabled: false, moving: false, fault: false },
  },
  vision: {
    camera: "Xtion Pro Live",
    rgb_mode: "cpp-rga-mpp 640x480@30",
    depth_mode: "深度画面 (Depth) 640 × 480@30fps",
    media: {
      rgb: { url: PREVIEW_RGB, exists: true, mtime: "--", size_bytes: 0 },
      depth: { url: PREVIEW_POINTCLOUD, exists: true, mtime: "--", size_bytes: 0 },
      pointcloud: { url: PREVIEW_POINTCLOUD, exists: true, mtime: "--", size_bytes: 0 },
    },
    measurement: {
      points_raw: 0,
      points_filtered: 0,
      size_mm: null,
      warp_mm: null,
      crop_rule: "full-frame point cloud AABB; foreground segmentation pending",
    },
    capture: {
      busy: false,
      state: "idle",
      step: "",
      angle_deg: null,
      session_dir: "",
      error: "",
    },
    roi: {
      visible: false,
      source: "preview",
      x: 0,
      y: 0,
      w: 0,
      h: 0,
      image_width: 0,
      image_height: 0,
      confidence: 0,
    },
  },
  events: [
    { time: "--", level: "warn", message: "静态预览 / mock-fallback：真实状态请使用板端 8088 服务" },
  ],
};

let latestStatus = previewStatus;
let latestResults = { ok: true, count: 0, ready_count: 0, root: "", results: [], updated_at: "--" };
let resultsPage = 1;
let activePlyViewer = null;
let activeModalResolve = null;
let activeModalTrigger = null;
let activeSidebarTrigger = null;
let captureControlsBusy = false;
let actionRequestBusy = false;
let controlRequestBusy = false;
let controlResendQueued = false;
let motionHardwareBusy = false;
let motionHardwareBusyMessage = "";
let pendingBackgroundAction = null;
const uiEvents = [];
const mshHistory = [];
let mshHistoryIndex = 0;
let mshHistoryDraft = "";
let lastMshConsoleSeq = 0;
let lastMshConsoleText = "";
let mshAutoFollow = true;
let mshUnreadWhilePinned = false;

function escapeHtml(value) {
  return String(value ?? "")
    .replaceAll("&", "&amp;")
    .replaceAll("<", "&lt;")
    .replaceAll(">", "&gt;")
    .replaceAll('"', "&quot;")
    .replaceAll("'", "&#39;");
}

function eventTimeNow() {
  const now = new Date();
  const pad = (value) => String(value).padStart(2, "0");
  return `${now.getFullYear()}-${pad(now.getMonth() + 1)}-${pad(now.getDate())} ${pad(now.getHours())}:${pad(now.getMinutes())}:${pad(now.getSeconds())}`;
}

function rememberUiEvent(message, level = "info") {
  uiEvents.unshift({ time: eventTimeNow(), level, message });
  uiEvents.splice(UI_EVENT_LIMIT);
  renderEvents(latestStatus?.events || []);
}

function fmt(value, digits = 1) {
  if (value == null || value === "") return "--";
  const n = Number(value);
  if (!Number.isFinite(n)) return "--";
  return n.toFixed(digits);
}

function fmtPercent(value) {
  const n = Number(value);
  if (!Number.isFinite(n)) return "--";
  return `${n.toFixed(1)}%`;
}

function fmtRuntimePercent(value) {
  if (value === null || value === undefined) return "--";
  return fmtPercent(value);
}

function fmtBytes(value) {
  const n = Number(value);
  if (!Number.isFinite(n) || n <= 0) return "--";
  if (n >= 1024 * 1024) return `${(n / 1024 / 1024).toFixed(1)} MB`;
  if (n >= 1024) return `${(n / 1024).toFixed(1)} KB`;
  return `${Math.round(n)} B`;
}

function fmtNpuLoad(npu) {
  if (!npu || !npu.available) return "--";
  if (npu.active === false) return "空闲";
  return fmtPercent(npu.load_percent);
}

function fmtSocTemp(thermal) {
  const values = [thermal?.littlecore, thermal?.gpu, thermal?.npu]
    .map((value) => Number(value))
    .filter((value) => Number.isFinite(value));
  if (!values.length) return "--";
  return `${Math.max(...values).toFixed(1)} °C`;
}

function fmtFreqKHz(value) {
  const n = Number(value);
  if (!Number.isFinite(n) || n <= 0) return "--";
  if (n >= 1000000) return `${(n / 1000000).toFixed(2)} GHz`;
  return `${Math.round(n / 1000)} MHz`;
}

function fmtFreqHz(value) {
  const n = Number(value);
  if (!Number.isFinite(n) || n <= 0) return "--";
  if (n >= 1000000000) return `${(n / 1000000000).toFixed(2)} GHz`;
  return `${Math.round(n / 1000000)} MHz`;
}

function fmtCpuFreq(freqs) {
  if (!freqs || typeof freqs !== "object") return "--";
  const values = Object.entries(freqs)
    .sort(([a], [b]) => a.localeCompare(b, undefined, { numeric: true }))
    .map(([policy, value]) => `${policy.replace("policy", "P")}:${fmtFreqKHz(value)}`);
  return values.length ? values.join(" / ") : "--";
}

function setText(id, value) {
  const el = $(id);
  if (el) el.textContent = value ?? "--";
}

function setGaugeValue(id, value, max = 100) {
  const el = $(id);
  const ring = el?.closest(".gauge-ring");
  const n = Number(value);
  if (!ring) return;
  const pct = Number.isFinite(n) ? Math.max(0, Math.min(1, n / max)) : 0;
  ring.style.setProperty("--gauge-value", `${(pct * 0.78).toFixed(3)}turn`);
}

function getHeightAxis(motion) {
  return motion.height || motion.linear || {};
}

function axisHasFault(axis) {
  const resultHistorical = Boolean(axis?.result_historical);
  return Boolean(axis?.fault || axis?.fault_latched)
    || (!resultHistorical && Number(axis?.last_result || 0) > 1)
    || (!resultHistorical && Number(axis?.last_error || 0) > 1);
}

function axisHasWarning(axis, state) {
  if (axisIsBusy(axis)) return false;
  const status = String(axis?.status || axis?.state || "").toLowerCase();
  const error = Math.abs(Number(axis?.error));
  const tolerance = Number(axis?.position_tolerance);
  return Boolean(axis?.warning || axis?.warn)
    || Boolean(axis?.position_warning)
    || (Number.isFinite(error) && Number.isFinite(tolerance) && tolerance > 0 && error > tolerance)
    || status.includes("warn")
    || state === "disabled";
}

function backendLabel(data) {
  if (IS_FILE_PREVIEW) return "静态预览";
  const amp = data?.rtthread?.amp || "unknown";
  if (amp === "rtpa-live") return "真实 ABI";
  if (amp === "mock-fallback") return "mock-fallback";
  if (amp === "rtpa-error") return "ABI 异常";
  return amp;
}

function isFallbackStatus(data) {
  const amp = data?.rtthread?.amp || "";
  return IS_FILE_PREVIEW || amp === "mock-fallback" || amp === "rtpa-error" || amp === "mock";
}

function axisState(axis) {
  return axisIsBusy(axis) ? "moving" : axisHasFault(axis) ? "fault" : axis?.enabled ? "ready" : "disabled";
}

function axisSeverity(axis, state) {
  if (axisHasFault(axis)) return "fault";
  return axisHasWarning(axis, state) ? "warning" : "normal";
}

const AXIS_STATE_LABELS = {
  "ready": "就绪",
  "moving": "运动中",
  "fault": "故障",
  "disabled": "未使能",
  "warning": "偏差",
};

function axisStateLabel(state, severity) {
  if (severity === "fault") {
    return state === "moving"
      ? `${AXIS_STATE_LABELS.moving} / ${AXIS_STATE_LABELS.fault}`
      : AXIS_STATE_LABELS.fault;
  }
  if (severity === "warning") return AXIS_STATE_LABELS.warning;
  return AXIS_STATE_LABELS[state] || String(state || "未知");
}

function axisValue(axis, key = "actual", fallback = 0) {
  const n = Number(axis?.[key]);
  return Number.isFinite(n) ? n : fallback;
}

function clampPct(value) {
  const n = Number(value);
  if (!Number.isFinite(n)) return 0;
  return Math.max(0, Math.min(100, n));
}

function axisTransportMeta(axis, transport) {
  const isSerial = transport === "serial" || axis?.backend === "linux-serial";
  if (isSerial && axis?.estop) {
    const id = axis?.servo_id ?? axis?.serial_id ?? axis?.id;
    return {
      errorLabel: "急停",
      idLabel: "串口ID",
      errorText: "触发",
      idText: id === undefined || id === null || id === "" ? "--" : escapeHtml(id),
    };
  }
  const error = isSerial
    ? Number(axis?.serial_error_count ?? axis?.serial_errors ?? axis?.error_count)
    : Number(axis?.can_error_count ?? axis?.can_errors);
  const id = isSerial
    ? (axis?.servo_id ?? axis?.serial_id ?? axis?.id)
    : (axis?.node_id ?? axis?.node ?? axis?.can_id ?? axis?.id);
  return {
    errorLabel: isSerial ? "串口错误" : "CAN错误",
    idLabel: isSerial ? "串口ID" : "节点",
    errorText: Number.isFinite(error) ? String(error) : "--",
    idText: id === undefined || id === null || id === "" ? "--" : escapeHtml(id),
  };
}

function motionAxisTile(name, axis, transport = "can") {
  const state = axisState(axis);
  const severity = axisSeverity(axis, state);
  const actual = axisValue(axis, "actual");
  const target = axisValue(axis, "target");
  const error = axisValue(axis, "error");
  const unit = axis?.unit || "";
  const transportMeta = axisTransportMeta(axis, transport);
  const stateText = axisStateLabel(state, severity);
  const deviationClass = severity === "warning" ? "motion-axis-deviation-warning" : "";
  return `
    <article class="motion-axis-card motion-axis-${state} motion-axis-${severity}">
      <div class="motion-axis-card-head">
        <strong>${escapeHtml(name)}</strong>
        <span>${stateText}</span>
      </div>
      <dl class="motion-axis-kv">
        <div><dt>实际</dt><dd>${fmt(actual, 2)} ${escapeHtml(unit)}</dd></div>
        <div><dt>目标</dt><dd>${fmt(target, 2)} ${escapeHtml(unit)}</dd></div>
        <div><dt>偏差</dt><dd class="${deviationClass}">${fmt(error, 2)} ${escapeHtml(unit)}</dd></div>
        <div><dt>${transportMeta.errorLabel}</dt><dd>${escapeHtml(transportMeta.errorText)}</dd></div>
        <div><dt>${transportMeta.idLabel}</dt><dd>${transportMeta.idText}</dd></div>
      </dl>
    </article>
  `;
}

function renderMotionTwin(motion) {
  const heightAxis = getHeightAxis(motion);
  const turntable = motion.turntable || {};
  const pan = motion.pan || {};
  const tilt = motion.tilt || {};
  const twinState = [turntable, heightAxis, pan, tilt].some((axis) => !axisIsBusy(axis) && axisHasFault(axis)) ? "fault" : "normal";

  return `
    <div class="motion-text-status" data-motion-state="${twinState}">
      ${motionAxisTile("转盘", turntable)}
      ${motionAxisTile("高度轴", heightAxis)}
      ${motionAxisTile("云台 Pan", pan, "serial")}
      ${motionAxisTile("云台 Tilt", tilt, "serial")}
    </div>
  `;
}

function clampNumber(value, min, max) {
  const n = Number(value);
  if (!Number.isFinite(n)) return min;
  return Math.min(max, Math.max(min, n));
}

function axisDraft(axis, min = -Infinity, max = Infinity) {
  const next = Number(axis?.draft ?? axis?.target ?? axis?.actual ?? 0);
  if (!Number.isFinite(next)) return 0;
  return Math.min(max, Math.max(min, next));
}

function bindPair(rangeId, valueId, axis = "") {
  const range = $(rangeId);
  const value = $(valueId);
  if (!range || !value) return;
  const syncFromRange = () => {
    value.value = range.value;
    markControlDirty(axis);
    scheduleRealtimeSend();
  };
  const syncFromValue = () => {
    const next = clampNumber(value.value, Number(value.min), Number(value.max));
    value.value = String(next);
    range.value = String(next);
    markControlDirty(axis);
    scheduleRealtimeSend();
  };
  range.addEventListener("input", syncFromRange);
  value.addEventListener("input", syncFromValue);
}

function setPanelHidden(panel, hidden) {
  if (!panel) return;
  panel.classList.toggle("is-hidden", hidden);
  panel.setAttribute("aria-hidden", String(hidden));
  panel.inert = hidden;
}

function setMode(nextMode) {
  const requestedRoute = String(nextMode || "").toLowerCase();
  const route = ["status", "settings", "results", "control", "msh"].includes(requestedRoute)
    ? requestedRoute : "status";
  const mode = ["control", "msh"].includes(route) ? "status" : route;
  const showWorkbench = mode === "status";
  const statusShell = $("status-shell");
  const mshShell = $("msh-shell");
  const settingsShell = $("settings-shell");
  const resultsShell = $("results-shell");
  setPanelHidden(statusShell, !showWorkbench);
  setPanelHidden(mshShell, !showWorkbench);
  setPanelHidden(settingsShell, mode !== "settings");
  setPanelHidden(resultsShell, mode !== "results");
  document.querySelectorAll(".mode-tabs [data-mode]").forEach((button) => {
    const active = button.dataset.mode === mode;
    button.classList.toggle("active", active);
    button.setAttribute("aria-selected", active ? "true" : "false");
    button.tabIndex = active ? 0 : -1;
  });
  if (window.location.hash !== `#${route}`) {
    window.history.replaceState(null, "", `#${route}`);
  }
  if (route === "control") {
    focusMotionControlPanel();
  } else if (route === "msh") {
    focusMshPanel();
  } else if (mode === "status") {
    scrollModePanelToTop(statusShell);
  }
  if (mode === "settings") {
    focusSettingsPanel();
  }
  if (mode === "results") {
    focusResultsPanel();
    refreshResults();
  }
  refresh();
}

function initialMode() {
  const routes = ["status", "settings", "results", "control", "msh"];
  const hash = window.location.hash.replace("#", "").toLowerCase();
  if (routes.includes(hash)) return hash;

  const pathname = window.location.pathname.toLowerCase();
  if (/\/control(?:\.html)?\/?$/.test(pathname)) return "control";
  if (/\/msh(?:\.html)?\/?$/.test(pathname)) return "msh";
  return "status";
}

function scrollModePanelToTop(panel) {
  if (!panel) return;
  window.requestAnimationFrame(() => {
    const compactScroller = document.documentElement.classList.contains("ui-scale-compact")
      ? document.querySelector(".app-shell") : null;
    if (compactScroller) {
      const scrollerTop = compactScroller.getBoundingClientRect().top;
      const panelTop = panel.getBoundingClientRect().top;
      const zoom = Math.max(1, Number(getComputedStyle(document.body).zoom) || 1);
      compactScroller.scrollTo({
        top: Math.max(0, compactScroller.scrollTop + ((panelTop - scrollerTop) / zoom) - 12),
        left: 0,
        behavior: "auto",
      });
      return;
    }
    const topbar = document.querySelector(".topbar");
    const topbarBottom = Math.max(0, topbar?.getBoundingClientRect().bottom || 0);
    const panelTop = panel.getBoundingClientRect().top;
    const nextTop = Math.max(0, window.scrollY + panelTop - topbarBottom - 12);
    window.scrollTo({
      top: nextTop,
      left: 0,
      behavior: "auto",
    });
  });
}

function focusMotionControlPanel() {
  const panel = $("motion-control-panel");
  if (!panel) return;
  panel.classList.add("is-targeted");
  scrollModePanelToTop(panel);
  window.setTimeout(() => panel.classList.remove("is-targeted"), 1200);
}

function focusSettingsPanel() {
  const panel = $("settings-shell");
  if (!panel) return;
  panel.classList.add("is-targeted");
  scrollModePanelToTop(panel);
  window.setTimeout(() => panel.classList.remove("is-targeted"), 1200);
}

function focusResultsPanel() {
  const panel = $("results-shell");
  if (!panel) return;
  panel.classList.add("is-targeted");
  scrollModePanelToTop(panel);
  window.setTimeout(() => panel.classList.remove("is-targeted"), 1200);
}

function focusMshPanel() {
  const panel = $("msh-shell");
  if (!panel) return;
  panel.classList.add("is-targeted");
  scrollModePanelToTop(panel);
  window.requestAnimationFrame(() => {
    $("msh-command")?.focus({ preventScroll: true });
  });
  window.setTimeout(() => panel.classList.remove("is-targeted"), 1200);
}

const controlDraft = {
  pan: 0,
  tilt: 0,
  turntable: 0,
  height: 120,
  dirty: false,
  dirtyAxes: new Set(),
  revisions: { pan: 0, tilt: 0, turntable: 0, height: 0 },
};

const controlDebounce = {
  timer: null,
  delayMs: 450,
};

let visionMode = "rgb";
let lastVisionSrc = { rgb: "", depth: "" };
let latestVisionRoiHidden = true;
let visionCaptureIndicatorTimer = null;
const CAPTURE_DOT_FRAMES = [".", "..", "...", ".."];
const VISION_CAPTURE_LABEL = "数据采集中";
const THEME_KEY = "rtpa.dashboard.theme";
const BACKGROUND_KEY = "rtpa.dashboard.background";
const SCALE_KEY = "rtpa.dashboard.scale";
const THEME_PRESETS = {
  cyan: { label: "青绿", accent: "#34d9cf", glow: "#34d9cf" },
  amber: { label: "琥珀", accent: "#f6b35b", glow: "#f6b35b" },
  lime: { label: "荧绿", accent: "#b4e95f", glow: "#b4e95f" },
  violet: { label: "紫蓝", accent: "#8d9cff", glow: "#8d9cff" },
};
const BACKGROUND_PRESETS = {
  default: {
    label: "深黑",
    bg: "#070a0d",
    bg2: "#0b1116",
    panel: "#10171d",
    panel2: "#131d24",
    line: "#22313c",
    lineSoft: "#18232d",
  },
  blueprint: {
    label: "墨蓝",
    bg: "#050c14",
    bg2: "#071725",
    panel: "#0d1a25",
    panel2: "#102332",
    line: "#22394a",
    lineSoft: "#162a38",
  },
  graphite: {
    label: "石墨",
    bg: "#08090b",
    bg2: "#101215",
    panel: "#15181c",
    panel2: "#1a1e23",
    line: "#2b323a",
    lineSoft: "#20262d",
  },
  teal: {
    label: "暗青",
    bg: "#06100f",
    bg2: "#0a1715",
    panel: "#0e1c1a",
    panel2: "#112522",
    line: "#25413d",
    lineSoft: "#19302d",
  },
};
const SCALE_PRESETS = [1, 1.25, 1.5, 1.75, 2];
const MIN_SCALE = 1;
const MAX_SCALE = 2;
const SCALE_STEP = 0.01;

const settingsState = {
  theme: "cyan",
  background: "default",
  scale: 1,
};

function markControlDirty(axis = "") {
  controlDraft.dirty = true;
  if (axis) {
    controlDraft.dirtyAxes.add(axis);
    controlDraft.revisions[axis] = Number(controlDraft.revisions[axis] || 0) + 1;
    if (controlRequestBusy) controlResendQueued = true;
  }
}

function controlRevisionSnapshot(axes) {
  return Object.fromEntries(axes.map((axis) => [axis, Number(controlDraft.revisions[axis] || 0)]));
}

function markControlAxesClean(axes, sentRevisions = null) {
  axes.forEach((axis) => {
    if (sentRevisions && Number(controlDraft.revisions[axis] || 0) !== Number(sentRevisions[axis])) return;
    controlDraft.dirtyAxes.delete(axis);
  });
  controlDraft.dirty = controlDraft.dirtyAxes.size > 0;
}

function markControlClean(sentRevisions = null) {
  const axes = sentRevisions ? Object.keys(sentRevisions) : [...controlDraft.dirtyAxes];
  markControlAxesClean(axes, sentRevisions);
}

function controlAxesChangedSince(sentRevisions) {
  return Object.entries(sentRevisions).some(([axis, revision]) => (
    controlDraft.dirtyAxes.has(axis)
    && Number(controlDraft.revisions[axis] || 0) !== Number(revision)
  ));
}

function applyTheme(themeKey) {
  const theme = THEME_PRESETS[themeKey] || THEME_PRESETS.cyan;
  settingsState.theme = themeKey in THEME_PRESETS ? themeKey : "cyan";
  document.documentElement.style.setProperty("--accent", theme.accent);
  document.documentElement.style.setProperty("--accent-glow", theme.glow);
  document.documentElement.dataset.theme = settingsState.theme;
  localStorage.setItem(THEME_KEY, settingsState.theme);
  document.querySelectorAll(".theme-option").forEach((button) => {
    const active = button.dataset.theme === settingsState.theme;
    button.classList.toggle("active", active);
    button.setAttribute("aria-checked", active ? "true" : "false");
    button.tabIndex = active ? 0 : -1;
  });
  setText("active-theme-label", theme.label);
}

function applyBackground(backgroundKey) {
  const background = BACKGROUND_PRESETS[backgroundKey] || BACKGROUND_PRESETS.default;
  settingsState.background = backgroundKey in BACKGROUND_PRESETS ? backgroundKey : "default";
  document.documentElement.style.setProperty("--bg", background.bg);
  document.documentElement.style.setProperty("--bg-2", background.bg2);
  document.documentElement.style.setProperty("--panel", background.panel);
  document.documentElement.style.setProperty("--panel-2", background.panel2);
  document.documentElement.style.setProperty("--line", background.line);
  document.documentElement.style.setProperty("--line-soft", background.lineSoft);
  document.documentElement.dataset.background = settingsState.background;
  localStorage.setItem(BACKGROUND_KEY, settingsState.background);
  document.querySelectorAll(".background-option").forEach((button) => {
    const active = button.dataset.background === settingsState.background;
    button.classList.toggle("active", active);
    button.setAttribute("aria-checked", active ? "true" : "false");
    button.tabIndex = active ? 0 : -1;
  });
  setText("active-background-label", background.label);
}

function normalizeScale(rawScale) {
  let next = Number(rawScale);
  if (!Number.isFinite(next)) return 1;
  if (next >= 100) next /= 100;
  next = Math.min(MAX_SCALE, Math.max(MIN_SCALE, next));
  return Number((Math.round(next / SCALE_STEP) * SCALE_STEP).toFixed(2));
}

function updateScaleSliderPreview(scale, show = false) {
  const slider = $("scale-slider");
  const bubble = $("scale-slider-bubble");
  if (!slider || !bubble) return;

  const next = normalizeScale(scale);
  const percent = Math.round(next * 100);
  const min = Number(slider.min || 100);
  const max = Number(slider.max || 200);
  const ratio = max > min ? (percent - min) / (max - min) : 0;
  const clampedRatio = Math.min(1, Math.max(0, ratio));
  slider.value = String(percent);
  slider.setAttribute("aria-valuetext", `${percent}%`);
  bubble.textContent = `${percent}%`;
  bubble.style.setProperty("--scale-slider-left", `${(clampedRatio * 100).toFixed(2)}%`);
  bubble.parentElement?.classList.toggle("is-previewing", show);
}

function hideScaleSliderPreview() {
  $("scale-slider-bubble")?.parentElement?.classList.remove("is-previewing");
}

function syncScaleLayout(scale) {
  const effectiveWidth = window.innerWidth / Math.max(1, Number(scale) || 1);
  const root = document.documentElement;
  root.classList.toggle("ui-scale-compact", effectiveWidth <= 1100);
  root.classList.toggle("ui-scale-narrow", effectiveWidth <= 620);
  root.classList.toggle("ui-scale-tiny", effectiveWidth <= 420);
  root.classList.toggle("ui-scale-micro", effectiveWidth <= 280);
  syncSidebarForEffectiveViewport();
}

function applyScale(scale) {
  const next = normalizeScale(scale);
  settingsState.scale = next;
  document.documentElement.style.setProperty("--ui-scale", String(next));
  document.body.style.zoom = String(next);
  document.body.style.width = "";
  syncScaleLayout(next);
  window.requestAnimationFrame(() => {
    const route = window.location.hash.replace("#", "").toLowerCase();
    const panel = route === "msh" ? $("msh-shell")
      : route === "control" ? $("motion-control-panel")
        : document.querySelector(".shell-panel:not(.is-hidden)");
    scrollModePanelToTop(panel);
  });
  localStorage.setItem(SCALE_KEY, String(next));
  updateScaleSliderPreview(next);
  document.querySelectorAll(".scale-option").forEach((button) => {
    const active = Number(button.dataset.scale) === next;
    button.classList.toggle("active", active);
    button.setAttribute("aria-checked", active ? "true" : "false");
    button.tabIndex = active ? 0 : -1;
  });
  setText("active-scale-label", `${Math.round(next * 100)}%`);
}

function loadSettings() {
  const theme = localStorage.getItem(THEME_KEY) || "cyan";
  const background = localStorage.getItem(BACKGROUND_KEY) || "default";
  const scale = Number(localStorage.getItem(SCALE_KEY) || "1");
  applyTheme(theme);
  applyBackground(background);
  applyScale(scale);
}

function clearRealtimeTimer() {
  if (controlDebounce.timer) {
    clearTimeout(controlDebounce.timer);
    controlDebounce.timer = null;
  }
}

function scheduleRealtimeSend() {
  const realtime = $("realtime-follow");
  if (!realtime || !realtime.checked || IS_FILE_PREVIEW) return;

  clearRealtimeTimer();
  controlDebounce.timer = setTimeout(async () => {
    controlDebounce.timer = null;
    if (controlDraft.dirty) {
      await postControl();
    }
  }, controlDebounce.delayMs);
}

function syncDraftFromInputs() {
  const pan = $("pan-value");
  const tilt = $("tilt-value");
  const turntable = $("turntable-value");
  const height = $("height-value");
  if (pan) controlDraft.pan = clampNumber(pan.value, PAN_MIN_DEG, PAN_MAX_DEG);
  if (tilt) controlDraft.tilt = clampNumber(tilt.value, TILT_MIN_DEG, TILT_MAX_DEG);
  if (turntable) controlDraft.turntable = clampNumber(turntable.value, TURNTABLE_MIN_DEG, TURNTABLE_MAX_DEG);
  if (height) controlDraft.height = clampNumber(height.value, HEIGHT_MIN_MM, HEIGHT_MAX_MM);
}

function syncInputsFromDraft() {
  const pairs = [
    ["pan-angle", "pan-value", controlDraft.pan, PAN_MIN_DEG, PAN_MAX_DEG],
    ["tilt-angle", "tilt-value", controlDraft.tilt, TILT_MIN_DEG, TILT_MAX_DEG],
    ["turntable-angle", "turntable-value", controlDraft.turntable, TURNTABLE_MIN_DEG, TURNTABLE_MAX_DEG],
    ["height-mm", "height-value", controlDraft.height, HEIGHT_MIN_MM, HEIGHT_MAX_MM],
  ];
  for (const [rangeId, valueId, raw, min, max] of pairs) {
    const range = $(rangeId);
    const value = $(valueId);
    if (!range || !value) continue;
    const next = clampNumber(raw, min, max);
    range.value = String(next);
    value.value = String(next);
  }
}

const ACTION_LABELS = {
  home: "全轴回零",
  "scan-4": "四角度采集",
  "linkage-abort": "停止联动",
  "camera-reconnect": "重新连接摄像头",
  "errors-clear": "报错状态清除",
  "events-clear": "清空事件记录",
  "height-home": "高度回零",
  "height-up-25": "高度上升25mm",
  "height-up-50": "高度上升50mm",
  "height-up-75": "高度上升75mm",
  "height-up-100": "高度上升100mm",
  "height-down-25": "高度下降25mm",
  "height-down-50": "高度下降50mm",
  "height-down-75": "高度下降75mm",
  "height-down-100": "高度下降100mm",
  "turntable-zero": "转盘清零",
  "turntable-rel--45": "转盘 -45°",
  "turntable-rel-45": "转盘 +45°",
  "turntable-rel--90": "转盘 -90°",
  "turntable-rel-90": "转盘 +90°",
  "gimbal--10": "云台 Pan -10°",
  "gimbal--5": "云台 Pan -5°",
  "gimbal-0": "云台 Pan 0°",
  "gimbal-5": "云台 Pan +5°",
  "gimbal-10": "云台 Pan +10°",
  "tilt--10": "云台 Tilt -10°",
  "tilt--5": "云台 Tilt -5°",
  "tilt-0": "云台 Tilt 0°",
  "tilt-5": "云台 Tilt +5°",
  "tilt-10": "云台 Tilt +10°",
  "apply-control": "发送当前值",
};

function actionLabel(action) {
  return ACTION_LABELS[action] || action || "操作";
}

function setActionFeedback(message, state = "idle") {
  const target = $("action-feedback");
  if (!target) return;
  target.textContent = message;
  target.dataset.state = state;
}

function updateMotionButtonsDisabled() {
  const requestBusy = Boolean(actionRequestBusy || controlRequestBusy);
  const captureBusy = Boolean(captureControlsBusy);
  document.body.classList.toggle("capture-busy", requestBusy);
  document.body.classList.toggle("capture-running", captureBusy && !requestBusy);
  document.querySelectorAll("button[data-action], #apply-control").forEach((button) => {
    const action = button.dataset.action || (button.id === "apply-control" ? "apply-control" : "");
    const waitsForHardware = motionHardwareBusy && !isActionAllowedWhileMotionBusy(action);
    const locksCaptureAction = captureBusy && ["scan-4", "camera-reconnect"].includes(action);
    const blockedByRequest = requestBusy && action !== "events-clear";
    button.disabled = blockedByRequest || locksCaptureAction;
    if (waitsForHardware) {
      button.title = `${motionHardwareBusyMessage}；点击后最多等待 500ms 自动下发`;
    } else if (locksCaptureAction) {
      button.title = "采集任务运行中，当前按钮暂时锁定";
    } else if (motionHardwareBusy) {
      button.title = motionHardwareBusyMessage;
    } else {
      button.removeAttribute("title");
    }
  });
}

function axisIsBusy(axis) {
  return Boolean(
    axis?.is_moving ||
    axis?.moving ||
    axis?.homing ||
    axis?.target_confirm_pending ||
    axis?.home_confirm_pending
  );
}

function axisBusyText(name, axis) {
  if (axis?.homing) return `${name}正在回零`;
  if (axis?.is_moving || axis?.moving) return `${name}正在运动`;
  if (axis?.target_confirm_pending) return `${name}正在等待到位确认`;
  if (axis?.home_confirm_pending) return `${name}正在等待回零确认`;
  return "";
}

function linkageIsBusy(linkage) {
  if (!linkage || typeof linkage !== "object") return false;
  if (linkage.busy) return true;
  const raw = linkage.task_state ?? linkage.state;
  const stateId = Number(raw);
  if (Number.isFinite(stateId) && stateId >= 1 && stateId <= 7) return true;
  const state = String(raw || "").toLowerCase();
  return ["precheck", "safety_correct", "move_to_pose", "wait_stable", "capture_ready", "wait_capture_done", "next_step"].includes(state);
}

function isActionAllowedWhileMotionBusy(action) {
  return ["linkage-abort", "camera-reconnect", "events-clear"].includes(action);
}

function updateMotionReadiness(data) {
  const motion = data?.motion || {};
  const linkage = data?.linkage || {};
  const axes = [
    ["转盘", motion.turntable],
    ["高度轴", getHeightAxis(motion)],
    ["云台 Pan", motion.pan],
    ["云台 Tilt", motion.tilt],
  ];
  const busyAxis = axes.find(([, axis]) => axisIsBusy(axis));
  if (busyAxis) {
    motionHardwareBusy = true;
    motionHardwareBusyMessage = `${axisBusyText(busyAxis[0], busyAxis[1])}，请等待停止后再下发普通运动命令`;
  } else if (linkageIsBusy(linkage)) {
    motionHardwareBusy = true;
    motionHardwareBusyMessage = "RT 联动任务运行中，普通运动命令已阻断";
  } else {
    motionHardwareBusy = false;
    motionHardwareBusyMessage = "";
  }
  document.body.classList.toggle("motion-hardware-busy", motionHardwareBusy);
  updateMotionButtonsDisabled();
  if (motionHardwareBusy && !actionRequestBusy && !controlRequestBusy) {
    setActionFeedback(motionHardwareBusyMessage, "busy");
  }
}

function setCaptureControlsBusy(busy) {
  captureControlsBusy = Boolean(busy);
  updateMotionButtonsDisabled();
}

function setActionRequestBusy(busy) {
  actionRequestBusy = Boolean(busy);
  updateMotionButtonsDisabled();
}

function setControlRequestBusy(busy) {
  controlRequestBusy = Boolean(busy);
  updateMotionButtonsDisabled();
}

function captureStatusMessage(capture) {
  const state = String(capture?.state || "idle");
  const step = String(capture?.step || "");
  const angle = Number(capture?.angle_deg);
  if (capture?.busy) {
    const angleText = Number.isFinite(angle) ? ` ${angle.toFixed(0)}°` : "";
    if (step === "software-zero") return "四角度采集：转盘软件清零中";
    if (step === "move-turntable") return `四角度采集：转盘移动到${angleText}`;
    if (step === "capture") return `四角度采集：采集中${angleText}`;
    if (step === "merge") return "四角度采集：点云合成中";
    return "四角度采集：执行中";
  }
  if (state === "complete") return "四角度采集：已完成";
  if (state === "error") return `四角度采集：执行失败 - ${capture?.error || "unknown error"}`;
  return "";
}

function renderCaptureStatus(data) {
  const capture = data.vision?.capture || previewStatus.vision.capture || {};
  setCaptureControlsBusy(Boolean(capture.busy));
  const message = captureStatusMessage(capture);
  if (!message) return;
  setActionFeedback(message, capture.state === "error" ? "error" : (capture.busy ? "busy" : "ok"));
}

function captureResultsNeedRefresh(previousCapture, nextCapture) {
  const wasBusy = Boolean(previousCapture?.busy);
  const isIdle = !Boolean(nextCapture?.busy);
  const nextState = String(nextCapture?.state || "").toLowerCase();
  return wasBusy && isIdle && ["complete", "error"].includes(nextState);
}

function actionResultMessage(action, result) {
  if (!result) return `${actionLabel(action)}：无返回`;
  const resultState = String(result.state || "").toLowerCase();
  if (resultState === "busy") {
    return String(result.warning || result.message || `${actionLabel(action)}：正在运动，未重复下发`);
  }
  if (result.background || ["running", "accepted"].includes(resultState)) {
    return `${actionLabel(action)}：已接受，运动中`;
  }
  if (result.partial_ok || actionHasPartialResult(result)) {
    return `${actionLabel(action)}：部分执行，详情见事件记录`;
  }
  if (result.ok === false) {
    return `${actionLabel(action)}：执行失败，详情见事件记录`;
  }
  if (Array.isArray(result.pending_axes) && result.pending_axes.length) {
    return `${actionLabel(action)}：运动中，等待位置反馈`;
  }
  if (Array.isArray(result.warnings) && result.warnings.length) {
    return `${actionLabel(action)}：部分跳过，详情见事件记录`;
  }
  const reachedResults = Object.values(result.results || {}).filter((item) => item?.ok === true);
  if (reachedResults.length && reachedResults.every((item) => ["reached", "completed"].includes(String(item.state || "").toLowerCase()))) {
    return `${actionLabel(action)}：到位完成`;
  }
  const heightResult = result.results?.height;
  if (action === "height-home" && heightResult?.mode === "already-zero") {
    return `${actionLabel(action)}：已在 0 点，零点有效`;
  }
  if (action === "height-home" && heightResult?.mode === "set-zero") {
    return `${actionLabel(action)}：已同步当前位置为 0 点`;
  }
  if (action === "height-home" && heightResult?.ok === true) {
    return `${actionLabel(action)}：完成`;
  }
  return `${actionLabel(action)}：已下发`;
}

function actionErrorDetail(result) {
  if (!result) return "无返回";
  if (Array.isArray(result.errors) && result.errors.length) return result.errors.join("；");
  if (Array.isArray(result.warnings) && result.warnings.length) return result.warnings.join("；");
  if (result.error) return String(result.error);
  const failed = Object.entries(result.results || {})
    .filter(([, item]) => item && item.ok === false)
    .map(([axis, item]) => `${axis}: ${item.error || "failed"}`);
  return failed.length ? failed.join("；") : "执行失败";
}

function actionHasPartialResult(result) {
  const items = Object.values(result?.results || {});
  const hasSuccess = items.some((item) => item && item.ok !== false);
  const hasFailure = items.some((item) => item && item.ok === false);
  return hasSuccess && hasFailure;
}

function successfulAxesFromResult(result) {
  if (Array.isArray(result?.successful_axes)) return result.successful_axes;
  return Object.entries(result?.results || {})
    .filter(([, item]) => {
      const state = String(item?.state || "").toLowerCase();
      return item && item.ok === true && !item.skipped && !["busy", "pending", "skipped"].includes(state);
    })
    .map(([axis]) => axis);
}

function actionSuccessDetail(result) {
  const axes = successfulAxesFromResult(result);
  return axes.length ? `已执行：${axes.join(", ")}` : "已有轴执行成功";
}

function actionResultState(result) {
  if (!result) return "error";
  if (String(result?.state || "").toLowerCase() === "busy") return "busy";
  if (["unavailable", "diagnostic_only"].includes(String(result?.state || "").toLowerCase())) return "warn";
  if (result?.partial_ok || actionHasPartialResult(result)) return "warn";
  if (result.ok === false) return "error";
  if (result.background || ["running", "accepted", "busy"].includes(String(result.state || "").toLowerCase())) return "busy";
  if (Array.isArray(result.pending_axes) && result.pending_axes.length) return "busy";
  if (Array.isArray(result.warnings) && result.warnings.length) return "warn";
  return "ok";
}

function actionResultEvent(label, result) {
  const detail = actionErrorDetail(result);
  const resultState = String(result?.state || "").toLowerCase();
  if (["unavailable", "diagnostic_only"].includes(resultState)) return `${label}：采集完成，但测量不可用 - ${detail}`;
  if (resultState === "busy") return String(result.warning || result.message || `${label}：正在运动，未重复下发`);
  if (result?.background || ["running", "accepted"].includes(resultState)) return `${label}：已接受，运动中`;
  if (result && result.ok !== false && !result.partial_ok && Array.isArray(result.pending_axes) && result.pending_axes.length) return `${label}：运动中，等待位置反馈`;
  if (result?.partial_ok || actionHasPartialResult(result)) return `${label}：部分执行 - ${actionSuccessDetail(result)}；失败：${detail}`;
  if (!result || result.ok === false) return `${label}：执行失败 - ${detail}`;
  if (Array.isArray(result.warnings) && result.warnings.length) return `${label}：部分跳过 - ${detail}`;
  const reachedResults = Object.values(result.results || {}).filter((item) => item?.ok === true);
  if (reachedResults.length && reachedResults.every((item) => ["reached", "completed"].includes(String(item.state || "").toLowerCase()))) {
    return `${label}：到位完成`;
  }
  const heightResult = result.results?.height;
  if (heightResult?.mode === "already-zero") return `${label}：已在 0 点，零点有效`;
  if (heightResult?.mode === "set-zero") return `${label}：已同步当前位置为 0 点`;
  return `${label}：已下发`;
}

function updateBackgroundActionStatus(status) {
  if (!pendingBackgroundAction || !status || typeof status !== "object") return;
  const operationId = String(status?.operation_id || "");
  if (!operationId || operationId !== pendingBackgroundAction.operationId) return;
  const state = String(status.state || "").toLowerCase();
  if (!["completed", "failed"].includes(state)) return;

  const action = pendingBackgroundAction.action;
  const label = actionLabel(action);
  const result = status.result && typeof status.result === "object"
    ? { ...status.result, action }
    : { ok: state === "completed", action };
  const resultState = String(result.state || "").toLowerCase();
  if (["unavailable", "diagnostic_only"].includes(resultState)) {
    const message = `${label}：采集完成，但测量不可用 - ${actionErrorDetail(result)}`;
    setActionFeedback(message, "warn");
    rememberUiEvent(message, "warn");
    pendingBackgroundAction = null;
    refreshResults(false);
    return;
  }
  if (state === "completed") {
    const message = `${label}\uff1a\u6267\u884c\u5b8c\u6210`;
    setActionFeedback(message, "ok");
    rememberUiEvent(message, "info");
  } else {
    const message = `${label}\uff1a\u6267\u884c\u5931\u8d25`;
    setActionFeedback(`${message}\uff0c\u8be6\u60c5\u89c1\u4e8b\u4ef6\u8bb0\u5f55`, "error");
    rememberUiEvent(`${message} - ${actionErrorDetail(result)}`, "error");
  }
  pendingBackgroundAction = null;
}

function axisIsFaulted(axis) {
  return Boolean(latestStatus?.motion?.[axis]?.fault);
}

function buildControlPayload() {
  const values = {
    pan: controlDraft.pan,
    tilt: controlDraft.tilt,
    turntable: controlDraft.turntable,
    height: controlDraft.height,
  };
  const payload = {};
  const axesToSend = new Set(controlDraft.dirtyAxes);
  axesToSend.forEach((axis) => {
    if (Object.prototype.hasOwnProperty.call(values, axis)) {
      payload[axis] = values[axis];
    }
  });
  return payload;
}

function controlResultIsFinished(result) {
  if (!result || result.ok === false || result.background || result.skipped) return false;
  const unfinishedStates = new Set(["running", "accepted", "busy", "pending", "skipped"]);
  if (unfinishedStates.has(String(result.state || "").toLowerCase())) return false;
  if (Array.isArray(result.pending_axes) && result.pending_axes.length) return false;
  return !Object.values(result.results || {}).some((item) => (
    item?.skipped || unfinishedStates.has(String(item?.state || "").toLowerCase())
  ));
}

function markSuccessfulControlAxesClean(result, sentRevisions = null) {
  const axes = successfulAxesFromResult(result);
  markControlAxesClean(axes, sentRevisions);
}

async function postJson(path, payload, timeoutMs = 45000) {
  const controller = new AbortController();
  const timer = window.setTimeout(() => controller.abort(), timeoutMs);
  try {
    const response = await fetch(path, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(payload),
      signal: controller.signal,
    });
    const data = await response.json().catch(() => ({}));
    if (!response.ok) throw new Error(data.error || `HTTP ${response.status}`);
    return data;
  } finally {
    window.clearTimeout(timer);
  }
}

function highlightTerminalToken(token, kind = "info") {
  const raw = String(token ?? "");
  const text = raw.trim();
  if (!text) return "";
  if (kind === "command") return "term-command";
  if (kind === "error") return "term-error";

  const normalized = text
    .replace(/^[^\w+\-.]+|[^\w+\-.]+$/g, "")
    .toLowerCase();

  if (
    /^(err|error|failed|fail|failure|fault|timeout|stopped|rejected|protect|wrong|unavailable)$/.test(normalized)
    || /失败|错误|故障|急停|无应答|超时|阻断|异常/.test(text)
  ) {
    return "term-error";
  }
  if (
    /^(warn|warning|fallback|retry|retries|recover|recovering|skipped|ignored|busy|partial|latched|probe)$/.test(normalized)
    || /警告|重试|跳过|等待|部分|忽略|正忙|未完成/.test(text)
  ) {
    return "term-warn";
  }
  if (
    /^(ok|done|success|successful|online|normal|applied|started|complete|completed|ready|live)$/.test(normalized)
    || /成功|完成|已下发|正常|在线|就绪|启动/.test(text)
  ) {
    return "term-ok";
  }
  if (
    /^(turntable|height|linear|pan|tilt|gimbal|mks\d*|can|canfd|uart\d*|gpio\w*|rt-thread|rtthread)$/.test(normalized)
    || /转盘|高度|线轨|云台|舵机/.test(text)
  ) {
    return "term-axis";
  }
  if (
    /^[a-z_][\w.-]*=/i.test(text)
    || /^0x[0-9a-f]+$/i.test(normalized)
    || /^-?\d+(\.\d+)?(mm|deg|mdeg|um|ms|s|%)?$/i.test(normalized)
  ) {
    return "term-key";
  }
  if (/^(msh|rtpa_[\w_]+|mks_[\w_]+|gimbal_[\w_]+)$/.test(normalized)) {
    return "term-command";
  }
  return "";
}

function appendHighlightedTerminalText(container, text, kind = "info") {
  const fragment = document.createDocumentFragment();
  String(text ?? "").split(/(\s+)/).forEach((part) => {
    if (!part) return;
    if (/^\s+$/.test(part)) {
      fragment.appendChild(document.createTextNode(part));
      return;
    }
    const className = highlightTerminalToken(part, kind);
    if (!className) {
      fragment.appendChild(document.createTextNode(part));
      return;
    }
    const span = document.createElement("span");
    span.className = className;
    span.textContent = part;
    fragment.appendChild(span);
  });
  container.appendChild(fragment);
}

function mshIsScrolledToBottom(output) {
  if (!output) return true;
  return output.scrollHeight - output.scrollTop - output.clientHeight <= MSH_SCROLL_BOTTOM_EPSILON;
}

function syncMshJumpLatestButton() {
  const button = $("msh-jump-latest");
  if (!button) return;
  const show = !mshAutoFollow && mshUnreadWhilePinned;
  button.hidden = !show;
  button.classList.toggle("is-visible", show);
}

function scrollMshToLatest({ smooth = false } = {}) {
  const output = $("msh-output");
  if (!output) return;
  mshAutoFollow = true;
  mshUnreadWhilePinned = false;
  output.scrollTo({
    top: output.scrollHeight,
    behavior: smooth ? "smooth" : "auto",
  });
  syncMshJumpLatestButton();
}

function initMshScrollLock() {
  const output = $("msh-output");
  const button = $("msh-jump-latest");
  if (!output) return;

  output.addEventListener("scroll", () => {
    if (mshIsScrolledToBottom(output)) {
      mshAutoFollow = true;
      mshUnreadWhilePinned = false;
    } else {
      mshAutoFollow = false;
    }
    syncMshJumpLatestButton();
  }, { passive: true });

  button?.addEventListener("click", () => scrollMshToLatest({ smooth: true }));
  syncMshJumpLatestButton();
}

function trimMshOutput(output) {
  if (!output) return false;
  const text = String(output.textContent || "");
  if (text.length <= MSH_OUTPUT_MAX_CHARS && output.childNodes.length <= MSH_OUTPUT_MAX_NODES) {
    return false;
  }

  const content = text.replaceAll(MSH_TRUNCATION_NOTICE, "");
  const tailBudget = Math.max(0, MSH_OUTPUT_MAX_CHARS - MSH_TRUNCATION_NOTICE.length);
  const tail = content.slice(-tailBudget);
  output.replaceChildren();

  const notice = document.createElement("span");
  notice.className = "msh-truncation-notice";
  notice.textContent = MSH_TRUNCATION_NOTICE;
  output.appendChild(notice);
  appendHighlightedTerminalText(output, tail, "console");
  return true;
}

function appendMshOutput(text, kind = "info") {
  const output = $("msh-output");
  if (!output) return;
  const shouldFollow = mshAutoFollow || mshIsScrolledToBottom(output);
  const prefix = kind === "command" ? "\n> " : kind === "error" ? "\n! " : "";
  appendHighlightedTerminalText(output, `${prefix}${text}`, kind);
  if (!output.textContent.endsWith("\n")) {
    output.appendChild(document.createTextNode("\n"));
  }
  trimMshOutput(output);
  if (shouldFollow) {
    scrollMshToLatest();
  } else {
    mshUnreadWhilePinned = true;
    syncMshJumpLatestButton();
  }
}

function appendMshPrompt() {
  appendMshOutput("msh />");
}

function clearMshOutput() {
  const output = $("msh-output");
  if (output) {
    output.replaceChildren();
    appendHighlightedTerminalText(output, MSH_READY_TEXT);
    mshAutoFollow = true;
    mshUnreadWhilePinned = false;
    output.scrollTop = 0;
    syncMshJumpLatestButton();
  }
  lastMshConsoleSeq = Number(latestStatus?.rtthread?.msh_console?.write_seq || 0);
  lastMshConsoleText = String(latestStatus?.rtthread?.msh_console?.output || "");
  setMshState("等待命令", "idle");
}

function mshConsoleDeltaText(previousText, nextText) {
  const previous = String(previousText || "");
  const next = String(nextText || "");
  if (!next || next === previous) return "";
  if (!previous) return next;
  if (next.startsWith(previous)) return next.slice(previous.length);

  const maxOverlap = Math.min(previous.length, next.length);
  for (let length = maxOverlap; length > 0; length -= 1) {
    if (previous.endsWith(next.slice(0, length))) {
      return next.slice(length);
    }
  }
  return next;
}

function appendMshConsoleLog(consoleLog) {
  if (!consoleLog?.available) return;
  const writeSeq = Number(consoleLog.write_seq || 0);
  if (!Number.isFinite(writeSeq) || writeSeq === lastMshConsoleSeq) return;
  const text = String(consoleLog.output || "");
  if (!text) {
    lastMshConsoleSeq = writeSeq;
    lastMshConsoleText = "";
    return;
  }
  const chunk = mshConsoleDeltaText(lastMshConsoleText, text);
  if (chunk) {
    appendMshOutput(chunk, "console");
  }
  lastMshConsoleText = text;
  lastMshConsoleSeq = writeSeq;
}

function setMshState(text, state = "idle") {
  const target = $("msh-state");
  if (!target) return;
  target.textContent = text;
  target.dataset.state = state;
}

function rememberMshHistory(command) {
  const trimmed = String(command || "").trim();
  if (!trimmed) return;
  if (mshHistory[0] !== trimmed) {
    mshHistory.unshift(trimmed);
    mshHistory.splice(50);
    try {
      window.localStorage?.setItem(MSH_HISTORY_STORAGE_KEY, JSON.stringify(mshHistory));
    } catch (_) {
      // Ignore storage failures; in-memory history still works.
    }
  }
  mshHistoryIndex = 0;
  mshHistoryDraft = "";
}

function loadMshHistory() {
  try {
    const saved = JSON.parse(window.localStorage?.getItem(MSH_HISTORY_STORAGE_KEY) || "[]");
    if (Array.isArray(saved)) {
      mshHistory.splice(0, mshHistory.length, ...saved.filter((item) => typeof item === "string" && item.trim()).slice(0, 50));
    }
  } catch (_) {
    mshHistory.splice(0);
  }
  mshHistoryIndex = 0;
  mshHistoryDraft = "";
}

function submitMshInput(input) {
  if (!input) return;
  const command = input.value;
  rememberMshHistory(command);
  input.value = "";
  postMshCommand(command);
}

function browseMshHistory(event) {
  const input = event.currentTarget;
  if (!input) return;

  if (event.key === "ArrowUp") {
    if (!mshHistory.length) return;
    event.preventDefault();
    if (mshHistoryIndex === 0) {
      mshHistoryDraft = input.value;
    }
    mshHistoryIndex = Math.min(mshHistoryIndex + 1, mshHistory.length);
    input.value = mshHistory[mshHistoryIndex - 1] || "";
    input.setSelectionRange(input.value.length, input.value.length);
    return;
  }

  if (event.key === "ArrowDown") {
    if (!mshHistory.length || mshHistoryIndex === 0) return;
    event.preventDefault();
    mshHistoryIndex -= 1;
    input.value = mshHistoryIndex === 0 ? mshHistoryDraft : mshHistory[mshHistoryIndex - 1] || "";
    input.setSelectionRange(input.value.length, input.value.length);
  }
}

async function postMshCommand(command, confirmToken = "", echoCommand = true) {
  const trimmed = String(command || "").trim();
  if (!trimmed) {
    appendMshPrompt();
    setMshState("等待命令", "idle");
    return;
  }

  if (echoCommand) {
    appendMshOutput(trimmed, "command");
  }
  setMshState("执行中", "busy");

  if (IS_FILE_PREVIEW) {
    appendMshOutput("file preview: 请在板端 8088 服务中执行真实 MSH。", "error");
    setMshState("预览模式", "warn");
    return;
  }

  try {
    const result = await postJson(`${API_ROOT}/api/msh`, {
      command: trimmed,
      timeout_ms: 5000,
      confirm_token: confirmToken,
    }, 12000);

    if (result.requires_confirmation && result.confirm_token && !confirmToken) {
      setMshState("等待确认", "warn");
      const ok = window.confirm(`确认执行 MSH 命令？\n\n${trimmed}`);
      if (ok) {
        await postMshCommand(trimmed, result.confirm_token, false);
      } else {
        appendMshOutput("已取消。", "error");
        setMshState("已取消", "warn");
      }
      return;
    }

    if (String(result.state || "").toLowerCase() === "busy") {
      appendMshOutput(result.warning || result.error || "联动任务运行中，MSH 运动命令已阻断。", "warn");
      setMshState("联动忙", "busy");
      rememberUiEvent(`MSH 已阻断：${trimmed}`, "warn");
      return;
    }

    const outputText = result.output ?? result.stdout ?? result.stderr ?? result.text ?? result.log ?? "";
    if (outputText) {
      appendMshOutput(outputText);
    } else if (result.ok !== false) {
      appendMshOutput("命令完成，无文本输出。", "ok");
    }
    if (result.truncated) {
      appendMshOutput("输出已截断。", "error");
    }
    if (result.ok === false) {
      appendMshOutput(result.error || `命令返回 ${result.result ?? "失败"}`, "error");
      setMshState("执行失败", "error");
      rememberUiEvent(`MSH 执行失败：${trimmed}`, "error");
    } else {
      setMshState("执行完成", "ok");
      rememberUiEvent(`MSH 执行完成：${trimmed}`, "info");
    }
  } catch (err) {
    const message = err.name === "AbortError" ? "执行超时" : err.message;
    appendMshOutput(message, "error");
    setMshState("执行失败", "error");
    rememberUiEvent(`MSH 执行失败：${trimmed} - ${message}`, "error");
  } finally {
    await refresh();
  }
}

async function postAction(action) {
  const label = actionLabel(action);
  const isEventsClear = action === "events-clear";
  if (!isEventsClear && (actionRequestBusy || controlRequestBusy)) {
    rememberUiEvent(`${label}：上一条命令未完成，已忽略重复点击`, "warn");
    return;
  }
  setActionRequestBusy(true);
  const locksCaptureControls = action === "scan-4" || action === "camera-reconnect";
  if (locksCaptureControls) {
    setCaptureControlsBusy(true);
  }
  setActionFeedback(`${label}：正在执行...`, "busy");
  if (IS_FILE_PREVIEW) {
    if (isEventsClear) {
      uiEvents.length = 0;
      previewStatus.events = [];
      setActionFeedback("事件记录：已清空", "ok");
      renderShell(previewStatus);
      setActionRequestBusy(false);
      return;
    }
    previewStatus.events.unshift({ time: "--", level: "warn", message: `preview action: ${action}` });
    setActionFeedback(`${label}：预览模式`, "warn");
    renderShell(previewStatus);
    if (locksCaptureControls) {
      setCaptureControlsBusy(false);
    }
    setActionRequestBusy(false);
    return;
  }

  try {
    const timeoutMs = action === "scan-4" ? 180000 : action === "camera-reconnect" ? 120000 : 45000;
    const result = await postJson(`${API_ROOT}/api/action`, { action }, timeoutMs);
    const state = actionResultState(result);
    if (
      result.background
      && result.accepted === true
      && result.dispatched === true
      && String(result.state || "").toLowerCase() === "running"
      && result.operation_id
    ) {
      pendingBackgroundAction = {
        action,
        operationId: String(result.operation_id),
      };
    }
    if (isEventsClear && result.ok !== false) {
      uiEvents.length = 0;
      if (latestStatus && Array.isArray(latestStatus.events)) {
        latestStatus.events = [];
      }
      setActionFeedback("事件记录：已清空", "ok");
      renderEvents([]);
    } else {
      setActionFeedback(actionResultMessage(action, result), state);
      rememberUiEvent(actionResultEvent(label, result), state === "ok" ? "info" : state);
    }
  } catch (err) {
    const message = err.name === "AbortError" ? "执行超时" : err.message;
    setActionFeedback(`${label}：执行失败，详情见事件记录`, "error");
    rememberUiEvent(`${label}：执行失败 - ${message}`, "error");
  } finally {
    await refresh();
    if (["scan-4"].includes(action)) {
      await refreshResults(false);
    }
    if (locksCaptureControls && !latestStatus?.vision?.capture?.busy) {
      setCaptureControlsBusy(false);
    }
    setActionRequestBusy(false);
  }
}

async function postControl() {
  if (actionRequestBusy) {
    rememberUiEvent("发送当前值：上一条命令未完成，已忽略重复点击", "warn");
    return;
  }
  if (controlRequestBusy) {
    controlResendQueued = true;
    setActionFeedback("\u53d1\u9001\u5f53\u524d\u503c\uff1a\u65b0\u76ee\u6807\u5df2\u6392\u961f", "busy");
    return;
  }
  setControlRequestBusy(true);
  clearRealtimeTimer();
  syncDraftFromInputs();
  const control = buildControlPayload();
  const requestRevisions = controlRevisionSnapshot(Object.keys(control));
  setActionFeedback("发送当前值：正在执行...", "busy");
  rememberUiEvent("发送当前值：开始执行", "info");
  if (!Object.keys(control).length) {
    setActionFeedback("发送当前值：没有可下发的目标", "warn");
    rememberUiEvent("发送当前值：没有可下发的目标", "warn");
    setControlRequestBusy(false);
    return;
  }
  if (IS_FILE_PREVIEW) {
    previewStatus.events.unshift({
      time: "--",
      level: "warn",
      message: `preview control: pan=${controlDraft.pan} tilt=${controlDraft.tilt} turntable=${controlDraft.turntable} height=${controlDraft.height}`,
    });
    setActionFeedback("发送当前值：预览模式", "warn");
    markControlClean(requestRevisions);
    renderShell(previewStatus);
    setControlRequestBusy(false);
    return;
  }

  try {
    const result = await postJson(`${API_ROOT}/api/action`, {
      action: "apply-control",
      control: {
        ...control,
        realtime: Boolean($("realtime-follow")?.checked),
      },
    });
    const state = actionResultState(result);
    setActionFeedback(actionResultMessage("apply-control", result), state);
    rememberUiEvent(actionResultEvent("发送当前值", result), state === "ok" ? "info" : state);
    if (controlResultIsFinished(result)) {
      markControlClean(requestRevisions);
    } else if (result.partial_ok || actionHasPartialResult(result)) {
      markSuccessfulControlAxesClean(result, requestRevisions);
    }
  } catch (err) {
    const message = err.name === "AbortError" ? "执行超时" : err.message;
    setActionFeedback("发送当前值：执行失败，详情见事件记录", "error");
    rememberUiEvent(`发送当前值：执行失败 - ${message}`, "error");
  } finally {
    await refresh();
    const shouldResend = controlResendQueued && controlAxesChangedSince(requestRevisions);
    controlResendQueued = false;
    setControlRequestBusy(false);
    if (shouldResend) {
      window.setTimeout(() => postControl(), 0);
    }
  }
}

function resetDraft() {
  clearRealtimeTimer();
  controlDraft.pan = 0;
  controlDraft.tilt = 0;
  controlDraft.turntable = 0;
  controlDraft.height = 120;
  syncInputsFromDraft();
  markControlClean();
  setActionFeedback("重置草稿：已恢复默认值", "ok");
  rememberUiEvent("重置草稿：已恢复默认值", "info");
  refresh();
}

function withCacheBust(url) {
  if (!url) return "";
  if (url.startsWith("data:") || url.endsWith(".mjpg")) return url;
  const joiner = url.includes("?") ? "&" : "?";
  return `${url}${joiner}t=${Date.now()}`;
}

function currentRgbStreamUrl(media) {
  if (IS_FILE_PREVIEW) return "";
  if (media?.rgb_stream?.live === false) return "";
  const streamUrl = media?.rgb_stream?.url || "";
  if (streamUrl) {
    if (streamUrl.startsWith("http://") || streamUrl.startsWith("https://")) return streamUrl;
    if (streamUrl === "/api/vision/rgb-stream") {
      return `http://${window.location.hostname}:8080/stream.mjpg`;
    }
    return streamUrl;
  }
  return "";
}

function currentDepthStreamUrl(media) {
  if (IS_FILE_PREVIEW) return "";
  if (media?.depth_stream?.live === false) return "";
  const streamUrl = media?.depth_stream?.url || "";
  if (streamUrl) {
    if (streamUrl.startsWith("http://") || streamUrl.startsWith("https://")) return streamUrl;
    if (streamUrl === "/api/vision/depth-stream") {
      return `http://${window.location.hostname}:8080/depth.mjpg`;
    }
    return streamUrl;
  }
  return "";
}

function freshMediaUrl(item) {
  if (!item?.url) return "";
  if (item.fresh === false || item.stale === true) return "";
  if (item.exists === false) return "";
  return item.url;
}

function resolveVisionSrc(media, mode) {
  if (mode === "depth") {
    return currentDepthStreamUrl(media) || freshMediaUrl(media?.depth) || PREVIEW_RGB;
  }
  return currentRgbStreamUrl(media) || freshMediaUrl(media?.rgb) || PREVIEW_RGB;
}

function setImageSrc(imageId, rawUrl, mode) {
  const image = $(imageId);
  if (!image || !rawUrl) return;
  const src = withCacheBust(rawUrl);
  if (lastVisionSrc[mode] === src) return;
  lastVisionSrc[mode] = src;
  image.src = src;
}

function hideVisionRoi() {
  const roiEl = $("vision-roi");
  const stage = document.querySelector(".vision-stage");
  if (roiEl) roiEl.hidden = true;
  if (stage) stage.classList.remove("has-roi");
  latestVisionRoiHidden = true;
}

function imageFitRect(container, imageWidth, imageHeight) {
  const width = container?.clientWidth || 0;
  const height = container?.clientHeight || 0;
  const srcW = Number(imageWidth);
  const srcH = Number(imageHeight);
  if (!width || !height || !Number.isFinite(srcW) || !Number.isFinite(srcH) || srcW <= 0 || srcH <= 0) {
    return null;
  }
  const containerRatio = width / height;
  const imageRatio = srcW / srcH;
  if (containerRatio > imageRatio) {
    const fittedHeight = height;
    const fittedWidth = fittedHeight * imageRatio;
    return { left: (width - fittedWidth) / 2, top: 0, width: fittedWidth, height: fittedHeight };
  }
  const fittedWidth = width;
  const fittedHeight = fittedWidth / imageRatio;
  return { left: 0, top: (height - fittedHeight) / 2, width: fittedWidth, height: fittedHeight };
}

function renderVisionRoi(data, hiddenByMedia = false) {
  const roiEl = $("vision-roi");
  const stage = document.querySelector(".vision-stage");
  const roi = data.vision?.roi || previewStatus.vision.roi;
  if (!roiEl || !stage || hiddenByMedia || !roi?.visible) {
    hideVisionRoi();
    return;
  }

  const imageWidth = Number(roi.image_width);
  const imageHeight = Number(roi.image_height);
  const fit = imageFitRect(stage, imageWidth, imageHeight);
  const projection = roi.projection;
  if (fit && projection?.available && Array.isArray(projection.base_ring) && Array.isArray(projection.top_ring)) {
    let svg = roiEl.querySelector(".vision-roi-projection");
    if (!svg) {
      svg = document.createElementNS("http://www.w3.org/2000/svg", "svg");
      svg.classList.add("vision-roi-projection");
      svg.innerHTML = `
        <polygon class="vision-roi-volume"></polygon>
        <polyline class="vision-roi-ring vision-roi-ring-top"></polyline>
        <polyline class="vision-roi-ring vision-roi-ring-base"></polyline>
        <line class="vision-roi-side vision-roi-side-left"></line>
        <line class="vision-roi-side vision-roi-side-right"></line>
        <line class="vision-roi-center-axis"></line>`;
      roiEl.prepend(svg);
    }
    const finiteRing = (ring) => ring
      .map((point) => [Number(point?.[0]), Number(point?.[1])])
      .filter((point) => Number.isFinite(point[0]) && Number.isFinite(point[1]));
    const finitePoint = (point) => {
      const value = [Number(point?.[0]), Number(point?.[1])];
      return value.every(Number.isFinite) ? value : null;
    };
    const baseRing = finiteRing(projection.base_ring);
    const topRing = finiteRing(projection.top_ring);
    const baseCenter = finitePoint(projection.base_center);
    const topCenter = finitePoint(projection.top_center);
    if (baseRing.length >= 8 && topRing.length >= 8 && baseCenter && topCenter) {
      const pointsText = (ring, close = false) => {
        const values = close ? [...ring, ring[0]] : ring;
        return values.map((point) => `${point[0].toFixed(2)},${point[1].toFixed(2)}`).join(" ");
      };
      const leftBase = baseRing.reduce((best, point) => point[0] < best[0] ? point : best);
      const rightBase = baseRing.reduce((best, point) => point[0] > best[0] ? point : best);
      const leftTop = topRing.reduce((best, point) => point[0] < best[0] ? point : best);
      const rightTop = topRing.reduce((best, point) => point[0] > best[0] ? point : best);
      const hull = [leftTop, rightTop, rightBase, leftBase];
      const setLine = (selector, start, end) => {
        const line = svg.querySelector(selector);
        line.setAttribute("x1", start[0]);
        line.setAttribute("y1", start[1]);
        line.setAttribute("x2", end[0]);
        line.setAttribute("y2", end[1]);
      };
      svg.setAttribute("viewBox", `0 0 ${imageWidth} ${imageHeight}`);
      svg.querySelector(".vision-roi-volume").setAttribute("points", pointsText(hull));
      svg.querySelector(".vision-roi-ring-top").setAttribute("points", pointsText(topRing, true));
      svg.querySelector(".vision-roi-ring-base").setAttribute("points", pointsText(baseRing, true));
      setLine(".vision-roi-side-left", leftTop, leftBase);
      setLine(".vision-roi-side-right", rightTop, rightBase);
      setLine(".vision-roi-center-axis", topCenter, baseCenter);
      roiEl.classList.add("is-projected");
      roiEl.style.left = `${fit.left.toFixed(1)}px`;
      roiEl.style.top = `${fit.top.toFixed(1)}px`;
      roiEl.style.width = `${fit.width.toFixed(1)}px`;
      roiEl.style.height = `${fit.height.toFixed(1)}px`;
      roiEl.title = `标定三维圆柱 ${projection.radius_mm || "--"}mm / ${projection.height_mm || "--"}mm`;
      roiEl.hidden = false;
      stage.classList.add("has-roi");
      latestVisionRoiHidden = false;
      return;
    }
  }
  roiEl.classList.remove("is-projected");
  const x = Number(roi.x);
  const y = Number(roi.y);
  const w = Number(roi.w);
  const h = Number(roi.h);
  if (!fit || !Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(w) || !Number.isFinite(h) || w <= 0 || h <= 0) {
    hideVisionRoi();
    return;
  }

  const boundedX = Math.min(imageWidth, Math.max(0, x));
  const boundedY = Math.min(imageHeight, Math.max(0, y));
  const boundedW = Math.min(w, imageWidth - boundedX);
  const boundedH = Math.min(h, imageHeight - boundedY);
  if (boundedW <= 0 || boundedH <= 0) {
    hideVisionRoi();
    return;
  }
  const detectedLeft = fit.left + (boundedX / imageWidth) * fit.width;
  const baseTop = fit.top + (boundedY / imageHeight) * fit.height;
  const baseWidth = boundedW / imageWidth * fit.width;
  const baseHeight = Math.min(baseWidth * 0.72, boundedH / imageHeight * fit.height);
  const topWidth = Math.min(fit.width, baseWidth * 1.36);
  const baseCenter = detectedLeft + baseWidth / 2;
  const left = Math.max(fit.left, baseCenter - topWidth / 2);
  const width = Math.min(topWidth, fit.left + fit.width - left);
  const top = fit.top;
  const height = Math.min(fit.height, Math.max(baseHeight, baseTop + baseHeight - top));

  roiEl.style.left = `${left.toFixed(1)}px`;
  roiEl.style.top = `${top.toFixed(1)}px`;
  roiEl.style.width = `${width.toFixed(1)}px`;
  roiEl.style.height = `${height.toFixed(1)}px`;
  roiEl.style.setProperty("--roi-base-height", `${baseHeight.toFixed(1)}px`);
  roiEl.style.setProperty("--roi-base-width", `${baseWidth.toFixed(1)}px`);
  roiEl.style.setProperty("--roi-base-left", `${Math.max(0, baseCenter - baseWidth / 2 - left).toFixed(1)}px`);
  const calibration = roi.calibration || {};
  const offsetX = Number(calibration.offset_x_px || 0);
  const offsetY = Number(calibration.offset_y_px || 0);
  const expand = Number(calibration.expand_px || 0);
  const calibrationText = (offsetX || offsetY || expand)
    ? ` offset=(${offsetX}, ${offsetY}) expand=${expand}px`
    : "";
  roiEl.title = `${roi.source || "ROI"} ${Math.round((Number(roi.confidence) || 0) * 100)}%${calibrationText}`;
  roiEl.hidden = false;
  stage.classList.add("has-roi");
  latestVisionRoiHidden = false;
}

function captureActivityDots(now = Date.now()) {
  const frame = Math.floor(now / 360) % CAPTURE_DOT_FRAMES.length;
  return CAPTURE_DOT_FRAMES[frame];
}

function captureConnectionLabel(data = latestStatus) {
  const capture = data?.vision?.capture || {};
  if (!capture?.busy) return "";
  return `${VISION_CAPTURE_LABEL}${captureActivityDots() || "..."}`;
}

function updateConnectionCaptureDots() {
  const label = captureConnectionLabel(latestStatus);
  if (label) setText("connection", label);
}

function updateVisionCaptureDots() {
  const dots = $("vision-capture-dots");
  if (dots) dots.textContent = captureActivityDots();
  updateConnectionCaptureDots();
}

function setVisionCaptureIndicatorTimer(active) {
  if (active && !visionCaptureIndicatorTimer) {
    visionCaptureIndicatorTimer = window.setInterval(updateVisionCaptureDots, 360);
  } else if (!active && visionCaptureIndicatorTimer) {
    window.clearInterval(visionCaptureIndicatorTimer);
    visionCaptureIndicatorTimer = null;
  }
}

function renderVisionCaptureIndicator(data) {
  const indicator = $("vision-capture-indicator");
  if (!indicator) return;
  const label = indicator.querySelector(".vision-capture-label");
  const capture = data.vision?.capture || previewStatus.vision.capture || {};
  const active = Boolean(capture.busy);
  indicator.hidden = !active;
  indicator.classList.toggle("is-active", active);
  setVisionCaptureIndicatorTimer(active);
  if (active) {
    if (label) label.textContent = VISION_CAPTURE_LABEL;
    updateVisionCaptureDots();
  }
}

function bindVisionFallback() {
  [
    ["vision-rgb", "rgb"],
    ["vision-depth", "depth"],
  ].forEach(([imageId, mode]) => {
    const image = $(imageId);
    if (!image || image.dataset.fallbackBound === "1") return;
    image.dataset.fallbackBound = "1";
    image.addEventListener("error", () => {
      const fallbackSrc = withCacheBust(PREVIEW_RGB);
      if (image.src !== fallbackSrc) {
        lastVisionSrc[mode] = fallbackSrc;
        image.src = fallbackSrc;
      }
      image.closest(".vision-frame")?.classList.add("is-placeholder");
    });
  });
}

function renderVisionMedia(data) {
  const media = data.vision?.media || previewStatus.vision.media;
  const isDepth = visionMode === "depth";
  const rgbFrame = document.querySelector(".vision-rgb");
  const depthFrame = document.querySelector(".vision-depth");
  const stage = document.querySelector(".vision-stage");
  const rawSrc = resolveVisionSrc(media, visionMode);

  const isPlaceholder = rawSrc === PREVIEW_RGB;

  bindVisionFallback();
  if (stage) stage.dataset.visionMode = visionMode;
  if (stage) stage.dataset.visionState = isPlaceholder ? "placeholder" : (data.vision?.camera_status?.state || "online");
  if (rgbFrame) rgbFrame.classList.toggle("active", !isDepth);
  if (depthFrame) depthFrame.classList.toggle("active", isDepth);
  if (rgbFrame) rgbFrame.setAttribute("aria-hidden", String(isDepth));
  if (depthFrame) depthFrame.setAttribute("aria-hidden", String(!isDepth));
  if (rgbFrame) rgbFrame.classList.toggle("is-placeholder", !isDepth && isPlaceholder);
  if (depthFrame) depthFrame.classList.toggle("is-placeholder", isDepth && isPlaceholder);

  setImageSrc(isDepth ? "vision-depth" : "vision-rgb", rawSrc, visionMode);
  renderVisionRoi(data, isPlaceholder);
  renderVisionCaptureIndicator(data);

  document.querySelectorAll(".vision-mode").forEach((button) => {
    const active = button.dataset.visionMode === visionMode;
    button.classList.toggle("active", active);
    button.setAttribute("aria-selected", active ? "true" : "false");
    button.tabIndex = active ? 0 : -1;
  });
}

function setVisionMode(nextMode) {
  visionMode = nextMode === "depth" ? "depth" : "rgb";
  refresh();
}

function renderConnection(data) {
  const fallback = isFallbackStatus(data);
  const captureLabel = captureConnectionLabel(data);
  const label = captureLabel || (fallback ? backendLabel(data) : "在线");
  setText("connection", label);
  setText("sidebar-backend", backendLabel(data));
  setText("sidebar-host", data.host || "--");
  setText("sidebar-time", data.time || "--");

  const el = $("connection");
  if (el) {
    el.style.color = captureLabel || fallback ? "var(--amber)" : "var(--cyan)";
  }
  document.body.classList.toggle("fallback-data", fallback);
}

function renderRtThreadRuntime(data) {
  const runtime = data.rtthread?.runtime || {};
  const available = Boolean(runtime.available);
  const heapUsed = Number(runtime.heap_used_bytes);
  const heapTotal = Number(runtime.heap_total_bytes);
  const heapUsage = fmtRuntimePercent(runtime.heap_usage_percent);
  const heapText = available && Number.isFinite(heapUsed) && Number.isFinite(heapTotal) && heapTotal > 0
    ? `${fmtBytes(heapUsed)} / ${fmtBytes(heapTotal)} (${heapUsage})`
    : "--";

  const runtimeError = String(runtime.error || "");
  const runtimeLabel = available
    ? "统计在线"
    : runtimeError.includes("fast status")
      ? "统计关闭"
      : "等待统计";
  setText("rt-thread-runtime-state", runtimeLabel);
  setText("rt-thread-cpu", fmtRuntimePercent(runtime.cpu_usage_percent));
  setText("rt-thread-idle", fmtRuntimePercent(runtime.cpu_idle_percent));
  setText("rt-thread-heartbeat", available ? Number(runtime.heartbeat || 0).toLocaleString() : "--");
  setText("rt-thread-threads", available ? String(runtime.thread_count ?? "--") : "--");
  setText("rt-thread-uptime", available ? `${fmt(runtime.uptime_s, 1)} s` : "--");
  setText("rt-thread-tick", available ? `${runtime.tick_hz || "--"} Hz` : "--");
  setText("rt-thread-heap", heapText);
  setText("rt-thread-boot", available ? String(runtime.boot_count ?? "--") : "--");
  setGaugeValue("rt-thread-cpu", available ? runtime.cpu_usage_percent : null, 100);
  setGaugeValue("rt-thread-idle", available ? runtime.cpu_idle_percent : null, 100);
  setGaugeValue("rt-thread-heartbeat", available ? Number(runtime.heartbeat || 0) % 100 : null, 100);
  setGaugeValue("rt-thread-threads", available ? runtime.thread_count : null, 16);
}

function renderStatus(data) {
  renderConnection(data);
  renderVisionMedia(data);
  renderRtThreadRuntime(data);
  appendMshConsoleLog(data.rtthread?.msh_console);
  renderCaptureStatus(data);

  const m = data.vision?.measurement || {};
  const size = m.size_mm || [];
  const measurementAvailable = m.measurement_available === true;
  const warpAvailable = measurementAvailable && m.warp_available === true;
  setText("dim-x", measurementAvailable ? fmt(m.length_mm ?? size[0], 1) : "--");
  setText("dim-z", measurementAvailable ? fmt(m.width_mm ?? size[2], 1) : "--");
  setText("dim-y", measurementAvailable ? fmt(m.height_mm ?? size[1], 2) : "--");
  setText("warp", warpAvailable ? fmt(m.warp_mm, 3) : "--");

  const motion = data.motion || {};
  const axisList = $("axis-list");
  if (axisList) {
    axisList.innerHTML = renderMotionTwin(motion);
  }

  setText("camera", data.vision?.camera);
  setText("rgb-mode", data.vision?.rgb_mode);
  setText("depth-mode", data.vision?.depth_mode);
  setText("points-raw", m.points_raw?.toLocaleString?.() || m.points_raw || "--");
  setText("points-filtered", m.points_filtered?.toLocaleString?.() || m.points_filtered || "--");
  setText("crop-rule", m.crop_rule);

  setText("host", data.host);
  setText("ips", (data.ips || []).join(" / "));
  setText("uptime", `${Math.round((data.uptime_s || 0) / 60)} min`);
  const mem = data.memory || {};
  const total = mem.MemTotal || 0;
  const avail = mem.MemAvailable || 0;
  setText("memory", `${Math.round(avail / 1024)} / ${Math.round(total / 1024)} MB`);
  const system = data.system || {};
  const load = system.loadavg || {};
  const cpu = system.cpu || {};
  const peripherals = system.peripherals || {};
  const gpu = peripherals.gpu || {};
  const npu = peripherals.npu || {};
  setText("hero-soc-temp", fmtSocTemp(data.thermal));
  setText("hero-cpu-usage", fmtPercent(cpu.usage_percent));
  setText("hero-gpu-load", fmtPercent(gpu.load_percent));
  setText("hero-npu-load", fmtNpuLoad(npu));
  const socTemps = [data.thermal?.littlecore, data.thermal?.gpu, data.thermal?.npu]
    .map((value) => Number(value))
    .filter((value) => Number.isFinite(value));
  setGaugeValue("hero-soc-temp", socTemps.length ? Math.max(...socTemps) : null, 85);
  setGaugeValue("hero-cpu-usage", cpu.usage_percent, 100);
  setGaugeValue("hero-gpu-load", gpu.load_percent, 100);
  setGaugeValue("hero-npu-load", npu.active === false ? 0 : npu.load_percent, 100);
  setText("cpu-load", `${fmt(load["1m"], 2)} / ${fmt(load["5m"], 2)} / ${fmt(load["15m"], 2)}`);
  setText("cpu-usage", fmtPercent(cpu.usage_percent));
  setText("cpu-freq", fmtCpuFreq(cpu.freq_khz));
  setText("cpu-temp", `${fmt(data.thermal?.littlecore, 1)} °C`);
  setText("gpu-load", fmtPercent(gpu.load_percent));
  setText("gpu-freq", fmtFreqHz(gpu.cur_freq_hz));
  setText("gpu-temp", `${fmt(data.thermal?.gpu, 1)} °C`);
  setText("npu-load", fmtNpuLoad(npu));
  setText("npu-driver-load", fmtPercent(npu.driver_load_percent));
  setText("npu-freq", fmtFreqHz(npu.cur_freq_hz));
  setText("npu-temp", `${fmt(data.thermal?.npu, 1)} °C`);

  renderEvents(data.events || []);
}

function renderEvents(serverEvents) {
  const eventTarget = $("events");
  if (!eventTarget) return;
  const events = [...uiEvents, ...(serverEvents || [])].slice(0, RENDERED_EVENT_LIMIT);
  const levelLabel = { info: "INFO", warn: "WARN", error: "ERR" };
  eventTarget.innerHTML = events.length
    ? events.map((e) => {
      const level = ["info", "warn", "error"].includes(e.level) ? e.level : "info";
      return `<li class="event-line event-${level}"><span class="event-severity">${levelLabel[level]}</span><time class="event-time">${escapeHtml(e.time || "--")}</time><span class="event-message">${escapeHtml(e.message)}</span></li>`;
    }).join("")
    : `<li class="event-line event-info event-empty"><span class="event-severity">WAIT</span><time class="event-time">--</time><span class="event-message">等待操作</span></li>`;
}

function fmtResult(value, digits = 1) {
  if (value == null || value === "") return "--";
  const n = Number(value);
  if (!Number.isFinite(n)) return "--";
  return n.toFixed(digits);
}

function fmtAvailableResult(value, available, digits = 1) {
  if (available === false) return "--";
  return fmtResult(value, digits);
}

function resultStatusLabel(status) {
  if (status === "ready") return "已测量";
  if (status === "captured") return "已采集";
  if (status === "running") return "进行中";
  if (status === "failed") return "失败";
  return "未知";
}

function resultAnglesText(item) {
  const angles = (Array.isArray(item?.angles_deg) ? item.angles_deg : [])
    .filter((angle) => angle !== null && angle !== "" && Number.isFinite(Number(angle)))
    .map((angle) => Number(angle));
  if (item?.angles_available === false || !angles.length) return "角度不可用";
  return `角度 ${angles.map((angle) => `${fmtResult(angle, 1)}°`).join(" / ")}`;
}

function resultCapabilityText(label, available, reason) {
  if (available) return `${label}：可用`;
  return `${label}：不可用（${String(reason || "原因未知")}）`;
}

const MODAL_FOCUSABLE_SELECTOR = [
  "button:not([disabled])",
  "a[href]",
  "input:not([disabled]):not([type='hidden'])",
  "select:not([disabled])",
  "textarea:not([disabled])",
  "[tabindex]:not([tabindex='-1'])",
].join(",");

function modalFocusableElements(modal) {
  if (!modal) return [];
  return [...modal.querySelectorAll(MODAL_FOCUSABLE_SELECTOR)].filter((element) => {
    const style = window.getComputedStyle(element);
    return element.tabIndex >= 0
      && style.display !== "none"
      && style.visibility !== "hidden"
      && element.getAttribute("aria-hidden") !== "true";
  });
}

function ensureAppModal() {
  let modal = document.querySelector(".app-modal");
  if (modal) return modal;
  modal = document.createElement("div");
  modal.className = "app-modal";
  modal.setAttribute("aria-hidden", "true");
  document.body.appendChild(modal);
  modal.addEventListener("click", (event) => {
    if (event.target === modal || event.target.closest("[data-modal-close]")) {
      closeAppModal(false);
    }
  });
  document.addEventListener("keydown", (event) => {
    if (!modal.classList.contains("is-open")) return;
    if (event.key === "Escape") {
      event.preventDefault();
      closeAppModal(false);
      return;
    }
    if (event.key !== "Tab") return;

    const focusable = modalFocusableElements(modal);
    const panel = modal.querySelector(".app-modal-panel");
    if (!focusable.length) {
      event.preventDefault();
      panel?.focus({ preventScroll: true });
      return;
    }

    const first = focusable[0];
    const last = focusable[focusable.length - 1];
    const active = document.activeElement;
    if (event.shiftKey && (active === first || !modal.contains(active))) {
      event.preventDefault();
      last.focus();
    } else if (!event.shiftKey && (active === last || !modal.contains(active))) {
      event.preventDefault();
      first.focus();
    }
  });
  return modal;
}

function disposeActivePlyViewer() {
  if (activePlyViewer && typeof activePlyViewer.dispose === "function") {
    activePlyViewer.dispose();
  }
  activePlyViewer = null;
}

function closeAppModal(result = false, { restoreFocus = true } = {}) {
  const modal = document.querySelector(".app-modal");
  const trigger = activeModalTrigger;
  activeModalTrigger = null;
  disposeActivePlyViewer();
  if (!modal) return;
  modal.classList.remove("is-open", "app-modal-wide", "app-modal-confirm");
  modal.setAttribute("aria-hidden", "true");
  document.body.classList.remove("modal-open");
  const resolver = activeModalResolve;
  activeModalResolve = null;
  if (resolver) resolver(result);
  if (restoreFocus && trigger?.isConnected && typeof trigger.focus === "function") {
    window.setTimeout(() => trigger.focus({ preventScroll: true }), 0);
  }
}

function openAppModal({ title, subtitle = "", bodyHtml = "", footerHtml = "", size = "normal" }) {
  const trigger = document.activeElement;
  closeAppModal(false, { restoreFocus: false });
  activeModalTrigger = trigger instanceof HTMLElement ? trigger : null;
  const modal = ensureAppModal();
  modal.className = `app-modal is-open ${size === "wide" ? "app-modal-wide" : ""} ${size === "confirm" ? "app-modal-confirm" : ""}`.trim();
  modal.setAttribute("aria-hidden", "false");
  modal.innerHTML = `
    <section class="app-modal-panel" role="dialog" aria-modal="true" aria-label="${escapeHtml(title)}" tabindex="-1">
      <header class="app-modal-head">
        <div>
          <strong>${escapeHtml(title)}</strong>
          ${subtitle ? `<span>${escapeHtml(subtitle)}</span>` : ""}
        </div>
        <button class="app-modal-close" type="button" data-modal-close aria-label="关闭">×</button>
      </header>
      <div class="app-modal-body">${bodyHtml}</div>
      ${footerHtml ? `<footer class="app-modal-foot">${footerHtml}</footer>` : ""}
    </section>`;
  document.body.classList.add("modal-open");
  window.setTimeout(() => {
    if (!modal.classList.contains("is-open")) return;
    const panel = modal.querySelector(".app-modal-panel");
    (modalFocusableElements(modal)[0] || panel)?.focus({ preventScroll: true });
  }, 0);
  return modal;
}

function confirmInPage({ title, message, confirmText = "确定", cancelText = "取消", danger = false }) {
  return new Promise((resolve) => {
    const modal = openAppModal({
      title,
      bodyHtml: `<p class="confirm-message">${escapeHtml(message)}</p>`,
      footerHtml: `
        <button class="modal-secondary" type="button" data-modal-cancel>${escapeHtml(cancelText)}</button>
        <button class="modal-primary ${danger ? "modal-danger" : ""}" type="button" data-modal-confirm>${escapeHtml(confirmText)}</button>`,
      size: "confirm",
    });
    activeModalResolve = resolve;
    modal.querySelector("[data-modal-cancel]")?.addEventListener("click", () => closeAppModal(false));
    modal.querySelector("[data-modal-confirm]")?.addEventListener("click", () => closeAppModal(true));
    window.setTimeout(() => modal.querySelector("[data-modal-cancel]")?.focus(), 0);
  });
}

function readPlyScalar(view, offset, type, littleEndian = true) {
  switch (type) {
    case "char":
    case "int8":
      return [view.getInt8(offset), offset + 1];
    case "uchar":
    case "uint8":
      return [view.getUint8(offset), offset + 1];
    case "short":
    case "int16":
      return [view.getInt16(offset, littleEndian), offset + 2];
    case "ushort":
    case "uint16":
      return [view.getUint16(offset, littleEndian), offset + 2];
    case "int":
    case "int32":
      return [view.getInt32(offset, littleEndian), offset + 4];
    case "uint":
    case "uint32":
      return [view.getUint32(offset, littleEndian), offset + 4];
    case "float":
    case "float32":
      return [view.getFloat32(offset, littleEndian), offset + 4];
    case "double":
    case "float64":
      return [view.getFloat64(offset, littleEndian), offset + 8];
    default:
      throw new Error(`不支持的 PLY 字段类型：${type}`);
  }
}

function parsePlyHeader(bytes) {
  const headerProbe = new TextDecoder("utf-8").decode(bytes.subarray(0, Math.min(bytes.length, 262144)));
  const endMarker = headerProbe.indexOf("end_header");
  if (endMarker < 0) throw new Error("PLY header 缺少 end_header");
  const headerLineEnd = headerProbe.indexOf("\n", endMarker);
  if (headerLineEnd < 0) throw new Error("PLY header 结束行不完整");
  const headerText = headerProbe.slice(0, headerLineEnd + 1);
  const lines = headerText.split(/\r?\n/).map((line) => line.trim()).filter(Boolean);
  let format = "ascii";
  let vertexCount = 0;
  let inVertex = false;
  const properties = [];
  for (const line of lines) {
    const parts = line.split(/\s+/);
    if (parts[0] === "format") {
      format = parts[1] || "ascii";
    } else if (parts[0] === "element") {
      inVertex = parts[1] === "vertex";
      if (inVertex) vertexCount = Number(parts[2]) || 0;
    } else if (inVertex && parts[0] === "property") {
      if (parts[1] === "list") {
        properties.push({ kind: "list", countType: parts[2], valueType: parts[3], name: parts[4] });
      } else {
        properties.push({ kind: "scalar", type: parts[1], name: parts[2] });
      }
    }
  }
  return { format, vertexCount, properties, dataOffset: headerLineEnd + 1 };
}

function colorByte(value) {
  const n = Number(value);
  if (!Number.isFinite(n)) return 0;
  return Math.max(0, Math.min(255, n <= 1 ? Math.round(n * 255) : Math.round(n)));
}

function parsePlyArrayBuffer(buffer, maxPoints = 90000) {
  const bytes = new Uint8Array(buffer);
  const header = parsePlyHeader(bytes);
  const props = header.properties;
  const xIndex = props.findIndex((prop) => prop.name === "x");
  const yIndex = props.findIndex((prop) => prop.name === "y");
  const zIndex = props.findIndex((prop) => prop.name === "z");
  if (xIndex < 0 || yIndex < 0 || zIndex < 0) throw new Error("PLY vertex 缺少 x/y/z 字段");
  const rIndex = props.findIndex((prop) => ["red", "r", "diffuse_red"].includes(prop.name));
  const gIndex = props.findIndex((prop) => ["green", "g", "diffuse_green"].includes(prop.name));
  const bIndex = props.findIndex((prop) => ["blue", "b", "diffuse_blue"].includes(prop.name));
  const stride = Math.max(1, Math.ceil((header.vertexCount || 1) / maxPoints));
  const positions = [];
  const colors = [];
  const mins = [Infinity, Infinity, Infinity];
  const maxs = [-Infinity, -Infinity, -Infinity];
  const pushPoint = (values) => {
    const x = Number(values[xIndex]);
    const y = Number(values[yIndex]);
    const z = Number(values[zIndex]);
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) return;
    positions.push(x, y, z);
    mins[0] = Math.min(mins[0], x);
    mins[1] = Math.min(mins[1], y);
    mins[2] = Math.min(mins[2], z);
    maxs[0] = Math.max(maxs[0], x);
    maxs[1] = Math.max(maxs[1], y);
    maxs[2] = Math.max(maxs[2], z);
    if (rIndex >= 0 && gIndex >= 0 && bIndex >= 0) {
      colors.push(colorByte(values[rIndex]), colorByte(values[gIndex]), colorByte(values[bIndex]));
    } else {
      colors.push(80, 220, 210);
    }
  };

  if (header.format === "ascii") {
    const text = new TextDecoder("utf-8").decode(bytes.subarray(header.dataOffset));
    const lines = text.split(/\r?\n/);
    for (let i = 0; i < Math.min(header.vertexCount, lines.length); i += 1) {
      if (i % stride !== 0) continue;
      const values = lines[i].trim().split(/\s+/).map(Number);
      if (values.length >= props.length) pushPoint(values);
    }
  } else if (header.format === "binary_little_endian") {
    const view = new DataView(buffer, header.dataOffset);
    let offset = 0;
    for (let i = 0; i < header.vertexCount; i += 1) {
      const values = [];
      for (const prop of props) {
        if (prop.kind === "list") {
          let count;
          [count, offset] = readPlyScalar(view, offset, prop.countType, true);
          for (let j = 0; j < count; j += 1) {
            [, offset] = readPlyScalar(view, offset, prop.valueType, true);
          }
          values.push(undefined);
        } else {
          let value;
          [value, offset] = readPlyScalar(view, offset, prop.type, true);
          values.push(value);
        }
      }
      if (i % stride === 0) pushPoint(values);
    }
  } else {
    throw new Error(`暂不支持 ${header.format} 格式`);
  }

  const count = positions.length / 3;
  if (!count) throw new Error("PLY 点云为空");
  return {
    positions: new Float32Array(positions),
    colors: new Uint8Array(colors),
    count,
    originalCount: header.vertexCount,
    sampled: stride > 1,
    bounds: { mins, maxs },
  };
}

function createPointCloudViewer(canvas, cloud, onStatus) {
  const ctx = canvas.getContext("2d", { alpha: false });
  let yaw = -0.65;
  let pitch = 0.38;
  let zoom = 1.0;
  let dragging = false;
  let lastX = 0;
  let lastY = 0;
  let disposed = false;
  let framePending = false;
  const center = [
    (cloud.bounds.mins[0] + cloud.bounds.maxs[0]) / 2,
    (cloud.bounds.mins[1] + cloud.bounds.maxs[1]) / 2,
    (cloud.bounds.mins[2] + cloud.bounds.maxs[2]) / 2,
  ];
  const span = Math.max(
    cloud.bounds.maxs[0] - cloud.bounds.mins[0],
    cloud.bounds.maxs[1] - cloud.bounds.mins[1],
    cloud.bounds.maxs[2] - cloud.bounds.mins[2],
    1,
  );
  const normalized = new Float32Array(cloud.positions.length);
  for (let i = 0; i < cloud.positions.length; i += 3) {
    normalized[i] = (cloud.positions[i] - center[0]) / span;
    normalized[i + 1] = (cloud.positions[i + 1] - center[1]) / span;
    normalized[i + 2] = (cloud.positions[i + 2] - center[2]) / span;
  }

  function resizeCanvas() {
    const rect = canvas.getBoundingClientRect();
    const dpr = Math.max(1, Math.min(2, window.devicePixelRatio || 1));
    const width = Math.max(240, Math.floor(rect.width * dpr));
    const height = Math.max(180, Math.floor(rect.height * dpr));
    if (canvas.width !== width || canvas.height !== height) {
      canvas.width = width;
      canvas.height = height;
    }
  }

  function renderNow() {
    if (disposed) return;
    framePending = false;
    resizeCanvas();
    const width = canvas.width;
    const height = canvas.height;
    const image = ctx.createImageData(width, height);
    const data = image.data;
    const zBuffer = new Float32Array(width * height);
    zBuffer.fill(-Infinity);
    const cy = Math.cos(yaw);
    const sy = Math.sin(yaw);
    const cp = Math.cos(pitch);
    const sp = Math.sin(pitch);
    const scale = Math.min(width, height) * 1.05 * zoom;

    for (let i = 0, c = 0; i < normalized.length; i += 3, c += 3) {
      const px = normalized[i];
      const py = normalized[i + 1];
      const pz = normalized[i + 2];
      const rx = px * cy + pz * sy;
      const rz = -px * sy + pz * cy;
      const ry = py * cp - rz * sp;
      const rz2 = py * sp + rz * cp;
      const perspective = scale / (2.1 + rz2);
      const sx = Math.round(width / 2 + rx * perspective);
      const sy2 = Math.round(height / 2 - ry * perspective);
      if (sx < 0 || sy2 < 0 || sx >= width || sy2 >= height) continue;
      const index = sy2 * width + sx;
      if (rz2 <= zBuffer[index]) continue;
      zBuffer[index] = rz2;
      const out = index * 4;
      data[out] = cloud.colors[c];
      data[out + 1] = cloud.colors[c + 1];
      data[out + 2] = cloud.colors[c + 2];
      data[out + 3] = 255;
    }

    ctx.fillStyle = "#071012";
    ctx.fillRect(0, 0, width, height);
    ctx.putImageData(image, 0, 0);
  }

  function requestRender() {
    if (framePending) return;
    framePending = true;
    window.requestAnimationFrame(renderNow);
  }

  function resetView() {
    yaw = -0.65;
    pitch = 0.38;
    zoom = 1.0;
    requestRender();
  }

  function onPointerDown(event) {
    dragging = true;
    lastX = event.clientX;
    lastY = event.clientY;
    canvas.setPointerCapture?.(event.pointerId);
  }

  function onPointerMove(event) {
    if (!dragging) return;
    const dx = event.clientX - lastX;
    const dy = event.clientY - lastY;
    lastX = event.clientX;
    lastY = event.clientY;
    yaw += dx * 0.008;
    pitch = Math.max(-1.45, Math.min(1.45, pitch + dy * 0.008));
    requestRender();
  }

  function onPointerUp(event) {
    dragging = false;
    canvas.releasePointerCapture?.(event.pointerId);
  }

  function onWheel(event) {
    event.preventDefault();
    zoom = Math.max(0.25, Math.min(6, zoom * (event.deltaY > 0 ? 0.88 : 1.12)));
    requestRender();
  }

  function onKeyDown(event) {
    const rotationStep = 0.08;
    if (event.key === "Home") {
      event.preventDefault();
      resetView();
      return;
    }
    if (event.key === "ArrowLeft") yaw -= rotationStep;
    else if (event.key === "ArrowRight") yaw += rotationStep;
    else if (event.key === "ArrowUp") pitch = Math.max(-1.45, pitch - rotationStep);
    else if (event.key === "ArrowDown") pitch = Math.min(1.45, pitch + rotationStep);
    else if (["+", "="].includes(event.key)) zoom = Math.min(6, zoom * 1.12);
    else if (["-", "_"].includes(event.key)) zoom = Math.max(0.25, zoom * 0.88);
    else return;
    event.preventDefault();
    requestRender();
  }

  canvas.setAttribute(
    "aria-label",
    `PLY 点云交互视图，共 ${cloud.count.toLocaleString()} 个显示点，原始 ${cloud.originalCount.toLocaleString()} 个点`,
  );
  canvas.addEventListener("pointerdown", onPointerDown);
  canvas.addEventListener("pointermove", onPointerMove);
  canvas.addEventListener("pointerup", onPointerUp);
  canvas.addEventListener("pointercancel", onPointerUp);
  canvas.addEventListener("wheel", onWheel, { passive: false });
  canvas.addEventListener("keydown", onKeyDown);
  canvas.addEventListener("dblclick", resetView);
  window.addEventListener("resize", requestRender);
  onStatus?.(`点数 ${cloud.count.toLocaleString()} / 原始 ${cloud.originalCount.toLocaleString()}${cloud.sampled ? "（已抽样）" : ""}`);
  requestRender();

  return {
    reset: resetView,
    dispose() {
      disposed = true;
      canvas.removeEventListener("pointerdown", onPointerDown);
      canvas.removeEventListener("pointermove", onPointerMove);
      canvas.removeEventListener("pointerup", onPointerUp);
      canvas.removeEventListener("pointercancel", onPointerUp);
      canvas.removeEventListener("wheel", onWheel);
      canvas.removeEventListener("keydown", onKeyDown);
      canvas.removeEventListener("dblclick", resetView);
      window.removeEventListener("resize", requestRender);
    },
  };
}

async function openPlyViewer(sessionId, title = "") {
  const id = String(sessionId || "").trim();
  if (!id) return;
  const modal = openAppModal({
    title: "PLY 点云查看",
    subtitle: title || id,
    bodyHtml: `
      <div class="ply-viewer">
        <div class="ply-viewer-toolbar">
          <span id="ply-viewer-status">正在加载 PLY...</span>
          <button class="modal-secondary" type="button" data-ply-reset>重置视角</button>
        </div>
        <canvas id="ply-viewer-canvas" class="ply-viewer-canvas" tabindex="0" role="img" aria-label="PLY 点云交互视图" aria-describedby="ply-viewer-help"></canvas>
        <p id="ply-viewer-help" class="sr-only">方向键旋转，加号和减号缩放，Home 键重置视角。</p>
      </div>`,
    size: "wide",
  });
  const status = modal.querySelector("#ply-viewer-status");
  const canvas = modal.querySelector("#ply-viewer-canvas");
  const setStatus = (message) => {
    if (status) status.textContent = message;
  };
  try {
    const response = await fetch(`${API_ROOT}/api/results/ply?session_id=${encodeURIComponent(id)}`, { cache: "no-store" });
    if (!response.ok) {
      const payload = await response.json().catch(() => ({}));
      throw new Error(payload.error || `PLY ${response.status}`);
    }
    const buffer = await response.arrayBuffer();
    setStatus("正在解析 PLY...");
    const cloud = parsePlyArrayBuffer(buffer);
    activePlyViewer = createPointCloudViewer(canvas, cloud, setStatus);
    modal.querySelector("[data-ply-reset]")?.addEventListener("click", () => activePlyViewer?.reset());
    rememberUiEvent(`PLY 查看：${id}`, "info");
  } catch (err) {
    setStatus(`PLY 加载失败：${err.message}`);
    rememberUiEvent(`PLY 查看失败：${id} - ${err.message}`, "error");
  }
}

function updateResultsPagination(itemCount) {
  const pagination = $("results-pagination");
  const previous = $("results-page-prev");
  const next = $("results-page-next");
  const status = $("results-page-status");
  const pageCount = Math.max(1, Math.ceil(itemCount / RESULTS_PAGE_SIZE));
  resultsPage = Math.min(pageCount, Math.max(1, resultsPage));
  if (pagination) pagination.hidden = itemCount <= RESULTS_PAGE_SIZE;
  if (previous) previous.disabled = resultsPage <= 1;
  if (next) next.disabled = resultsPage >= pageCount;
  if (status) status.textContent = `第 ${resultsPage} / ${pageCount} 页`;
}

function setResultsPage(nextPage) {
  resultsPage = Number(nextPage) || 1;
  renderResults(latestResults, { preservePage: true });
  $("results-timeline")?.focus({ preventScroll: true });
  scrollModePanelToTop($("results-shell"));
}

function resultPlyPresentation(kind) {
  switch (String(kind || "").trim().toLowerCase()) {
    case "final_merged":
      return { capabilityLabel: "结果点云", actionLabel: "查看 PLY" };
    case "raw_capture":
      return { capabilityLabel: "原始帧点云", actionLabel: "查看原始帧" };
    case "debug_merged":
      return { capabilityLabel: "诊断点云", actionLabel: "查看诊断点云" };
    default:
      return { capabilityLabel: "点云", actionLabel: "查看 PLY" };
  }
}

function renderResults(payload = latestResults, options = {}) {
  if (!options.preservePage) resultsPage = 1;
  latestResults = payload || latestResults;
  const items = Array.isArray(latestResults.results) ? latestResults.results : [];
  setText("results-count", String(Number(latestResults.count ?? items.length) || 0));
  setText("results-ready-count", String(Number(latestResults.ready_count ?? 0) || 0));
  setText("results-root", latestResults.root || "--");
  setText("results-updated", latestResults.updated_at || "--");

  const target = $("results-timeline");
  if (!target) return;
  updateResultsPagination(items.length);
  if (!items.length) {
    target.innerHTML = `
      <li class="result-item result-empty">
        <article class="result-card">
          <div class="result-card-head">
            <div>
              <time>--</time>
              <strong>暂无历史结果</strong>
            </div>
            <span data-status="empty">0</span>
          </div>
          <div class="result-measures">
            <div><span>长</span><strong>--</strong><small>mm</small></div>
            <div><span>宽</span><strong>--</strong><small>mm</small></div>
            <div><span>高</span><strong>--</strong><small>mm</small></div>
            <div><span>翘曲度</span><strong>--</strong><small>mm</small></div>
          </div>
        </article>
      </li>`;
    return;
  }

  const pageStart = (resultsPage - 1) * RESULTS_PAGE_SIZE;
  const pageItems = items.slice(pageStart, pageStart + RESULTS_PAGE_SIZE);
  target.innerHTML = pageItems.map((item) => {
    const status = String(item.status || "unknown");
    const title = item.session_id || "未命名会话";
    const sessionId = String(item.session_id || "");
    const canViewPly = Boolean(item.ply_available);
    const plyPresentation = resultPlyPresentation(item.ply_kind);
    const plyButton = canViewPly
      ? `<button class="result-view-ply" type="button" data-result-ply="${escapeHtml(sessionId)}" aria-label="${escapeHtml(plyPresentation.actionLabel)} ${escapeHtml(title)}">${escapeHtml(plyPresentation.actionLabel)}</button>`
      : "";
    const canRemeasure = Boolean(item.ply_available) && Number(item.captures || 0) >= 4;
    const remeasureButton = canRemeasure
      ? `<button class="result-remeasure" type="button" data-result-remeasure="${escapeHtml(sessionId)}" aria-label="重新测量 ${escapeHtml(title)}">重新测量</button>`
      : "";
    const inProgress = ["running", "pending"].includes(status);
    const plyStatus = resultCapabilityText(plyPresentation.capabilityLabel, item.ply_available, item.ply_reason);
    const measurementStatus = inProgress
      ? "尺寸：处理中"
      : resultCapabilityText("尺寸", item.measurement_available, item.measurement_reason);
    const warpStatus = inProgress
      ? "翘曲度：处理中"
      : resultCapabilityText("翘曲度", item.warp_available, item.warp_reason);
    const warpAvailable = item.measurement_available === true && item.warp_available === true;
    const warpUnavailable = !warpAvailable && Boolean(String(item.warp_reason || "").trim());
    const warpDisplay = inProgress ? "--" : (warpAvailable ? fmtResult(item.warp_mm, 3) : (warpUnavailable ? "不可用" : "--"));
    const warpUnit = warpAvailable ? "mm" : "";
    const error = item.error ? `<span class="result-error">${escapeHtml(item.error)}</span>` : "";
    return `
      <li class="result-item" data-status="${escapeHtml(status)}">
        <article class="result-card">
          <div class="result-card-head">
            <div>
              <time>${escapeHtml(item.time || item.finished_at || item.started_at || "--")}</time>
              <strong>${escapeHtml(title)}</strong>
            </div>
            <div class="result-card-actions">
              <span data-status="${escapeHtml(status)}">${resultStatusLabel(status)}</span>
              ${plyButton}
              ${remeasureButton}
              <button class="result-delete" type="button" data-result-delete="${escapeHtml(sessionId)}" aria-label="删除 ${escapeHtml(title)}">删除</button>
            </div>
          </div>
          <div class="result-measures">
            <div><span>长</span><strong>${fmtAvailableResult(item.length_mm, item.measurement_available, 1)}</strong><small>mm</small></div>
            <div><span>宽</span><strong>${fmtAvailableResult(item.width_mm, item.measurement_available, 1)}</strong><small>mm</small></div>
            <div><span>高</span><strong>${fmtAvailableResult(item.height_mm, item.measurement_available, 1)}</strong><small>mm</small></div>
            <div><span>翘曲度</span><strong>${warpDisplay}</strong><small>${warpUnit}</small></div>
          </div>
          <div class="result-meta">
            <span>${escapeHtml(plyStatus)}</span>
            <span>${escapeHtml(measurementStatus)}</span>
            <span>${escapeHtml(warpStatus)}</span>
            <span>${escapeHtml(resultAnglesText(item))}</span>
            <span>帧数 ${Number(item.captures || 0)}</span>
            <span>${escapeHtml(item.session_dir || "--")}</span>
            ${error}
          </div>
        </article>
      </li>`;
  }).join("");
}

async function deleteCaptureResult(sessionId) {
  const id = String(sessionId || "").trim();
  if (!id) return;
  const confirmed = await confirmInPage({
    title: "删除采集结果",
    message: `删除采集结果 ${id}？`,
    confirmText: "删除",
    cancelText: "取消",
    danger: true,
  });
  if (!confirmed) return;
  try {
    const payload = await postJson(`${API_ROOT}/api/results/delete`, { session_id: id }, 20000);
    if (payload.ok === false) throw new Error(payload.error || "删除失败");
    if (payload.results) renderResults(payload.results);
    else await refreshResults(false);
    rememberUiEvent(`采集结果已删除：${id}`, "warn");
  } catch (err) {
    rememberUiEvent(`采集结果删除失败：${err.message}`, "error");
  }
}

async function remeasureCaptureResult(sessionId) {
  const id = String(sessionId || "").trim();
  if (!id) return;
  try {
    rememberUiEvent(`开始重新测量：${id}`, "info");
    const payload = await postJson(`${API_ROOT}/api/results/remeasure`, { session_id: id }, 180000);
    if (payload.ok === false) throw new Error(payload.error || "重新测量失败");
    if (payload.results) renderResults(payload.results);
    else await refreshResults(false);
    rememberUiEvent(`重新测量完成：${id}`, "info");
  } catch (err) {
    rememberUiEvent(`重新测量失败：${id} - ${err.message}`, "error");
  }
}

async function refreshResults(reportErrors = false) {
  if (IS_FILE_PREVIEW) {
    renderResults({ ok: true, count: 0, ready_count: 0, root: "", results: [], updated_at: "--" });
    return;
  }
  try {
    const res = await fetch(`${API_ROOT}/api/results?limit=120`, { cache: "no-store" });
    const payload = await res.json().catch(() => ({}));
    if (!res.ok || payload.ok === false) throw new Error(payload.error || `results ${res.status}`);
    renderResults(payload);
  } catch (err) {
    renderResults({ ok: false, count: 0, ready_count: 0, root: "", results: [], updated_at: "--" });
    if (reportErrors) rememberUiEvent(`结果读取失败：${err.message}`, "error");
  }
}

function renderControl(data) {
  renderConnection(data);

  const motion = data.motion || {};
  const heightAxis = getHeightAxis(motion);
  updateMotionReadiness(data);

  if (!controlDraft.dirty) {
    const fillPair = (rangeId, valueId, axis, fallback) => {
      const range = $(rangeId);
      const value = $(valueId);
      if (!range || !value) return;
      const next = clampNumber(Number(axis?.actual ?? axis?.target ?? fallback), Number(range.min), Number(range.max));
      range.value = String(next);
      value.value = String(next);
    };

    fillPair("pan-angle", "pan-value", motion.pan, 0);
    fillPair("tilt-angle", "tilt-value", motion.tilt, 0);
    fillPair("turntable-angle", "turntable-value", motion.turntable, 0);
    fillPair("height-mm", "height-value", heightAxis, 200);

    controlDraft.pan = axisDraft(motion.pan);
    controlDraft.tilt = axisDraft(motion.tilt);
    controlDraft.turntable = axisDraft(motion.turntable, TURNTABLE_MIN_DEG, TURNTABLE_MAX_DEG);
    controlDraft.height = axisDraft(heightAxis, HEIGHT_MIN_MM, HEIGHT_MAX_MM);
    syncInputsFromDraft();
  }

  const events = data.events || [];
  const target = $("control-history");
  if (target) {
    target.innerHTML = events.length
      ? events.map((e) => `<li>${escapeHtml(e.time || "--")} · ${escapeHtml(e.message || "")}</li>`).join("")
      : "<li>等待操作</li>";
  }
}

function renderShell(data) {
  const previousCapture = latestStatus?.vision?.capture;
  const nextCapture = data?.vision?.capture;
  latestStatus = data || previewStatus;
  renderStatus(data);
  renderControl(data);
  updateBackgroundActionStatus(data?.background_action);
  if (captureResultsNeedRefresh(previousCapture, nextCapture)) {
    refreshResults(false);
  }
}

async function refresh() {
  if (IS_FILE_PREVIEW) {
    renderShell(previewStatus);
    return;
  }

  try {
    const res = await fetch(`${API_ROOT}/api/status`, { cache: "no-store" });
    if (!res.ok) throw new Error(`status ${res.status}`);
    const data = await res.json();
    renderShell(data);
  } catch (err) {
    const fallback = {
      ...previewStatus,
      host: "api-offline",
      events: [{ time: "--", level: "error", message: `接口离线，已切到 mock-fallback：${err.message}` }],
    };
    renderShell(fallback);
  }
}

function initActions() {
  initMshScrollLock();
  document.querySelectorAll("button[data-action]").forEach((button) => {
    button.addEventListener("click", () => postAction(button.dataset.action));
  });
  $("apply-control")?.addEventListener("click", () => postControl());
  $("reset-control")?.addEventListener("click", () => resetDraft());
  $("reset-settings")?.addEventListener("click", () => {
    applyTheme("cyan");
    applyBackground("default");
    applyScale(1);
  });
  $("msh-send")?.addEventListener("click", () => {
    const input = $("msh-command");
    submitMshInput(input);
  });
  $("msh-clear")?.addEventListener("click", () => clearMshOutput());
  $("msh-command")?.addEventListener("keydown", (event) => {
    if (event.key === "Enter") {
      event.preventDefault();
      submitMshInput(event.currentTarget);
      return;
    }
    browseMshHistory(event);
  });
  document.querySelectorAll("[data-msh-command]").forEach((button) => {
    button.addEventListener("click", () => {
      const command = button.dataset.mshCommand || "";
      const input = $("msh-command");
      if (input) input.value = command;
      rememberMshHistory(command);
      if (input) input.value = "";
      postMshCommand(command);
    });
  });
  $("sidebar-toggle")?.addEventListener("click", () => toggleSidebar());
  $("mobile-sidebar-toggle")?.addEventListener("click", () => toggleSidebar());
  $("refresh-results")?.addEventListener("click", () => refreshResults(true));
  $("results-page-prev")?.addEventListener("click", () => setResultsPage(resultsPage - 1));
  $("results-page-next")?.addEventListener("click", () => setResultsPage(resultsPage + 1));
  $("results-timeline")?.addEventListener("click", (event) => {
    const plyButton = event.target.closest("[data-result-ply]");
    if (plyButton) {
      event.preventDefault();
      openPlyViewer(plyButton.dataset.resultPly, plyButton.closest(".result-card")?.querySelector("strong")?.textContent || "");
      return;
    }
    const remeasureButton = event.target.closest("[data-result-remeasure]");
    if (remeasureButton) {
      event.preventDefault();
      remeasureCaptureResult(remeasureButton.dataset.resultRemeasure);
      return;
    }
    const button = event.target.closest("[data-result-delete]");
    if (!button) return;
    event.preventDefault();
    deleteCaptureResult(button.dataset.resultDelete);
  });
  bindRadioGroup(".theme-option", (button) => applyTheme(button.dataset.theme));
  bindRadioGroup(".background-option", (button) => applyBackground(button.dataset.background));
  bindRadioGroup(".scale-option", (button) => applyScale(Number(button.dataset.scale)));
  $("scale-slider")?.addEventListener("pointerdown", (event) => {
    updateScaleSliderPreview(Number(event.target.value) / 100, true);
  });
  $("scale-slider")?.addEventListener("input", (event) => {
    updateScaleSliderPreview(Number(event.target.value) / 100, true);
  });
  $("scale-slider")?.addEventListener("change", (event) => {
    applyScale(Number(event.target.value) / 100);
    window.setTimeout(hideScaleSliderPreview, 260);
  });
  $("scale-slider")?.addEventListener("blur", () => {
    hideScaleSliderPreview();
  });

  const realtime = $("realtime-follow");
  if (realtime) {
    realtime.addEventListener("change", () => {
      if (!realtime.checked) {
        clearRealtimeTimer();
        setActionFeedback("实时跟随：已关闭", "idle");
        rememberUiEvent("实时跟随：已关闭", "info");
      } else {
        setActionFeedback("实时跟随：已开启，拖动后自动下发", "ok");
        rememberUiEvent("实时跟随：已开启，拖动后自动下发", "info");
        scheduleRealtimeSend();
      }
    });
  }
}

function rovingButtonIndex(event, buttons) {
  const current = buttons.indexOf(event.currentTarget);
  if (["ArrowRight", "ArrowDown"].includes(event.key)) return (current + 1) % buttons.length;
  if (["ArrowLeft", "ArrowUp"].includes(event.key)) return (current - 1 + buttons.length) % buttons.length;
  if (event.key === "Home") return 0;
  if (event.key === "End") return buttons.length - 1;
  return -1;
}

function bindRovingButtons(selector, activate) {
  const buttons = [...document.querySelectorAll(selector)];
  buttons.forEach((button) => {
    button.addEventListener("click", () => activate(button));
    button.addEventListener("keydown", (event) => {
      const nextIndex = rovingButtonIndex(event, buttons);
      if (nextIndex < 0) return;
      event.preventDefault();
      const next = buttons[nextIndex];
      activate(next);
      next.focus();
    });
  });
}

function bindRadioGroup(selector, activate) {
  bindRovingButtons(selector, activate);
}

function initModeTabs() {
  bindRovingButtons(".mode-tabs [data-mode]", (button) => {
    setMode(button.dataset.mode);
    if (sidebarIsDrawer() && !document.body.classList.contains("sidebar-collapsed")) {
      setSidebarCollapsed(true);
    }
  });
}

function initVisionSwitch() {
  bindRovingButtons(".vision-mode", (button) => setVisionMode(button.dataset.visionMode));
}

function sidebarIsDrawer() {
  return window.matchMedia("(max-width: 819px)").matches
    || document.documentElement.classList.contains("ui-scale-compact");
}

function sidebarFocusableElements() {
  return modalFocusableElements($("sidebar"));
}

function setSidebarBackgroundInert(inert) {
  const workspace = document.querySelector(".workspace");
  const topbar = document.querySelector(".topbar");
  if (workspace) workspace.inert = inert;
  if (topbar) topbar.inert = inert;
  document.body.classList.toggle("sidebar-drawer-open", inert);
}

function syncSidebarForEffectiveViewport() {
  if (sidebarIsDrawer()) {
    if (!document.body.classList.contains("sidebar-collapsed")) {
      setSidebarCollapsed(true, { restoreFocus: false });
    }
  } else {
    setSidebarBackgroundInert(false);
    activeSidebarTrigger = null;
  }
}

function setSidebarCollapsed(collapsed, { restoreFocus = true } = {}) {
  const wasCollapsed = document.body.classList.contains("sidebar-collapsed");
  const drawer = sidebarIsDrawer();
  if (!collapsed && drawer && wasCollapsed) {
    activeSidebarTrigger = document.activeElement instanceof HTMLElement
      ? document.activeElement : $("mobile-sidebar-toggle");
  }

  document.body.classList.toggle("sidebar-collapsed", collapsed);
  document.body.classList.toggle("sidebar-open", !collapsed);
  const sidebar = $("sidebar");
  if (sidebar) {
    sidebar.inert = collapsed;
    sidebar.setAttribute("aria-hidden", String(collapsed));
  }
  [$("sidebar-toggle"), $("mobile-sidebar-toggle")].forEach((toggle) => {
    if (toggle) toggle.setAttribute("aria-expanded", String(!collapsed));
  });
  const toggleText = document.querySelector(".sidebar-toggle-text");
  if (toggleText) toggleText.textContent = collapsed ? "展开边栏" : "收起边栏";

  const drawerOpen = drawer && !collapsed;
  setSidebarBackgroundInert(drawerOpen);
  if (drawerOpen) {
    window.requestAnimationFrame(() => sidebarFocusableElements()[0]?.focus({ preventScroll: true }));
  } else if (drawer && collapsed && !wasCollapsed) {
    const trigger = activeSidebarTrigger;
    activeSidebarTrigger = null;
    if (restoreFocus && trigger?.isConnected && typeof trigger.focus === "function") {
      window.setTimeout(() => trigger.focus({ preventScroll: true }), 0);
    }
  }
}

function handleSidebarKeydown(event) {
  if (!sidebarIsDrawer() || document.body.classList.contains("sidebar-collapsed")) return;
  if (event.key === "Escape") {
    event.preventDefault();
    setSidebarCollapsed(true);
    return;
  }
  if (event.key !== "Tab") return;

  const focusable = sidebarFocusableElements();
  if (!focusable.length) return;
  const first = focusable[0];
  const last = focusable[focusable.length - 1];
  const active = document.activeElement;
  if (event.shiftKey && (active === first || !$("sidebar")?.contains(active))) {
    event.preventDefault();
    last.focus();
  } else if (!event.shiftKey && (active === last || !$("sidebar")?.contains(active))) {
    event.preventDefault();
    first.focus();
  }
}

function initSidebar() {
  const media = window.matchMedia("(max-width: 819px)");
  setSidebarCollapsed(sidebarIsDrawer(), { restoreFocus: false });
  document.addEventListener("keydown", handleSidebarKeydown);
  media.addEventListener?.("change", () => syncScaleLayout(settingsState.scale));
}

function toggleSidebar() {
  setSidebarCollapsed(!document.body.classList.contains("sidebar-collapsed"));
}

function initControlPage() {
  bindPair("pan-angle", "pan-value", "pan");
  bindPair("tilt-angle", "tilt-value", "tilt");
  bindPair("turntable-angle", "turntable-value", "turntable");
  bindPair("height-mm", "height-value", "height");
  const history = $("control-history");
  if (history && !history.children.length) {
    history.innerHTML = "<li>等待操作</li>";
  }
  markControlClean();
}

initSidebar();
loadMshHistory();
initActions();
initModeTabs();
initVisionSwitch();
initControlPage();
loadSettings();
renderResults();
setMode(initialMode());
window.addEventListener("resize", () => {
  syncScaleLayout(settingsState.scale);
  if (!latestVisionRoiHidden) renderVisionRoi(latestStatus);
});
refresh();
setInterval(refresh, 1500);
