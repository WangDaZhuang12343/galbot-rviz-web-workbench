const MODEL_URL = "/model/galbot_one_golf.urdf";
const STANDARD_MODEL_URL = "/standard/galbot_one_golf.urdf?v=20260804-4";
const STATE_POLL_MS = 1000;
const POST_DEBOUNCE_MS = 70;
const MODEL_OVERALL_HEIGHT_OFFSET_M = 0.5138745434130545;
const LEG_LIFT_JOINTS = ["leg_joint1", "leg_joint2", "leg_joint3"];
const GROUPS = ["leg", "head", "left_arm", "right_arm"];
const GROUP_LABELS = {
  leg: "腿部",
  head: "头部",
  left_arm: "左臂",
  right_arm: "右臂",
};

const dom = {
  app: document.querySelector("#app"),
  scene: document.querySelector("#scene"),
  panel: document.querySelector("#control-panel"),
  panelOpen: document.querySelector("#panel-open"),
  panelClose: document.querySelector("#panel-close"),
  serviceStatus: document.querySelector("#service-status"),
  hardwareStatus: document.querySelector("#hardware-status"),
  loadState: document.querySelector("#load-state"),
  loadTitle: document.querySelector("#load-title"),
  loadDetail: document.querySelector("#load-detail"),
  retryModel: document.querySelector("#retry-model"),
  jointList: document.querySelector("#joint-list"),
  jointCount: document.querySelector("#joint-count"),
  jointSearch: document.querySelector("#joint-search"),
  clearSearch: document.querySelector("#clear-search"),
  emptyState: document.querySelector("#empty-state"),
  apiWarning: document.querySelector("#api-warning"),
  apiWarningText: document.querySelector("#api-warning-text"),
  retryApi: document.querySelector("#retry-api"),
  discardPending: document.querySelector("#discard-pending"),
  zeroAll: document.querySelector("#zero-all"),
  exportCsv: document.querySelector("#export-csv"),
  fitView: document.querySelector("#fit-view"),
  selectedReadout: document.querySelector("#selected-readout"),
  revisionValue: document.querySelector("#revision-value"),
  stateTime: document.querySelector("#state-time"),
  toast: document.querySelector("#toast"),
  modeButtons: [...document.querySelectorAll("[data-mode]")],
  qualityButtons: [...document.querySelectorAll("[data-quality]")],
};

const state = {
  robot: null,
  jointMeta: new Map(),
  jointRows: new Map(),
  mode: "orbit",
  modelQuality: "standard",
  selectedJoint: null,
  selectedMesh: null,
  selectionBox: null,
  drag: null,
  revision: 0,
  apiOnline: false,
  rosConnected: false,
  hardwareOutput: false,
  pendingPositions: {},
  pendingBaseRevision: null,
  inFlightPositions: {},
  postTimer: null,
  posting: false,
  postFailed: false,
  toastTimer: null,
  modelRequest: 0,
  legLift: {
    available: false,
    loading: false,
    requestId: 0,
    previewRequestId: 0,
    range: null,
    overallRange: null,
    overallHeightOffsetM: null,
    curve: [],
    constraint: null,
    committedHeightM: null,
    committedJoints: new Map(),
    draft: null,
    requestedHeightM: null,
    localPreviewJoints: null,
    undo: null,
    applying: false,
    message: "正在连接升降联动服务",
    messageType: "muted",
    elements: null,
  },
};

let THREE;
let OrbitControls;
let OBJLoader;
let MTLLoader;
let STLLoader;
let GLTFLoader;
let URDFLoader;
let scene;
let camera;
let renderer;
let controls;
let ground;
let resizeObserver;
let threeReady = false;

function clamp(value, lower, upper) {
  return Math.min(upper, Math.max(lower, value));
}

function finiteNumber(value, fallback = 0) {
  const parsed = Number(value);
  return Number.isFinite(parsed) ? parsed : fallback;
}

function fixed(value, digits = 4) {
  return finiteNumber(value).toFixed(digits);
}

function getStatusText(element) {
  return element.querySelector("span:last-child");
}

function renderIcons() {
  try {
    window.lucide?.createIcons();
  } catch (error) {
    console.warn("Lucide icons failed to render", error);
  }
}

function updateApiWarning() {
  const visible = !state.apiOnline || state.postFailed;
  dom.apiWarning.classList.toggle("is-hidden", !visible);
  dom.retryApi.textContent = state.postFailed ? "刷新状态" : "重试";
  dom.discardPending.classList.add("is-hidden");
}

function setServiceOnline(online) {
  state.apiOnline = online;
  dom.serviceStatus.classList.toggle("is-online", online);
  dom.serviceStatus.classList.toggle("is-pending", !online);
  dom.serviceStatus.classList.remove("is-offline");
  getStatusText(dom.serviceStatus).textContent = online ? "仿真服务已连接" : "仿真服务重连中";
  updateApiWarning();
  dom.zeroAll.disabled = !online || state.jointMeta.size === 0;
  dom.exportCsv.classList.toggle("is-disabled", !online);
  dom.exportCsv.setAttribute("aria-disabled", String(!online));
}

function setHardwareStatus(rosConnected, hardwareOutput) {
  state.rosConnected = Boolean(rosConnected);
  state.hardwareOutput = Boolean(hardwareOutput);
  dom.hardwareStatus.classList.toggle("is-online", state.rosConnected && !state.hardwareOutput);
  dom.hardwareStatus.classList.toggle("is-offline", !state.rosConnected);
  dom.hardwareStatus.classList.toggle("is-armed", state.hardwareOutput);

  let label = "实机未连接";
  if (state.rosConnected && !state.hardwareOutput) label = "ROS 已连接 · 输出关闭";
  if (state.hardwareOutput) label = "硬件输出已启用";
  getStatusText(dom.hardwareStatus).textContent = label;
}

function setModelLoading(title, detail) {
  dom.loadState.classList.remove("is-hidden", "is-error");
  dom.loadTitle.textContent = title;
  dom.loadDetail.textContent = detail;
  dom.retryModel.classList.add("is-hidden");
}

function setModelError(detail) {
  dom.loadState.classList.add("is-error");
  dom.loadState.classList.remove("is-hidden");
  dom.loadTitle.textContent = "机器人模型加载失败";
  dom.loadDetail.textContent = detail;
  dom.retryModel.classList.remove("is-hidden");
  renderIcons();
}

function showToast(message, isError = false) {
  window.clearTimeout(state.toastTimer);
  dom.toast.textContent = message;
  dom.toast.classList.toggle("is-error", isError);
  dom.toast.classList.add("is-visible");
  state.toastTimer = window.setTimeout(() => dom.toast.classList.remove("is-visible"), 2400);
}

async function apiFetch(url, options = {}) {
  const response = await fetch(url, {
    cache: "no-store",
    ...options,
    headers: {
      Accept: "application/json",
      ...(options.body ? { "Content-Type": "application/json" } : {}),
      ...options.headers,
    },
  });

  let payload = null;
  try {
    payload = await response.json();
  } catch {
    payload = null;
  }

  if (!response.ok) {
    const message = payload?.error?.message || `请求失败（HTTP ${response.status}）`;
    const error = new Error(message);
    error.status = response.status;
    error.code = payload?.error?.code || "http_error";
    error.payload = payload;
    throw error;
  }
  return payload;
}

function updateStateMeta(payload) {
  if (!payload || typeof payload !== "object") return;
  const incomingRevision = finiteNumber(payload.revision, state.revision);
  if ((state.legLift.draft || state.legLift.localPreviewJoints) && !state.legLift.applying && incomingRevision > state.revision) {
    cancelLegLiftPreview({ message: "模型状态已变化，升降预览已取消", type: "warning" });
  }
  state.revision = Math.max(state.revision, incomingRevision);
  dom.revisionValue.textContent = String(state.revision);
  setHardwareStatus(payload.ros_connected, payload.hardware_output);

  const updatedAt = finiteNumber(payload.updated_at, 0);
  if (updatedAt > 0) {
    const date = new Date(updatedAt * 1000);
    dom.stateTime.textContent = date.toLocaleTimeString("zh-CN", { hour12: false });
    dom.stateTime.dateTime = date.toISOString();
    dom.stateTime.title = date.toLocaleString("zh-CN", { hour12: false });
  }
}

function normalizeJoint(raw) {
  if (!raw || typeof raw.name !== "string") return null;
  const lower = finiteNumber(raw.lower, -Math.PI);
  const upper = finiteNumber(raw.upper, Math.PI);
  if (upper < lower) return null;
  const value = clamp(finiteNumber(raw.value, 0), lower, upper);
  return {
    name: raw.name,
    group: GROUP_LABELS[raw.group] ? raw.group : "other",
    lower,
    upper,
    velocity: Math.max(0, finiteNumber(raw.velocity, 0)),
    value,
  };
}

function makeJointRow(joint) {
  const row = document.createElement("div");
  row.className = "joint-row";
  row.dataset.joint = joint.name;

  const header = document.createElement("div");
  header.className = "joint-row-header";

  const name = document.createElement("span");
  name.className = "joint-name";
  name.textContent = joint.name;
  name.title = joint.name;

  const numberWrap = document.createElement("label");
  numberWrap.className = "number-wrap";
  numberWrap.title = `${joint.name} 数值`;

  const number = document.createElement("input");
  number.className = "joint-number";
  number.type = "number";
  number.min = String(joint.lower);
  number.max = String(joint.upper);
  number.step = "0.0001";
  number.value = fixed(joint.value);
  number.dataset.joint = joint.name;
  number.setAttribute("aria-label", `${joint.name} 角度`);

  const unit = document.createElement("span");
  unit.textContent = "rad";
  numberWrap.append(number, unit);
  header.append(name, numberWrap);

  const range = document.createElement("input");
  range.className = "joint-range";
  range.type = "range";
  range.min = String(joint.lower);
  range.max = String(joint.upper);
  range.step = "0.0001";
  range.value = String(joint.value);
  range.dataset.joint = joint.name;
  range.setAttribute("aria-label", `${joint.name} 角度`);

  const limits = document.createElement("div");
  limits.className = "limit-labels";
  const lower = document.createElement("span");
  const upper = document.createElement("span");
  lower.textContent = fixed(joint.lower);
  upper.textContent = fixed(joint.upper);
  limits.append(lower, upper);
  row.append(header, range, limits);

  range.addEventListener("input", () => {
    applyJointValue(joint.name, finiteNumber(range.value, joint.value), true);
  });
  range.addEventListener("change", flushPositions);

  number.addEventListener("change", () => {
    applyJointValue(joint.name, finiteNumber(number.value, joint.value), true);
    number.value = fixed(state.jointMeta.get(joint.name)?.value ?? joint.value);
    flushPositions();
  });
  number.addEventListener("keydown", (event) => {
    if (event.key === "Enter") {
      number.blur();
    }
  });

  row.addEventListener("click", (event) => {
    if (event.target.matches("input")) return;
    selectJoint(joint.name, null, false);
  });

  state.jointRows.set(joint.name, { row, range, number });
  return row;
}

function makeLegLiftWorkbench() {
  const section = document.createElement("section");
  section.className = "leg-lift-workbench";
  section.innerHTML = `
    <div class="lift-heading">
      <div>
        <strong>升降联动</strong>
        <span class="simulation-badge">仿真预览</span>
      </div>
      <span class="feedback-status">实机未连接 · 无实测数据</span>
    </div>
    <div class="lift-heights">
      <span>已应用身高 <b data-lift-current-height>-- m</b></span>
      <span>预览身高 <b data-lift-target-height>-- m</b></span>
    </div>
    <div class="lift-master-control">
      <div class="lift-control-label">
        <label title="标准视觉模型从 base_link 基准平面到头部最高点的估算高度">整机身高</label>
        <label class="lift-number-wrap">
          <input data-lift-number type="number" step="0.001" aria-label="整机身高，米" disabled>
          <span>m</span>
        </label>
      </div>
      <input class="lift-range" data-lift-range type="range" min="0" max="1" step="0.001" value="0" aria-label="整机身高，米" disabled>
      <div class="lift-limit-labels"><span data-lift-min>-- m</span><span data-lift-max>-- m</span></div>
    </div>
    <div class="lift-joint-table" role="table" aria-label="升降联动关节目标">
      <div class="lift-table-head" role="row">
        <span role="columnheader">参与关节</span>
        <span role="columnheader">已应用目标</span>
        <span role="columnheader">预览目标</span>
        <span role="columnheader">实测反馈</span>
      </div>
    </div>
    <p class="lift-message" data-lift-message aria-live="polite">正在连接升降联动服务</p>
    <div class="lift-actions">
      <button class="lift-button" data-lift-cancel type="button" disabled>取消预览</button>
      <button class="lift-button" data-lift-rollback type="button" disabled>回滚上次</button>
      <button class="lift-button is-primary" data-lift-apply type="button" disabled>应用到模型</button>
    </div>`;

  const jointTable = section.querySelector(".lift-joint-table");
  const jointRows = new Map();
  LEG_LIFT_JOINTS.forEach((name) => {
    const row = document.createElement("div");
    row.className = "lift-table-row";
    row.setAttribute("role", "row");
    row.innerHTML = `
      <span class="lift-table-name" role="cell"></span>
      <span data-lift-model role="cell">--</span>
      <span class="lift-table-target" data-lift-target role="cell">--</span>
      <span class="lift-table-feedback" role="cell">--</span>`;
    row.querySelector(".lift-table-name").textContent = name;
    jointRows.set(name, {
      model: row.querySelector("[data-lift-model]"),
      target: row.querySelector("[data-lift-target]"),
    });
    jointTable.append(row);
  });

  state.legLift.elements = {
    section,
    currentHeight: section.querySelector("[data-lift-current-height]"),
    targetHeight: section.querySelector("[data-lift-target-height]"),
    number: section.querySelector("[data-lift-number]"),
    range: section.querySelector("[data-lift-range]"),
    min: section.querySelector("[data-lift-min]"),
    max: section.querySelector("[data-lift-max]"),
    message: section.querySelector("[data-lift-message]"),
    cancel: section.querySelector("[data-lift-cancel]"),
    rollback: section.querySelector("[data-lift-rollback]"),
    apply: section.querySelector("[data-lift-apply]"),
    jointRows,
  };

  state.legLift.elements.range.addEventListener("input", (event) => {
    previewLegLiftLocally(overallToMechanismHeight(finiteNumber(event.target.value, 0)));
  });
  state.legLift.elements.range.addEventListener("change", (event) => {
    requestLegLiftPreview(overallToMechanismHeight(finiteNumber(event.target.value, 0)));
  });
  state.legLift.elements.number.addEventListener("change", (event) => {
    const overallHeightM = clamp(
      finiteNumber(event.target.value, 0),
      state.legLift.overallRange?.min ?? 0,
      state.legLift.overallRange?.max ?? 0,
    );
    event.target.value = overallHeightM.toFixed(3);
    const mechanismHeightM = overallToMechanismHeight(overallHeightM);
    previewLegLiftLocally(mechanismHeightM);
    requestLegLiftPreview(mechanismHeightM);
  });
  state.legLift.elements.number.addEventListener("keydown", (event) => {
    if (event.key === "Enter") event.target.blur();
  });
  state.legLift.elements.cancel.addEventListener("click", () => cancelLegLiftPreview());
  state.legLift.elements.apply.addEventListener("click", applyLegLiftDraft);
  state.legLift.elements.rollback.addEventListener("click", rollbackLegLift);
  updateLegLiftUI();
  return section;
}

function makeExpertLegControls(joints) {
  const details = document.createElement("details");
  details.className = "expert-joints";
  const summary = document.createElement("summary");
  summary.className = "expert-summary";
  summary.innerHTML = "<strong>专家独立</strong><span>5 个关节 · 仿真目标</span>";
  const caution = document.createElement("p");
  caution.className = "expert-caution";
  caution.textContent = "独立关节目标不代表机构安全位";
  details.append(summary, caution);
  joints.forEach((joint) => details.append(makeJointRow(joint)));
  return details;
}

function renderJointControls(joints) {
  dom.jointList.replaceChildren();
  state.jointRows.clear();
  const grouped = new Map();
  [...GROUPS, "other"].forEach((group) => grouped.set(group, []));
  joints.forEach((joint) => grouped.get(joint.group)?.push(joint));

  [...GROUPS, "other"].forEach((group) => {
    const values = grouped.get(group);
    if (!values?.length) return;

    const details = document.createElement("details");
    details.className = "joint-group";
    details.dataset.group = group;
    details.dataset.searchText = group === "leg" ? "腿部 升降 联动 高度 专家独立" : GROUP_LABELS[group] || "其他";
    details.open = true;

    const summary = document.createElement("summary");
    summary.className = "group-summary";
    const label = document.createElement("strong");
    label.textContent = GROUP_LABELS[group] || "其他";
    const count = document.createElement("span");
    count.textContent = `${values.length} 关节`;
    summary.append(label, count);
    details.append(summary);
    if (group === "leg") {
      details.append(makeLegLiftWorkbench(), makeExpertLegControls(values));
    } else {
      values.forEach((joint) => details.append(makeJointRow(joint)));
    }
    dom.jointList.append(details);
  });

  dom.jointCount.textContent = String(joints.length);
  dom.zeroAll.disabled = !state.apiOnline || joints.length === 0;
  filterJoints();
}

async function loadJointMetadata() {
  try {
    const payload = await apiFetch("/api/joints");
    const joints = Array.isArray(payload?.joints)
      ? payload.joints.map(normalizeJoint).filter(Boolean)
      : [];
    if (!joints.length) throw new Error("服务没有返回可控关节");

    state.jointMeta.clear();
    joints.forEach((joint) => state.jointMeta.set(joint.name, joint));
    state.revision = Math.max(state.revision, finiteNumber(payload.revision, state.revision));
    dom.revisionValue.textContent = String(state.revision);
    renderJointControls(joints);
    setServiceOnline(true);
    applyAllToRobot();
    loadLegLift();
    return true;
  } catch (error) {
    setServiceOnline(false);
    dom.apiWarningText.textContent = error.message || "关节服务不可用";
    return false;
  }
}

function normalizeLegLiftJoints(rawJoints) {
  const joints = new Map();
  if (Array.isArray(rawJoints)) {
    rawJoints.forEach((joint) => {
      if (LEG_LIFT_JOINTS.includes(joint?.name) && Number.isFinite(Number(joint.value))) {
        joints.set(joint.name, Number(joint.value));
      }
    });
  } else if (rawJoints && typeof rawJoints === "object") {
    LEG_LIFT_JOINTS.forEach((name) => {
      if (Number.isFinite(Number(rawJoints[name]))) joints.set(name, Number(rawJoints[name]));
    });
  } else {
    throw new Error("升降联动缺少参与关节");
  }
  if (LEG_LIFT_JOINTS.some((name) => !joints.has(name))) throw new Error("升降联动关节数据不完整");
  return joints;
}

function normalizeLegLiftPayload(payload, requireRange = false) {
  // GET returns the mechanism directly; POST wraps it with commit/state metadata.
  const mechanism = payload?.mechanism || payload;
  const heightM = Number(mechanism?.height_m);
  const revision = Number(mechanism?.revision ?? payload?.state?.revision);
  if (!Number.isFinite(heightM) || !Number.isInteger(revision) || revision < 0) {
    throw new Error("升降联动响应无效");
  }
  let range = null;
  if (mechanism?.height_range_m) {
    const min = Number(mechanism.height_range_m.min);
    const max = Number(mechanism.height_range_m.max);
    if (Number.isFinite(min) && Number.isFinite(max) && max >= min) range = { min, max };
  }
  if (requireRange && !range) throw new Error("升降联动缺少高度范围");
  const reportedOverallOffsetM = Number(mechanism?.overall_height_definition?.offset_m);
  const overallOffsetM = Number.isFinite(reportedOverallOffsetM)
    ? reportedOverallOffsetM
    : MODEL_OVERALL_HEIGHT_OFFSET_M;
  const reportedOverallHeightM = Number(mechanism?.overall_height_m);
  const overallHeightM = Number.isFinite(reportedOverallHeightM)
    ? reportedOverallHeightM
    : heightM + overallOffsetM;
  let overallRange = null;
  if (mechanism?.overall_height_range_m) {
    const min = Number(mechanism.overall_height_range_m.min);
    const max = Number(mechanism.overall_height_range_m.max);
    if (Number.isFinite(min) && Number.isFinite(max) && max >= min) overallRange = { min, max };
  }
  if (!overallRange && range) {
    overallRange = { min: range.min + overallOffsetM, max: range.max + overallOffsetM };
  }
  if (requireRange && !overallRange) throw new Error("升降联动缺少整机身高范围");
  const constraint = mechanism?.constraint && typeof mechanism.constraint === "object"
    ? { ...mechanism.constraint }
    : {};
  if (typeof mechanism?.on_manifold === "boolean" && typeof constraint.on_manifold !== "boolean") {
    constraint.on_manifold = mechanism.on_manifold;
  }
  return {
    heightM,
    overallHeightM,
    overallOffsetM,
    overallRange,
    revision,
    range,
    joints: normalizeLegLiftJoints(mechanism.joints),
    constraint: {
      on_manifold: constraint.on_manifold !== false,
      position_error_m: finiteNumber(constraint.position_error_m ?? mechanism.position_error_m, 0),
      orientation_error_rad: finiteNumber(constraint.orientation_error_rad ?? mechanism.orientation_error_rad, 0),
      source: constraint.source || mechanism.source || "unknown",
      calibrated: constraint.calibrated === true || mechanism.calibrated === true,
    },
  };
}

function mechanismToOverallHeight(heightM) {
  return heightM + finiteNumber(state.legLift.overallHeightOffsetM, 0);
}

function overallToMechanismHeight(overallHeightM) {
  return overallHeightM - finiteNumber(state.legLift.overallHeightOffsetM, 0);
}

function normalizeLegLiftCurve(rawCurve) {
  if (rawCurve?.interpolation !== "linear_preview_only" || !Array.isArray(rawCurve.samples)) return [];
  const samples = rawCurve.samples.map((sample) => {
    const heightM = Number(sample?.height_m);
    if (!Number.isFinite(heightM)) return null;
    try {
      return { heightM, joints: normalizeLegLiftJoints(sample.joints) };
    } catch {
      return null;
    }
  }).filter(Boolean);
  if (samples.length < 2) return [];
  for (let index = 1; index < samples.length; index += 1) {
    if (samples[index].heightM <= samples[index - 1].heightM) return [];
  }
  return samples;
}

function interpolateLegLiftCurve(heightM) {
  const curve = state.legLift.curve;
  if (curve.length < 2) return null;
  const bounded = clamp(heightM, curve[0].heightM, curve[curve.length - 1].heightM);
  let low = 0;
  let high = curve.length - 1;
  while (high - low > 1) {
    const middle = Math.floor((low + high) / 2);
    if (curve[middle].heightM <= bounded) low = middle;
    else high = middle;
  }
  const before = curve[low];
  const after = curve[high];
  const ratio = (bounded - before.heightM) / (after.heightM - before.heightM);
  return new Map(LEG_LIFT_JOINTS.map((name) => [
    name,
    before.joints.get(name) + (after.joints.get(name) - before.joints.get(name)) * ratio,
  ]));
}

function setLegLiftMessage(message, type = "muted") {
  state.legLift.message = message;
  state.legLift.messageType = type;
  updateLegLiftUI();
}

function updateLegLiftUI() {
  const lift = state.legLift;
  const elements = lift.elements;
  if (!elements) return;
  const currentMechanismHeightM = lift.committedHeightM;
  const targetMechanismHeightM = lift.requestedHeightM ?? lift.draft?.heightM ?? currentMechanismHeightM;
  const currentHeightM = Number.isFinite(currentMechanismHeightM)
    ? mechanismToOverallHeight(currentMechanismHeightM)
    : null;
  const targetHeightM = Number.isFinite(targetMechanismHeightM)
    ? mechanismToOverallHeight(targetMechanismHeightM)
    : null;
  const targetJoints = lift.draft?.joints || lift.localPreviewJoints || lift.committedJoints;
  const hasRange = Boolean(lift.range && lift.overallRange);
  const controlsDisabled = !lift.available || !hasRange || lift.loading || lift.applying;

  elements.currentHeight.textContent = Number.isFinite(currentHeightM) ? `${currentHeightM.toFixed(3)} m` : "-- m";
  elements.targetHeight.textContent = Number.isFinite(targetHeightM) ? `${targetHeightM.toFixed(3)} m` : "-- m";
  if (hasRange) {
    elements.range.min = String(lift.overallRange.min);
    elements.range.max = String(lift.overallRange.max);
    elements.range.step = "0.001";
    elements.number.min = String(lift.overallRange.min);
    elements.number.max = String(lift.overallRange.max);
    elements.min.textContent = `${lift.overallRange.min.toFixed(3)} m`;
    elements.max.textContent = `${lift.overallRange.max.toFixed(3)} m`;
    if (Number.isFinite(targetHeightM)) {
      elements.range.value = String(targetHeightM);
      if (document.activeElement !== elements.number) elements.number.value = targetHeightM.toFixed(3);
    }
  }
  elements.range.disabled = controlsDisabled;
  elements.number.disabled = controlsDisabled;

  LEG_LIFT_JOINTS.forEach((name) => {
    const row = elements.jointRows.get(name);
    const modelValue = state.jointMeta.get(name)?.value;
    const targetValue = targetJoints.get(name) ?? modelValue;
    row.model.textContent = Number.isFinite(modelValue) ? fixed(modelValue) : "--";
    row.target.textContent = Number.isFinite(targetValue) ? fixed(targetValue) : "--";
  });

  elements.section.classList.toggle("is-previewing", Boolean(lift.draft || lift.localPreviewJoints));
  elements.message.textContent = lift.message;
  elements.message.dataset.type = lift.messageType;
  elements.cancel.disabled = (!lift.draft && !lift.localPreviewJoints) || lift.applying;
  elements.apply.disabled = !lift.draft || lift.applying || lift.draft.baseRevision !== state.revision;
  elements.rollback.disabled = !lift.undo || Boolean(lift.draft || lift.localPreviewJoints) || lift.applying;
  elements.apply.textContent = lift.applying ? "处理中" : "应用到模型";
}

function applyLegLiftRobotPreview(joints) {
  if (!state.robot) return;
  joints.forEach((value, name) => {
    if (state.robot.joints?.[name]) state.robot.setJointValue(name, value);
  });
  state.robot.updateMatrixWorld(true);
}

async function loadLegLift({ quiet = false } = {}) {
  const lift = state.legLift;
  const requestId = ++lift.requestId;
  if (!quiet) {
    lift.loading = true;
    setLegLiftMessage("正在连接升降联动服务", "muted");
  }
  try {
    const payload = await apiFetch("/api/mechanisms/leg-lift");
    if (requestId !== lift.requestId) return false;
    const normalized = normalizeLegLiftPayload(payload, true);
    if (normalized.revision < state.revision) return false;
    lift.available = true;
    lift.range = normalized.range;
    lift.overallRange = normalized.overallRange;
    lift.overallHeightOffsetM = normalized.overallOffsetM;
    lift.curve = normalizeLegLiftCurve(payload.preview_curve);
    if (lift.curve.length < 2) throw new Error("升降联动预览曲线无效");
    lift.constraint = normalized.constraint;
    lift.committedHeightM = normalized.heightM;
    lift.committedJoints = normalized.joints;
    state.revision = Math.max(state.revision, normalized.revision);
    dom.revisionValue.textContent = String(state.revision);
    if (!lift.draft) {
      lift.requestedHeightM = null;
      lift.localPreviewJoints = null;
      const onManifold = normalized.constraint?.on_manifold !== false;
      lift.message = onManifold ? "模型目标已同步 · 实机未连接" : "已应用目标不在升降联动约束上";
      lift.messageType = onManifold ? "muted" : "warning";
    }
    return true;
  } catch (error) {
    if (requestId !== lift.requestId) return false;
    lift.available = false;
    lift.message = error.status === 404 ? "升降联动服务未就绪，可使用专家独立" : (error.message || "升降联动服务不可用");
    lift.messageType = "warning";
    return false;
  } finally {
    if (requestId === lift.requestId) {
      lift.loading = false;
      updateLegLiftUI();
    }
  }
}

function previewLegLiftLocally(heightM) {
  const lift = state.legLift;
  if (!lift.available || !lift.range || lift.applying) return;
  const bounded = clamp(heightM, lift.range.min, lift.range.max);
  const joints = interpolateLegLiftCurve(bounded);
  if (!joints) return;
  lift.previewRequestId += 1;
  lift.requestedHeightM = bounded;
  lift.localPreviewJoints = joints;
  lift.draft = null;
  lift.message = "本地即时预览 · 松开后校验";
  lift.messageType = "preview";
  applyLegLiftRobotPreview(joints);
  updateLegLiftUI();
}

async function requestLegLiftPreview(heightM) {
  const lift = state.legLift;
  if (!lift.available || !lift.range || lift.applying) return;
  const bounded = clamp(heightM, lift.range.min, lift.range.max);
  const requestId = ++lift.previewRequestId;
  const baseRevision = state.revision;
  lift.requestedHeightM = bounded;
  lift.message = "正在校验预览目标";
  lift.messageType = "muted";
  updateLegLiftUI();
  try {
    const payload = await apiFetch("/api/mechanisms/leg-lift", {
      method: "POST",
      body: JSON.stringify({ height_m: bounded, base_revision: baseRevision, preview: true }),
    });
    if (requestId !== lift.previewRequestId) return;
    const normalized = normalizeLegLiftPayload(payload.mechanism);
    if (normalized.revision !== state.revision) {
      await handleLegLiftConflict(null, "状态版本已变化，预览已取消");
      return;
    }
    const previous = lift.draft;
    lift.draft = {
      baseRevision: normalized.revision,
      heightM: normalized.heightM,
      joints: normalized.joints,
      beforeJoints: previous?.beforeJoints ?? new Map(LEG_LIFT_JOINTS.map((name) => [name, state.jointMeta.get(name)?.value])),
    };
    lift.requestedHeightM = null;
    lift.localPreviewJoints = null;
    lift.message = "预览目标待应用 · 实机未连接";
    lift.messageType = "preview";
    applyLegLiftRobotPreview(normalized.joints);
    updateLegLiftUI();
  } catch (error) {
    if (requestId !== lift.previewRequestId) return;
    lift.requestedHeightM = null;
    lift.localPreviewJoints = null;
    if (error.status === 409 || error.code === "revision_conflict") {
      await handleLegLiftConflict(error, "状态版本冲突，预览已取消");
      return;
    }
    lift.message = `${error.message || "预览计算失败"} · 可重新调整`;
    lift.messageType = "error";
    applyAllToRobot();
    updateLegLiftUI();
  }
}

function cancelLegLiftPreview({ message = "预览已取消 · 模型目标未更改", type = "muted" } = {}) {
  const lift = state.legLift;
  lift.previewRequestId += 1;
  lift.draft = null;
  lift.requestedHeightM = null;
  lift.localPreviewJoints = null;
  lift.message = message;
  lift.messageType = type;
  applyAllToRobot();
  updateLegLiftUI();
}

function applyAuthoritativeState(payload) {
  if (!payload || typeof payload !== "object") return;
  updateStateMeta(payload);
  if (!payload.positions || typeof payload.positions !== "object") return;
  Object.entries(payload.positions).forEach(([name, value]) => {
    if (state.jointMeta.has(name) && Number.isFinite(Number(value))) applyJointValue(name, Number(value), false);
  });
}

async function handleLegLiftConflict(error, message) {
  cancelLegLiftPreview({ message, type: "warning" });
  const conflictRevision = Number(error?.payload?.error?.current_revision);
  if (Number.isInteger(conflictRevision)) {
    state.revision = Math.max(state.revision, conflictRevision);
    dom.revisionValue.textContent = String(state.revision);
  }
  applyAuthoritativeState(error?.payload?.state);
  await loadLegLift({ quiet: true });
  state.legLift.message = message;
  state.legLift.messageType = "warning";
  updateLegLiftUI();
}

async function applyLegLiftDraft() {
  const lift = state.legLift;
  const draft = lift.draft;
  if (!draft || lift.applying) return;
  if (draft.baseRevision !== state.revision) {
    await handleLegLiftConflict(null, "状态版本已变化，请重新预览");
    return;
  }
  lift.applying = true;
  updateLegLiftUI();
  try {
    const payload = await apiFetch("/api/mechanisms/leg-lift", {
      method: "POST",
      body: JSON.stringify({ height_m: draft.heightM, base_revision: draft.baseRevision, preview: false }),
    });
    const normalized = normalizeLegLiftPayload(payload.mechanism);
    if (!payload.committed) throw new Error("升降联动未提交");
    lift.undo = {
      beforeJoints: new Map(draft.beforeJoints),
      afterJoints: new Map(normalized.joints),
    };
    lift.committedHeightM = normalized.heightM;
    lift.committedJoints = normalized.joints;
    lift.draft = null;
    lift.requestedHeightM = null;
    lift.localPreviewJoints = null;
    applyAuthoritativeState(payload.state);
    normalized.joints.forEach((value, name) => applyJointValue(name, value, false));
    state.revision = Math.max(state.revision, normalized.revision);
    dom.revisionValue.textContent = String(state.revision);
    lift.message = "已应用到模型 · 实机未连接";
    lift.messageType = "success";
  } catch (error) {
    if (error.status === 409 || error.code === "revision_conflict") {
      lift.applying = false;
      await handleLegLiftConflict(error, "应用冲突，未更改模型目标");
      return;
    }
    lift.message = `${error.message || "应用失败"} · 可重试或取消`;
    lift.messageType = "error";
  } finally {
    lift.applying = false;
    updateLegLiftUI();
  }
}

async function rollbackLegLift() {
  const lift = state.legLift;
  const undo = lift.undo;
  if (!undo || lift.draft || lift.localPreviewJoints || lift.applying) return;
  lift.applying = true;
  lift.message = "正在核对并回滚模型目标";
  lift.messageType = "muted";
  updateLegLiftUI();
  try {
    const currentPayload = await apiFetch("/api/mechanisms/leg-lift");
    const current = normalizeLegLiftPayload(currentPayload, true);
    const unchanged = LEG_LIFT_JOINTS.every(
      (name) => Math.abs((current.joints.get(name) ?? Number.NaN) - (undo.afterJoints.get(name) ?? Number.NaN)) <= 1e-9,
    );
    if (!unchanged) {
      throw new Error("升降目标已被其他操作修改，回滚已取消");
    }
    const payload = await apiFetch("/api/joints", {
      method: "POST",
      body: JSON.stringify({
        positions: Object.fromEntries(undo.beforeJoints),
        base_revision: current.revision,
      }),
    });
    lift.undo = null;
    applyAuthoritativeState(payload);
    await loadLegLift({ quiet: true });
    lift.message = "已回滚模型目标 · 实机未连接";
    lift.messageType = "success";
  } catch (error) {
    if (error.status === 409 || error.code === "revision_conflict") {
      lift.undo = null;
      applyAuthoritativeState(error.payload?.state);
      await loadLegLift({ quiet: true });
      lift.message = "回滚发生版本冲突，未执行";
    } else {
      lift.message = error.message || "回滚失败，可重试";
    }
    lift.messageType = "error";
  } finally {
    lift.applying = false;
    updateLegLiftUI();
  }
}

function applyAllToRobot() {
  if (!state.robot) return;
  state.jointMeta.forEach((joint) => {
    if (state.robot.joints?.[joint.name]) {
      state.robot.setJointValue(joint.name, joint.value);
    }
  });
  state.robot.updateMatrixWorld(true);
}

function applyJointValue(name, nextValue, send = false) {
  const joint = state.jointMeta.get(name);
  if (!joint) return;
  const value = clamp(finiteNumber(nextValue, joint.value), joint.lower, joint.upper);
  joint.value = value;

  const controlsForJoint = state.jointRows.get(name);
  if (controlsForJoint) {
    controlsForJoint.range.value = String(value);
    if (document.activeElement !== controlsForJoint.number) {
      controlsForJoint.number.value = fixed(value);
    }
  }

  if (state.robot?.joints?.[name]) {
    state.robot.setJointValue(name, value);
    state.robot.updateMatrixWorld(true);
  }

  if (state.selectedJoint === name) {
    dom.selectedReadout.textContent = `${name}  目标 ${fixed(value)} rad`;
  }

  if (send) queuePosition(name, value);
}

function queuePosition(name, value) {
  if ((state.legLift.draft || state.legLift.localPreviewJoints) && LEG_LIFT_JOINTS.includes(name)) {
    cancelLegLiftPreview({ message: "已切换为专家独立目标，联动预览已取消", type: "warning" });
  }
  if (state.postFailed) {
    dom.apiWarningText.textContent = "请先刷新权威状态，再提交新的关节目标";
    updateApiWarning();
    return;
  }
  const wasEmpty = Object.keys(state.pendingPositions).length === 0;
  state.pendingPositions[name] = value;
  if (wasEmpty) state.pendingBaseRevision = state.revision;
  window.clearTimeout(state.postTimer);
  state.postTimer = window.setTimeout(flushPositions, POST_DEBOUNCE_MS);
}

async function flushPositions() {
  window.clearTimeout(state.postTimer);
  if (state.posting || Object.keys(state.pendingPositions).length === 0) return;

  const positions = state.pendingPositions;
  const baseRevision = state.pendingBaseRevision ?? state.revision;
  state.pendingPositions = {};
  state.pendingBaseRevision = null;
  state.inFlightPositions = positions;
  state.posting = true;
  try {
    const payload = await apiFetch("/api/joints", {
      method: "POST",
      body: JSON.stringify({ positions, base_revision: baseRevision }),
    });
    state.postFailed = false;
    setServiceOnline(true);
    updateStateMeta(payload);
    if (Object.keys(positions).some((name) => LEG_LIFT_JOINTS.includes(name))) loadLegLift({ quiet: true });
    if (Object.keys(state.pendingPositions).length) state.pendingBaseRevision = state.revision;
  } catch (error) {
    if (error.status === 409 || error.code === "revision_conflict") {
      state.pendingPositions = {};
      state.pendingBaseRevision = null;
      if (error.payload?.state) applyAuthoritativeState(error.payload.state);
      else await pollState();
      if (Object.keys(positions).some((name) => LEG_LIFT_JOINTS.includes(name))) loadLegLift({ quiet: true });
      dom.apiWarningText.textContent = "状态版本冲突，未提交专家关节目标";
      showToast("状态版本冲突，目标未提交", true);
    } else {
      // A failed command expires immediately; reconnecting must never replay it.
      state.pendingPositions = {};
      state.pendingBaseRevision = null;
      state.postFailed = true;
      setServiceOnline(Boolean(error.status));
      dom.apiWarningText.textContent = error.message || "关节目标提交失败";
      showToast(`${error.message || "关节目标提交失败"}，旧目标已作废`, true);
    }
    updateApiWarning();
  } finally {
    state.inFlightPositions = {};
    state.posting = false;
    if (!state.postFailed && Object.keys(state.pendingPositions).length) {
      state.postTimer = window.setTimeout(flushPositions, POST_DEBOUNCE_MS);
    }
  }
}

async function pollState() {
  try {
    const payload = await apiFetch("/api/state");
    setServiceOnline(true);
    if (finiteNumber(payload?.revision, -1) < state.revision) return;
    updateStateMeta(payload);
    const positions = payload?.positions;
    if (!positions || typeof positions !== "object") return;

    Object.entries(positions).forEach(([name, value]) => {
      if (state.drag?.name === name || name in state.pendingPositions || name in state.inFlightPositions) return;
      if ((state.legLift.draft || state.legLift.localPreviewJoints) && LEG_LIFT_JOINTS.includes(name)) return;
      const meta = state.jointMeta.get(name);
      if (meta && Number.isFinite(Number(value))) applyJointValue(name, Number(value), false);
    });
    updateLegLiftUI();
  } catch (error) {
    setServiceOnline(false);
    dom.apiWarningText.textContent = error.message || "状态服务不可用";
  }
}

function filterJoints() {
  const query = dom.jointSearch.value.trim().toLocaleLowerCase("zh-CN");
  dom.clearSearch.classList.toggle("is-visible", query.length > 0);
  let totalVisible = 0;

  dom.jointList.querySelectorAll(".joint-group").forEach((group) => {
    let groupVisible = 0;
    const groupMatch = Boolean(query) && group.dataset.searchText.toLocaleLowerCase("zh-CN").includes(query);
    group.querySelectorAll(".joint-row").forEach((row) => {
      const visible = !query || row.dataset.joint.toLocaleLowerCase("zh-CN").includes(query) || groupMatch;
      row.classList.toggle("is-hidden", !visible);
      if (visible) groupVisible += 1;
    });
    group.classList.toggle("is-hidden", groupVisible === 0);
    if (query && groupVisible) {
      group.open = true;
      group.querySelector(".expert-joints")?.setAttribute("open", "");
    }
    totalVisible += groupVisible;
  });
  dom.emptyState.classList.toggle("is-hidden", totalVisible !== 0 || state.jointMeta.size === 0);
}

function resolveMeshUrl(path, isStandard = false) {
  const source = String(path);
  if (isStandard) {
    const cleanSource = source.split(/[?#]/, 1)[0];
    const filename = cleanSource.slice(cleanSource.lastIndexOf("/") + 1);
    if (!filename || !/\.glb$/i.test(filename)) return source;
    return `/standard/meshes/${encodeURIComponent(decodeURIComponent(filename))}`;
  }
  if (source.startsWith("/standard/")) return source;
  if (/^https?:\/\//i.test(source)) return source;
  const meshPath = source.match(/(?:^|\/)(meshes\/.*)$/)?.[1];
  if (meshPath) return `/model/${meshPath}`;
  if (source.startsWith("/model/")) return source;
  const packageMatch = source.match(/package:\/\/[^/]+\/(.+)$/);
  if (packageMatch) return `/model/${packageMatch[1]}`;
  return `/model/${source.replace(/^\.?\//, "")}`;
}

function loadObjWithMaterial(url, manager, done, onError) {
  const loadObject = (materials = null) => {
    const objLoader = new OBJLoader(manager);
    if (materials) objLoader.setMaterials(materials);
    objLoader.load(url, done, undefined, (error) => {
      onError(error);
      done(null);
    });
  };

  const mtlUrl = url.replace(/\.obj(?:\?.*)?$/i, ".mtl");
  const resourcePath = url.slice(0, url.lastIndexOf("/") + 1);
  const mtlLoader = new MTLLoader(manager);
  mtlLoader.setResourcePath(resourcePath);
  mtlLoader.load(
    mtlUrl,
    (materials) => {
      try {
        materials.preload();
        loadObject(materials);
      } catch (error) {
        onError(error);
        loadObject();
      }
    },
    undefined,
    (error) => {
      onError(error);
      loadObject();
    },
  );
}

async function initThree() {
  const [threeModule, controlsModule, objModule, mtlModule, stlModule, gltfModule, urdfModule] = await Promise.all([
    import("three"),
    import("three/addons/controls/OrbitControls.js"),
    import("three/addons/loaders/OBJLoader.js"),
    import("three/addons/loaders/MTLLoader.js"),
    import("three/addons/loaders/STLLoader.js"),
    import("three/addons/loaders/GLTFLoader.js"),
    import("urdf-loader"),
  ]);
  THREE = threeModule;
  OrbitControls = controlsModule.OrbitControls;
  OBJLoader = objModule.OBJLoader;
  MTLLoader = mtlModule.MTLLoader;
  STLLoader = stlModule.STLLoader;
  GLTFLoader = gltfModule.GLTFLoader;
  URDFLoader = urdfModule.default;
  if (typeof URDFLoader !== "function") {
    throw new TypeError("urdf-loader 没有提供默认构造函数");
  }

  scene = new THREE.Scene();
  scene.background = new THREE.Color(0xe4eae8);
  scene.fog = new THREE.Fog(0xe4eae8, 7, 18);

  camera = new THREE.PerspectiveCamera(42, 1, 0.01, 100);
  camera.position.set(3.2, 2.5, 3.2);

  renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false, powerPreference: "high-performance" });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.outputColorSpace = THREE.SRGBColorSpace;
  renderer.setSize(dom.scene.clientWidth, dom.scene.clientHeight, false);
  dom.scene.append(renderer.domElement);

  controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.dampingFactor = 0.08;
  controls.screenSpacePanning = true;
  controls.minDistance = 0.5;
  controls.maxDistance = 14;
  controls.target.set(0, 1, 0);

  scene.add(new THREE.HemisphereLight(0xffffff, 0x889491, 2.1));
  const keyLight = new THREE.DirectionalLight(0xffffff, 2.3);
  keyLight.position.set(4, 7, 5);
  scene.add(keyLight);
  const fillLight = new THREE.DirectionalLight(0xb9d5d0, 0.9);
  fillLight.position.set(-4, 3, -3);
  scene.add(fillLight);

  ground = new THREE.GridHelper(12, 36, 0x71817e, 0xb6c1be);
  ground.material.transparent = true;
  ground.material.opacity = 0.72;
  scene.add(ground);

  resizeObserver = new ResizeObserver(resizeRenderer);
  resizeObserver.observe(dom.scene);
  bindScenePointerEvents();
  setMode(state.mode);
  animate();
  threeReady = true;
}

function resizeRenderer() {
  if (!renderer || !camera) return;
  const width = Math.max(1, dom.scene.clientWidth);
  const height = Math.max(1, dom.scene.clientHeight);
  camera.aspect = width / height;
  camera.updateProjectionMatrix();
  renderer.setSize(width, height, false);
}

function fitRobot() {
  if (!state.robot) return;
  state.robot.updateMatrixWorld(true);
  const box = new THREE.Box3().setFromObject(state.robot);
  if (box.isEmpty()) return;
  const center = box.getCenter(new THREE.Vector3());
  const size = box.getSize(new THREE.Vector3());
  const radius = Math.max(size.x, size.y, size.z) * 0.58;
  ground.position.y = box.min.y - 0.006;
  const fov = THREE.MathUtils.degToRad(camera.fov);
  const distance = Math.max(1.4, radius / Math.tan(fov / 2) * 1.2);
  const direction = new THREE.Vector3(1.25, 0.72, 1.25).normalize();
  camera.position.copy(center).addScaledVector(direction, distance);
  camera.near = Math.max(0.01, distance / 100);
  camera.far = Math.max(50, distance * 12);
  camera.updateProjectionMatrix();
  controls.target.copy(center);
  controls.update();
}

function disposeSelectionBox() {
  if (!state.selectionBox) return;
  scene?.remove(state.selectionBox);
  state.selectionBox.geometry?.dispose();
  state.selectionBox.material?.dispose();
  state.selectionBox = null;
  state.selectedMesh = null;
}

function disposeRobot(robot) {
  if (!robot) return;
  const geometries = new Set();
  const materials = new Set();
  const textures = new Set();
  robot.traverse((object) => {
    if (object.geometry?.dispose && !geometries.has(object.geometry)) {
      geometries.add(object.geometry);
      object.geometry.dispose();
    }
    const objectMaterials = Array.isArray(object.material) ? object.material : [object.material];
    objectMaterials.filter(Boolean).forEach((material) => {
      if (materials.has(material)) return;
      materials.add(material);
      Object.values(material).forEach((value) => {
        if (value?.isTexture && !textures.has(value)) {
          textures.add(value);
          value.dispose();
        }
      });
      material.dispose?.();
    });
  });
}

function loadRobot() {
  const requestId = ++state.modelRequest;
  const isLite = state.modelQuality === "lite";
  const isStandard = state.modelQuality === "standard";
  const modelUrl = isStandard ? STANDARD_MODEL_URL : MODEL_URL;
  const loadingTitle = isLite ? "正在加载轻量模型" : (isStandard ? "正在加载标准模型" : "正在加载精细模型");
  setModelLoading(loadingTitle, "准备 URDF 与网格资源");

  disposeSelectionBox();
  if (state.robot) {
    scene.remove(state.robot);
    disposeRobot(state.robot);
    state.robot = null;
  }

  let resourceErrors = 0;
  let pendingMeshes = 0;
  let requestedMeshes = 0;
  let completedMeshes = 0;
  let loadedMeshes = 0;
  const failedMeshUrls = [];
  let robotParsed = false;
  let finalized = false;
  let parsedRobot = null;

  const finalizeModel = () => {
    if (finalized || !robotParsed || pendingMeshes !== 0) return;
    finalized = true;
    if (requestId !== state.modelRequest) {
      disposeRobot(parsedRobot);
      return;
    }
    if (!parsedRobot || state.robot !== parsedRobot) return;
    let attachedMeshes = 0;
    parsedRobot.traverse((object) => {
      if (object.isMesh && object.geometry?.attributes?.position?.count > 0) attachedMeshes += 1;
    });
    if (loadedMeshes === 0 || attachedMeshes === 0) {
      if (isStandard) {
        const failedName = failedMeshUrls[0]?.split("/").pop();
        showToast(`标准模型加载失败${failedName ? `：${failedName}` : ""}，已切换轻量模型`, true);
        setModelQuality("lite");
        return;
      }
      const detail = requestedMeshes === 0
        ? "URDF 已读取，但没有解析出模型网格。请检查 package:// 路径映射。"
        : `URDF 已读取，但 ${requestedMeshes} 项模型网格均加载失败。请检查 /model/meshes/ 资源。`;
      setModelError(detail);
      return;
    }
    applyAllToRobot();
    fitRobot();
    dom.loadState.classList.add("is-hidden");
    if (resourceErrors) showToast(`${resourceErrors} 项网格或材质未加载`, true);
  };

  const manager = new THREE.LoadingManager();
  manager.onProgress = (_url, loaded, total) => {
    if (requestId !== state.modelRequest) return;
    if (requestedMeshes === 0) dom.loadDetail.textContent = `正在读取 URDF（${loaded} / ${total}）`;
  };

  const loader = new URDFLoader(manager);
  loader.packages = {
    galbot_one_golf_description: "/model/",
  };
  loader.parseVisual = !isLite;
  loader.parseCollision = isLite;
  loader.loadMeshCb = (path, loadingManager, done) => {
    const url = resolveMeshUrl(path, isStandard);
    const cleanPath = url.split("?")[0].toLowerCase();
    const managerForMesh = loadingManager || manager;
    let settled = false;
    pendingMeshes += 1;
    requestedMeshes += 1;
    dom.loadDetail.textContent = `正在加载模型网格（${completedMeshes} / ${requestedMeshes}）`;

    const reportError = (error) => {
      resourceErrors += 1;
      failedMeshUrls.push(url);
      console.warn(`Mesh resource failed: ${url}`, error);
    };
    const finish = (object) => {
      if (settled) return;
      settled = true;
      try {
        if (isLite && object) {
          object.traverse((child) => {
            child.visible = true;
          });
        }
        done(object);
        if (object) loadedMeshes += 1;
      } catch (error) {
        reportError(error);
      } finally {
        pendingMeshes -= 1;
        completedMeshes += 1;
        if (requestId === state.modelRequest) {
          dom.loadDetail.textContent = `已加载模型网格（${completedMeshes} / ${requestedMeshes}）`;
        }
        queueMicrotask(finalizeModel);
      }
    };

    if (cleanPath.endsWith(".obj")) {
      loadObjWithMaterial(url, managerForMesh, finish, reportError);
    } else if (cleanPath.endsWith(".glb") || cleanPath.endsWith(".gltf")) {
      new GLTFLoader(managerForMesh).load(
        url,
        (gltf) => finish(gltf.scene),
        undefined,
        (error) => {
          reportError(error);
          finish(null);
        },
      );
    } else if (cleanPath.endsWith(".stl")) {
      new STLLoader(managerForMesh).load(
        url,
        (geometry) => finish(new THREE.Mesh(geometry, new THREE.MeshStandardMaterial({ color: 0x87928f, roughness: 0.72 }))),
        undefined,
        (error) => {
          reportError(error);
          finish(null);
        },
      );
    } else {
      reportError(new Error(`不支持的网格格式：${url}`));
      finish(null);
    }
  };

  loader.load(
    modelUrl,
    (robot) => {
      parsedRobot = robot;
      robotParsed = true;
      if (requestId !== state.modelRequest) {
        queueMicrotask(finalizeModel);
        return;
      }
      robot.rotation.x = -Math.PI / 2;
      robot.traverse((object) => {
        if (isLite && object.isURDFCollider) object.visible = true;
        if (!object.isMesh) return;
        if (isLite) object.visible = true;
        object.castShadow = false;
        object.receiveShadow = false;
      });
      state.robot = robot;
      scene.add(robot);
      applyAllToRobot();
      queueMicrotask(finalizeModel);
    },
    undefined,
    (error) => {
      if (requestId !== state.modelRequest) return;
      if (isStandard) {
        showToast("标准模型加载失败，已切换轻量模型", true);
        setModelQuality("lite");
        return;
      }
      const detail = navigator.onLine
        ? `无法读取 ${modelUrl}。Three.js CDN 或模型服务可能不可用。`
        : "网络已断开，Three.js CDN 与模型资源不可用。";
      setModelError(detail);
      console.error("URDF load failed", error);
    },
  );
}

function selectJoint(name, mesh = null, scroll = true) {
  const joint = state.jointMeta.get(name);
  if (!joint) return;
  state.selectedJoint = name;
  state.jointRows.forEach(({ row }, rowName) => row.classList.toggle("is-selected", rowName === name));
  dom.selectedReadout.textContent = `${name}  目标 ${fixed(joint.value)} rad`;

  disposeSelectionBox();
  state.selectedMesh = mesh;
  if (mesh) {
    state.selectionBox = new THREE.BoxHelper(mesh, 0xd18424);
    state.selectionBox.material.depthTest = false;
    state.selectionBox.renderOrder = 4;
    scene.add(state.selectionBox);
  }

  const row = state.jointRows.get(name)?.row;
  if (row && scroll) row.scrollIntoView({ block: "nearest", behavior: "smooth" });
}

function findControllableJoint(object) {
  let current = object;
  while (current && current !== state.robot) {
    if (current.name && state.jointMeta.has(current.name) && state.robot?.joints?.[current.name] === current) {
      return current.name;
    }
    current = current.parent;
  }
  return null;
}

function raycastRobot(event) {
  if (!state.robot || !renderer) return null;
  const rect = renderer.domElement.getBoundingClientRect();
  const pointer = new THREE.Vector2(
    ((event.clientX - rect.left) / rect.width) * 2 - 1,
    -((event.clientY - rect.top) / rect.height) * 2 + 1,
  );
  const raycaster = new THREE.Raycaster();
  raycaster.setFromCamera(pointer, camera);
  return raycaster.intersectObject(state.robot, true).find((hit) => hit.object.isMesh) || null;
}

function bindScenePointerEvents() {
  const canvas = renderer.domElement;
  canvas.addEventListener("pointerdown", (event) => {
    if (state.mode !== "joint" || event.button !== 0) return;
    const hit = raycastRobot(event);
    const name = hit ? findControllableJoint(hit.object) : null;
    if (!name) {
      if (hit) showToast("该部件没有可调父关节");
      return;
    }

    const joint = state.jointMeta.get(name);
    selectJoint(name, hit.object);
    state.drag = {
      pointerId: event.pointerId,
      name,
      startX: event.clientX,
      startValue: joint.value,
      moved: false,
    };
    canvas.setPointerCapture(event.pointerId);
    dom.scene.classList.add("is-dragging-joint");
    event.preventDefault();
  });

  canvas.addEventListener("pointermove", (event) => {
    if (!state.drag || event.pointerId !== state.drag.pointerId) return;
    const joint = state.jointMeta.get(state.drag.name);
    if (!joint) return;
    const span = Math.max(0.001, joint.upper - joint.lower);
    const travel = Math.max(280, canvas.clientWidth * 0.62);
    const delta = (event.clientX - state.drag.startX) * (span / travel);
    state.drag.moved ||= Math.abs(event.clientX - state.drag.startX) > 2;
    applyJointValue(state.drag.name, state.drag.startValue + delta, true);
    if (state.selectionBox) state.selectionBox.update();
    event.preventDefault();
  });

  const endDrag = (event) => {
    if (!state.drag || event.pointerId !== state.drag.pointerId) return;
    if (canvas.hasPointerCapture(event.pointerId)) canvas.releasePointerCapture(event.pointerId);
    state.drag = null;
    dom.scene.classList.remove("is-dragging-joint");
    flushPositions();
  };
  canvas.addEventListener("pointerup", endDrag);
  canvas.addEventListener("pointercancel", endDrag);
}

function setMode(mode) {
  if (!["orbit", "joint"].includes(mode)) return;
  state.mode = mode;
  if (controls) controls.enabled = mode === "orbit";
  dom.scene.classList.toggle("is-joint-mode", mode === "joint");
  dom.modeButtons.forEach((button) => {
    const active = button.dataset.mode === mode;
    button.classList.toggle("is-active", active);
    button.setAttribute("aria-pressed", String(active));
  });
}

function setModelQuality(quality) {
  if (!["lite", "standard", "detail"].includes(quality) || quality === state.modelQuality) return;
  state.modelQuality = quality;
  dom.qualityButtons.forEach((button) => {
    const active = button.dataset.quality === quality;
    button.classList.toggle("is-active", active);
    button.setAttribute("aria-pressed", String(active));
  });
  if (threeReady) loadRobot();
}

function setPanelCollapsed(collapsed) {
  dom.panel.classList.toggle("is-collapsed", collapsed);
  dom.app.classList.toggle("panel-collapsed", collapsed);
  dom.panelOpen.classList.toggle("is-hidden", !collapsed);
  window.setTimeout(resizeRenderer, 200);
}

function bindUiEvents() {
  dom.modeButtons.forEach((button) => button.addEventListener("click", () => setMode(button.dataset.mode)));
  dom.qualityButtons.forEach((button) => button.addEventListener("click", () => setModelQuality(button.dataset.quality)));
  dom.fitView.addEventListener("click", fitRobot);
  dom.retryModel.addEventListener("click", () => {
    if (!threeReady) {
      window.location.reload();
      return;
    }
    loadRobot();
  });
  dom.retryApi.addEventListener("click", async () => {
    if (state.postFailed) {
      state.pendingPositions = {};
      state.pendingBaseRevision = null;
      state.postFailed = false;
      updateApiWarning();
    }
    await loadJointMetadata();
    await pollState();
  });
  dom.discardPending.addEventListener("click", async () => {
    state.pendingPositions = {};
    state.pendingBaseRevision = null;
    state.postFailed = false;
    updateApiWarning();
    await pollState();
    showToast("已放弃未提交的关节目标");
  });
  dom.jointSearch.addEventListener("input", filterJoints);
  dom.clearSearch.addEventListener("click", () => {
    dom.jointSearch.value = "";
    dom.jointSearch.focus();
    filterJoints();
  });
  dom.zeroAll.addEventListener("click", () => {
    cancelLegLiftPreview({ message: "联动预览已取消", type: "muted" });
    state.jointMeta.forEach((joint) => applyJointValue(joint.name, clamp(0, joint.lower, joint.upper), false));
    state.pendingPositions = Object.fromEntries([...state.jointMeta].map(([name, joint]) => [name, joint.value]));
    state.pendingBaseRevision = state.revision;
    state.postFailed = false;
    flushPositions();
    showToast("已请求恢复模型零位，不代表安全位");
  });
  dom.exportCsv.addEventListener("click", (event) => {
    if (!state.apiOnline) {
      event.preventDefault();
      showToast("仿真服务未连接，暂时无法导出", true);
      return;
    }
    showToast("正在导出当前关节数据");
  });
  dom.panelClose.addEventListener("click", () => setPanelCollapsed(true));
  dom.panelOpen.addEventListener("click", () => setPanelCollapsed(false));
  window.addEventListener("online", () => {
    loadJointMetadata();
    pollState();
  });
  window.addEventListener("resize", () => {
    if (window.matchMedia("(min-width: 861px)").matches && dom.panel.classList.contains("is-collapsed")) {
      setPanelCollapsed(false);
    }
  });
}

function animate() {
  requestAnimationFrame(animate);
  controls?.update();
  if (state.selectionBox && state.drag) state.selectionBox.update();
  renderer?.render(scene, camera);
}

async function startThree() {
  try {
    if (!threeReady) await initThree();
    loadRobot();
  } catch (error) {
    const detail = navigator.onLine
      ? "Three.js CDN 加载失败，关节控制仍可使用。请检查网络后重试。"
      : "网络已断开，Three.js CDN 不可用；关节控制仍可使用。";
    setModelError(detail);
    console.error("3D initialization failed", error);
  }
}

async function init() {
  renderIcons();
  window.addEventListener("load", renderIcons, { once: true });
  bindUiEvents();
  const apiReady = Promise.all([loadJointMetadata(), pollState()]);
  startThree();
  await apiReady;
  window.setInterval(pollState, STATE_POLL_MS);
}

init().catch((error) => {
  console.error(error);
  setModelError("页面初始化失败，请刷新后重试。");
});
