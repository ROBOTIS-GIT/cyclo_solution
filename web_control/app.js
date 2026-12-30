const commandButtons = [...document.querySelectorAll("button[data-command], button[data-action]")];
const cellButtons = [...document.querySelectorAll("button[data-command='set_cells']")];
const rightTabButtons = [...document.querySelectorAll("button[data-right-tab]")];
const logButtons = [...document.querySelectorAll("[data-log]")];
const flowNodes = [...document.querySelectorAll(".svg-node")];
const auth = document.querySelector("#auth");
const error = document.querySelector("#error");
const output = document.querySelector("#terminal-output");
const followButton = document.querySelector("#follow-log");
const themeButton = document.querySelector("#theme-toggle");
const fullscreenButton = document.querySelector("#fullscreen-toggle");

const labels = {
  off: "꺼짐", starting: "시작 중", running: "실행 중", stopping: "종료 중", failed: "실패",
  pending: "수락 대기", cancelling: "취소 요청 중", unconfirmed: "정지 또는 실행 상태 미확인",
  cancelled: "취소 완료", succeeded: "완료", rejected: "거절",
};

// Maps DemoStatus.stage (and standalone actions) onto the 8-node cyclic diagram.
const STAGE_MAP = {
  PICK_DYNAMIXEL: { idx: 0, id: "01", title: "셀 집기", en: "Pick Dynamixel", arm: "right", armLabel: "오른팔" },
  HANDOVER: { idx: 1, id: "02", title: "셀 넘기기", en: "Cell Handover", arm: "both", armLabel: "오른팔 → 왼팔" },
  APPROACH_CUP: { idx: 2, id: "03", title: "컵에 셀 담기", en: "Approach Cup", arm: "left", armLabel: "왼팔" },
  REFINE_CUP: { idx: 2, id: "03", title: "컵에 셀 담기", en: "Refine & Place Cell", arm: "left", armLabel: "왼팔" },
  PICK_CUP: { idx: 3, id: "04", title: "컵 집기", en: "Pick Cup", arm: "left", armLabel: "왼팔" },
  HANDOVER_CUP: { idx: 4, id: "05", title: "컵 넘기기", en: "Cup Handover", arm: "both", armLabel: "왼팔 → 오른팔" },
  POUR_CUP: { idx: 5, id: "06", title: "바구니에 붓기", en: "Pour into Basket", arm: "right", armLabel: "오른팔" },
  HANDOVER_CUP_BACK: { idx: 6, id: "07", title: "컵 돌려주기", en: "Return Cup", arm: "both", armLabel: "오른팔 → 왼팔" },
  PLACE_CUP: { idx: 7, id: "08", title: "컵 내려놓기", en: "Place Cup", arm: "left", armLabel: "왼팔" },
  INITIALIZE_ROBOT: { idx: -1, id: "INIT", title: "시작 자세", en: "Initialize Robot", arm: "both", armLabel: "양팔 · 헤드" },
  RETURN_INITIAL: { idx: -1, id: "HOME", title: "시작 자세 복귀", en: "Return Initial", arm: "both", armLabel: "양팔 · 헤드" },
};

const ACTION_TO_STAGE = {
  initial: "INITIALIZE_ROBOT", recovery: "INITIALIZE_ROBOT", pick_cell: "PICK_DYNAMIXEL", handover_cell: "HANDOVER",
  approach_cup: "APPROACH_CUP", refine_cup: "REFINE_CUP", pick_cup: "PICK_CUP",
  handover_cup: "HANDOVER_CUP", pour_cup: "POUR_CUP",
  handover_cup_back: "HANDOVER_CUP_BACK", place_cup: "PLACE_CUP",
};

const STEP_LABELS = {
  open_left: "왼손 열기", open_right: "오른손 열기", observe_robot: "초기 자세 이동",
  detect_cell: "셀 인식", plan_pick: "파지 계획", open: "그리퍼 열기",
  approach_cell: "셀 접근", close: "셀 파지", lift: "들어 올리기",
  face_each_other: "전달 위치 이동", open_approach: "접근", receiver_close: "왼손 파지",
  giver_release: "오른손 해제", retreat_together: "양팔 분리",
  find_cup: "컵 찾기", move_to_observe: "컵 상단 이동", find_rim: "컵 보정",
  correct_center: "중심 정렬", release_cell: "셀 놓기",
  pick_open: "왼손 열기", observe_cup: "컵 관측", approach_grasp: "파지 접근",
  grasp_cup: "컵 잡기", lift_cup: "컵 들기",
  cup_ready: "전달 준비", approach_right: "오른손 삽입", close_right: "오른손 잡기",
  release_left: "왼손 해제", withdraw: "손 빼기",
  pour_above: "바구니 상단 이동", pour_tilt: "컵 기울이기", pour_sweep: "바구니에 붓기",
  pour_hold: "유지", pour_shake: "털기", pour_return: "원위치 복귀",
  receiver_open: "왼손 열기", approach_left: "왼손 삽입", close_left: "왼손 잡기",
  release_right: "오른손 해제",
  place_carry: "제자리 이동", place_lower: "컵 내리기", place_open: "그리퍼 열기",
  place_retreat: "안전 후퇴",
};

// Exact per-step arm ownership verified against config/handover.yaml & step_progress.cpp.
const STEP_ARMS = {
  open_left: "left", open_right: "right", observe_robot: "both",
  detect_cell: "right", plan_pick: "right", open: "right",
  approach_cell: "right", close: "right", lift: "right",
  face_each_other: "both", open_approach: "both", receiver_close: "left",
  giver_release: "right", retreat_together: "both",
  find_cup: "left", move_to_observe: "left", find_rim: "left",
  correct_center: "left", release_cell: "left",
  pick_open: "left", observe_cup: "left", approach_grasp: "left",
  grasp_cup: "left", lift_cup: "left",
  cup_ready: "both", approach_right: "right", close_right: "right",
  release_left: "left",
  pour_above: "right", pour_tilt: "right", pour_sweep: "right",
  pour_hold: "right", pour_shake: "right", pour_return: "right",
  receiver_open: "left", approach_left: "left", close_left: "left",
  release_right: "right",
  place_carry: "left", place_lower: "left", place_open: "left",
  place_retreat: "left",
};

function stepArmFor(stepName, stageKey, fallbackArm) {
  if (stepName === "withdraw") {
    if (stageKey === "HANDOVER_CUP") return "left";
    if (stageKey === "HANDOVER_CUP_BACK") return "right";
  }
  return STEP_ARMS[stepName] || fallbackArm || "none";
}

const CAMERA_POLL_MS = { right: 120, left_rgb: 120, left: 400, left_rim: 350, grasp: 400 };
const STREAM_ENDPOINTS = new Set(["right", "left_rgb"]);
const GRASP_TRACK_STEPS = new Set(["plan_pick", "open", "approach_cell", "close"]);
const CAMERA_META = {
  right: {
    side: "right", hand: "right", handLabel: "오른손", sensor: "RGB",
    title: "셀 인식", opPort: "(8767)",
    badgeText: "실시간", accent: "right",
    caption: "바구니 속 셀을 실시간 탐지",
  },
  grasp: {
    side: "grasp", hand: "right", handLabel: "오른손", sensor: "RGB + Depth",
    title: "파지 계획", opPort: "(8766)",
    badgeText: "파지 확정 강조", accent: "grasp",
    caption: "확정된 그리퍼 진입 위치와 각도 표시",
  },
  left: {
    side: "left", hand: "left", handLabel: "왼손", sensor: "Depth",
    title: "컵 위치 인식", opPort: "(8765)",
    badgeText: "왼손 Depth", accent: "left",
    caption: "작업대 위 컵의 3D 위치를 탐색",
  },
  left_rim: {
    side: "left", hand: "left", handLabel: "왼손", sensor: "Depth",
    title: "컵 입구 보정", opPort: "(8765)",
    badgeText: "왼손 Depth", accent: "left",
    caption: "컵 입구 중심을 근접 정밀 보정",
  },
  left_rgb: {
    side: "left", hand: "left", handLabel: "왼손", sensor: "RGB",
    title: "실시간 영상", opPort: "(8765)",
    badgeText: "왼손 라이브", accent: "left",
    caption: "왼손 손목 카메라 실시간 영상",
  },
};
const feeds = [
  { key: "left", image: document.querySelector("#camera-left"), note: "#camera-left-note", url: null, loading: false, timer: null, streamController: null, streamEndpoint: null },
  { key: "right", image: document.querySelector("#camera-right"), note: "#camera-right-note", url: null, loading: false, timer: null, streamController: null, streamEndpoint: null },
  { key: "spotlight", image: document.querySelector("#camera-spotlight"), note: "#camera-spotlight-note", url: null, loading: false, timer: null, streamController: null, streamEndpoint: null },
];

let token = "";
let status = null;
let sending = false;
let pendingButton = null;
let recentButton = null;
let recentButtonTimer = null;
let stopAfterCycleRequested = false;
let schedDraft = {
  enabled: false,
  mode: "interval",
  run_minutes: 50,
  rest_minutes: 10,
  days: [0, 1, 2, 3, 4, 5, 6],
  windows: [{ start: "10:00", end: "12:00" }, { start: "13:00", end: "17:30" }],
  dirty: false,
};
let deskDraft = {
  desk_cm: 72.0,
  tape: "on",
  dirty: false,
};
let schedClock = { phase: "", mode: "", targetMs: null };
let elapsedClock = { active: false, originMs: null };
let jetsonClockAnchor = { epochMs: null, perfMs: null };
let logSource = "events";
let followLogs = true;
let logRequest = 0;
let refreshNumber = 0;
let isFullscreen = false;
let rightTab = "auto"; // Operator mode only: "auto" | "right" (8767) | "grasp" (8766)
let activeStageKey = "";
let activeStepName = "";
let activeArmKey = "none";

function show(id, value) {
  const element = document.querySelector(id);
  if (element && element.textContent !== value) element.textContent = value;
}

function tone(id, text, state = "muted") {
  const element = document.querySelector(id);
  if (!element) return;
  if (element.textContent !== text) element.textContent = text;
  element.dataset.tone = state;
}

function showError(message) {
  show("#error", message);
  error.hidden = !message;
}

function cellCount(count) {
  return count === undefined || count === null ? "—" : count ? count + "개" : "0개 (빌 때까지)";
}

function duration(seconds) {
  const total = Math.max(0, Math.floor(seconds || 0));
  const hours = Math.floor(total / 3600);
  return (hours ? hours + "시간 " : "") + (Math.floor(total / 60) % 60) + "분 " + (total % 60) + "초";
}

// Theme management (Dark default, persisted in localStorage)
function applyTheme(theme) {
  const next = theme === "light" ? "light" : "dark";
  document.documentElement.dataset.theme = next;
  themeButton.textContent = next === "dark" ? "☀ 라이트" : "🌙 다크";
  try {
    localStorage.setItem("aiw_demo_theme", next);
  } catch (_) {}
}

themeButton.addEventListener("click", () => {
  const current = document.documentElement.dataset.theme;
  applyTheme(current === "dark" ? "light" : "dark");
});

try {
  applyTheme(localStorage.getItem("aiw_demo_theme") || "dark");
} catch (_) {
  applyTheme("dark");
}

// Fullscreen Visitor Mode management
function applyFullscreenState(active) {
  isFullscreen = Boolean(active);
  document.body.dataset.fullscreen = String(isFullscreen);
  fullscreenButton.setAttribute("aria-pressed", String(isFullscreen));
  fullscreenButton.textContent = isFullscreen ? "✕ 종료" : "⛶ 전체화면";
  renderCameras();
}

const IS_EPIPHANY = /\bEpiphany\b/i.test(navigator.userAgent || "");

async function toggleFullscreen() {
  if (!isFullscreen) {
    applyFullscreenState(true);
    // WebKitGTK (Epiphany) on Jetson crashes on DOM requestFullscreen(); use in-page exhibition mode.
    if (!IS_EPIPHANY && document.documentElement.requestFullscreen && !document.fullscreenElement) {
      try {
        await document.documentElement.requestFullscreen();
      } catch (_) {
        // Fallback: stay in in-page visitor fullscreen layout.
      }
    }
  } else {
    applyFullscreenState(false);
    if (!IS_EPIPHANY && document.fullscreenElement && document.exitFullscreen) {
      try {
        await document.exitFullscreen();
      } catch (_) {}
    }
  }
}

fullscreenButton.addEventListener("click", toggleFullscreen);
document.addEventListener("fullscreenchange", () => {
  if (!document.fullscreenElement && isFullscreen) {
    applyFullscreenState(false);
  }
});
window.addEventListener("keydown", event => {
  if (event.key === "Escape" && isFullscreen && !document.fullscreenElement) {
    applyFullscreenState(false);
  }
});

function resolveStageInfo(fresh, robot, job) {
  if (fresh && robot.stage && STAGE_MAP[robot.stage]) {
    return { key: robot.stage, ...STAGE_MAP[robot.stage] };
  }
  const jobActive = job && (job.state === "running" || job.state === "pending" || job.state === "cancelling");
  if (jobActive && ACTION_TO_STAGE[job.action]) {
    const key = ACTION_TO_STAGE[job.action];
    return { key, ...STAGE_MAP[key] };
  }
  return null;
}

function renderStepsInto(container, steps, emptyText, stageKey = "", fallbackArm = "none", armLabel = "") {
  if (!container) return;
  container.textContent = "";
  const progressBadge = document.querySelector("#steps-progress");
  const armHint = document.querySelector("#steps-arm-hint");
  if (!Array.isArray(steps) || !steps.length) {
    const span = document.createElement("span");
    span.className = "muted";
    span.textContent = emptyText;
    container.appendChild(span);
    if (progressBadge) progressBadge.hidden = true;
    if (armHint) show("#steps-arm-hint", "");
    return;
  }
  const doneCount = steps.filter(s => s.state === 2).length;
  const activeIdx = steps.findIndex(s => s.state === 1);
  if (progressBadge) {
    progressBadge.hidden = false;
    progressBadge.textContent = `${Math.min(steps.length, doneCount + (activeIdx >= 0 ? 1 : 0))} / ${steps.length}`;
  }
  if (armHint) show("#steps-arm-hint", armLabel ? `${armLabel} 수행 중` : "");

  steps.forEach((step, idx) => {
    const state = step.state ?? 0;
    const arm = stepArmFor(step.name, stageKey, fallbackArm);
    const chip = document.createElement("span");
    chip.className = "step-chip";
    chip.dataset.state = String(state);
    chip.dataset.arm = arm;

    if (state === 2) {
      chip.textContent = "✓ " + (STEP_LABELS[step.name] || step.name);
    } else if (state === 3) {
      chip.textContent = "– " + (STEP_LABELS[step.name] || step.name);
    } else {
      const dots = document.createElement("span");
      dots.className = "step-arm-dots";
      dots.setAttribute("aria-hidden", "true");
      if (arm === "left" || arm === "both") {
        const dl = document.createElement("i");
        dl.className = "step-arm-dot dot-l";
        dots.appendChild(dl);
      }
      if (arm === "right" || arm === "both") {
        const dr = document.createElement("i");
        dr.className = "step-arm-dot dot-r";
        dots.appendChild(dr);
      }
      const labelSpan = document.createElement("span");
      labelSpan.textContent = STEP_LABELS[step.name] || step.name;
      if (dots.childElementCount) chip.append(dots, labelSpan);
      else chip.textContent = (state === 1 ? "● " : "○ ") + labelSpan.textContent;
    }

    container.appendChild(chip);
    if (idx < steps.length - 1) {
      const sep = document.createElement("span");
      sep.className = "step-sep";
      sep.setAttribute("aria-hidden", "true");
      sep.textContent = "›";
      container.appendChild(sep);
    }
  });
}

function renderFlow(fresh, robot, job) {
  const stageInfo = resolveStageInfo(fresh, robot, job);
  const running = Boolean(stageInfo) && (
    (fresh && (robot.task_state === "RUNNING" || robot.task_state === "RECOVERING" || robot.task_state === "CANCELLING")) ||
    (job && (job.state === "running" || job.state === "pending" || job.state === "cancelling"))
  );
  const activeIdx = running && stageInfo ? stageInfo.idx : -1;
  const looping = fresh && robot.loop_cycle > 0;
  const activeCells = looping ? robot.cells_per_cycle : (fresh ? robot.next_cells_per_cycle : undefined);

  // Update 8 cyclic nodes
  for (const node of flowNodes) {
    const idx = Number(node.dataset.node);
    if (activeIdx >= 0 && idx === activeIdx) {
      node.dataset.state = "active";
    } else if (activeIdx > 0 && idx < activeIdx) {
      node.dataset.state = "done";
    } else {
      node.dataset.state = "idle";
    }
  }

  // Update repeat loop & decision diamond
  const inCellLoop = activeIdx >= 0 && activeIdx <= 2;
  document.querySelector("#svg-repeat-path").dataset.active = String(inCellLoop);
  document.querySelector("#svg-repeat-label").dataset.active = String(inCellLoop);
  document.querySelector("#svg-decision").dataset.active = String(activeIdx === 2);
  if (activeCells === undefined || activeCells === null) {
    show("#svg-repeat-label", "셀 담기 반복");
    show("#svg-diamond-top", "바구니가");
    show("#svg-diamond-bot", "비었나요?");
    show("#svg-branch-label", "완료");
  } else if (activeCells === 0) {
    show("#svg-repeat-label", "셀이 남으면 다시 집기");
    show("#svg-diamond-top", "바구니가");
    show("#svg-diamond-bot", "비었나요?");
    show("#svg-branch-label", "비었음");
  } else {
    show("#svg-repeat-label", `셀 ${activeCells}개 담기 반복`);
    show("#svg-diamond-top", `셀 ${activeCells}개`);
    show("#svg-diamond-bot", "완료?");
    show("#svg-branch-label", "완료");
  }

  // Center readout + fullscreen spotlight + active camera glow
  const centerSub = document.querySelector("#svg-center-sub");
  const stageChip = document.querySelector("#stage-chip");
  const fsStepPill = document.querySelector("#fs-step-pill");
  const leftCam = document.querySelector("#cam-card-left");
  const rightCam = document.querySelector("#cam-card-right");

  const steps = fresh ? (robot.steps || []) : [];
  const activeStep = steps.find(s => s.state === 1);
  activeStepName = running && activeStep ? activeStep.name : "";

  if (running && stageInfo) {
    activeStageKey = stageInfo.key;
    activeArmKey = stageInfo.arm;
    const numPrefix = stageInfo.idx >= 0 ? stageInfo.id + " " : "";
    show("#svg-center-title", numPrefix + stageInfo.title);
    show("#svg-center-sub", `${stageInfo.en} · ${stageInfo.armLabel}`);
    centerSub.dataset.arm = stageInfo.arm;

    show("#stage-chip", stageInfo.key);
    stageChip.dataset.active = "true";

    show("#fs-step-pill", stageInfo.idx >= 0 ? `STEP ${stageInfo.id} / 08` : stageInfo.id);
    fsStepPill.dataset.arm = stageInfo.arm;
    show("#fs-arm-pill", stageInfo.armLabel);
    show("#fs-stage-title", stageInfo.title);
    show("#fs-stage-en", stageInfo.en);

    leftCam.dataset.active = String(stageInfo.arm === "left" || stageInfo.arm === "both");
    rightCam.dataset.active = String(stageInfo.arm === "right" || stageInfo.arm === "both");
  } else {
    activeStageKey = "";
    activeStepName = "";
    activeArmKey = "none";
    const faulted = fresh && (robot.task_state === "FAILED" || robot.task_state === "FAULT" || robot.task_state === "WAITING_FOR_OPERATOR");
    const idleTitle = !status ? "연결 확인 불가" : faulted ? (robot.error_code || "확인 필요") : "대기 중";
    const idleSub = !status ? "OFFLINE" : faulted ? robot.task_state : "IDLE";

    show("#svg-center-title", idleTitle);
    show("#svg-center-sub", idleSub);
    centerSub.dataset.arm = faulted ? "bad" : "none";

    show("#stage-chip", idleSub);
    stageChip.dataset.active = "false";

    show("#fs-step-pill", idleSub);
    fsStepPill.dataset.arm = faulted ? "bad" : "none";
    show("#fs-arm-pill", "");
    show("#fs-stage-title", idleTitle);
    show("#fs-stage-en", faulted ? "Operator Check Required" : "Ready for Demo");

    leftCam.dataset.active = "false";
    rightCam.dataset.active = "false";
  }

  renderStepsInto(
    document.querySelector("#steps-list"),
    steps,
    fresh ? "대기 중" : "상태 수신 대기",
    activeStageKey,
    activeArmKey,
    running && stageInfo ? stageInfo.armLabel : "",
  );
}

function render() {
  if (!status || !status.job || status.job.action !== "loop" || status.job.state !== "running") {
    stopAfterCycleRequested = false;
  }
  const activeJobAction = (
    status?.job && (status.job.state === "pending" || status.job.state === "running")
      ? status.job.action : ""
  );
  const isCancelling = status?.job?.state === "cancelling";

  for (const button of commandButtons) {
    const { command, action } = button.dataset;
    const canStop = command === "operator_stop" && status;
    const enabled = action ? status?.actions.includes(action) : status?.enabled.includes(command);
    button.disabled = !canStop && (sending || !enabled);

    let btnState = "";
    if (button === pendingButton) {
      btnState = "sending";
    } else if (action && action === activeJobAction) {
      btnState = "active";
    } else if (command === "cancel" && isCancelling) {
      btnState = "active-danger";
    } else if (command === "operator_stop" && status?.halted) {
      btnState = "active-danger";
    } else if (command === "bringup_up" && status?.bringup_transition === "starting") {
      btnState = "active";
    } else if (command === "bringup_down" && status?.bringup_transition === "stopping") {
      btnState = "active-warn";
    } else if (command === "demo_up" && status?.demo_state === "starting") {
      btnState = "active";
    } else if (command === "demo_down" && status?.demo_state === "stopping") {
      btnState = "active-warn";
    } else if (command === "stop_after_cycle" && stopAfterCycleRequested) {
      btnState = "active-warn";
    } else if (button === recentButton) {
      btnState = "clicked";
    }
    if (btnState) button.dataset.btnState = btnState;
    else delete button.dataset.btnState;
  }

  if (!status) {
    tone("#freshness", "상태 수신 중단", "bad");
    tone("#bringup-status", "상태 확인 불가");
    tone("#demo-status", "상태 확인 불가");
    tone("#fs-live-badge", "OFFLINE", "bad");
    show("#phase", "—");
    show("#last-step", "—");
    show("#controllers", "—");
    for (const id of [
      "#loop-cycle", "#loop-elapsed", "#cells-now", "#cells-next", "#cells-next-kpi",
      "#fs-card-elapsed", "#fs-card-cycle",
    ]) show(id, "—");
    document.querySelector("#fs-header-elapsed").hidden = true;
    document.querySelector("#fs-header-cycle").hidden = true;
    document.querySelector("#cells-next-badge").hidden = true;
    document.querySelector("#cells-next").dataset.pending = "false";
    document.querySelector("#cells-hint").dataset.pending = "false";
    document.querySelector("#halt-banner").hidden = true;
    document.querySelector("#top-reset-stop").hidden = true;
    document.querySelector("#fs-btn-unlock").hidden = true;
    document.querySelector("#fs-btn-start").hidden = false;
    document.querySelector("#fs-btn-initial").hidden = false;
    document.querySelector("#controls-hint").hidden = true;
    document.querySelector("#bringup-error-box").hidden = true;
    show("#bringup-hw", "컨트롤러 0/4 · 카메라 0/2");
    renderProcesses([], false);
    for (const button of cellButtons) {
      button.setAttribute("aria-pressed", "false");
      button.dataset.pending = "false";
    }
    show("#action-status", "현재 작업 확인 불가");
    document.querySelector("#action-detail").hidden = true;
    applyAlertState("offline", "⚠ 관제 서버 연결이 끊겼습니다 — 네트워크 및 서버 상태를 확인하세요");
    renderFlow(false, {}, null);
    renderCameras();
    return;
  }

  const { job, robot, monitor } = status;
  const mock = status.mode === "mock";
  tone("#connection", mock ? "모의 모드" : "실기 연결", mock ? "info" : "good");
  tone("#fs-live-badge", mock ? "MOCK" : "LIVE", mock ? "info" : "good");

  const camCount = Number(Boolean(monitor.cameras?.left)) + Number(Boolean(monitor.cameras?.right));
  show("#bringup-hw", `컨트롤러 ${monitor.controllers.length}/4 · 카메라 ${camCount}/2`);

  const bringupText = status.bringup_ready && status.bringup_external ? "외부 실행 · 준비 완료" :
    status.bringup_error ? "조회 실패" :
    status.bringup_external ? "외부 실행 중" :
    labels[status.bringup_transition] ||
    (status.bringup_up === null ? "서비스 확인 중" :
      status.bringup_ready ? "준비 완료" : status.bringup_up ? "준비 중" : "꺼짐");
  tone("#bringup-status", bringupText,
    status.bringup_ready ? "good" :
    status.bringup_error ? "bad" :
    status.bringup_up || status.bringup_transition || status.bringup_external ? "warn" : "muted");

  const bringupErrorBox = document.querySelector("#bringup-error-box");
  if (status.bringup_error) {
    show("#bringup-error-text", status.bringup_error);
    bringupErrorBox.hidden = false;
  } else {
    bringupErrorBox.hidden = true;
  }

  const demoText = status.demo_attached ? (status.demo_ready ? "기존 세션 연결됨" : "세션 연결 확인 중") :
    status.demo_external ? "잔여/외부 프로세스 있음" :
    status.demo_ready ? "액션 준비 완료" :
    status.demo_state === "running" ? "로봇 상태 확인 중" : labels[status.demo_state];
  tone("#demo-status", demoText, status.demo_error ? "bad" :
    (status.demo_ready || status.demo_attached) ? "good" :
    status.demo_state !== "off" || status.demo_external ? "warn" : "muted");

  renderProcesses(monitor.processes || [], status.demo_external && !status.demo_attached);
  show("#stop-state", status.halted ? "웹 동작 잠금 활성화" : "웹 작업 정지는 액션 취소를 요청합니다.");
  const canResetStop = status.enabled.includes("reset_stop");
  document.querySelector("#halt-banner").hidden = !status.halted;
  document.querySelector("#top-reset-stop").hidden = !status.halted;
  document.querySelector("#fs-btn-unlock").hidden = !status.halted;
  document.querySelector("#fs-btn-start").hidden = Boolean(status.halted);
  document.querySelector("#fs-btn-initial").hidden = Boolean(status.halted);
  show("#halt-banner-text", canResetStop
    ? (robot.error_code === "STOP_UNCONFIRMED"
      ? "로봇 정지 미확인(STOP_UNCONFIRMED) 상태입니다. 로봇 정지를 확인한 뒤 [정지 잠금 해제] 또는 [Full Demo 끄기]를 누르세요."
      : "작업 정지 잠금 중입니다. 로봇이 멈췄는지 확인한 뒤 [정지 잠금 해제]를 누르세요.")
    : "작업 정지 처리 중입니다. 로봇이 완전히 멈추면 잠금 해제 버튼이 활성화됩니다.");

  let hintText = "";
  if (!status.halted && !status.actions.length) {
    if (job && (job.state === "cancelling" || job.state === "pending" || job.state === "running")) {
      hintText = job.state === "cancelling" ? "현재 동작 취소 처리 중입니다..." : "동작 실행 중입니다.";
    } else if (!status.bringup_ready) {
      hintText = "Bringup 준비 완료 후 작업 제어를 사용할 수 있습니다.";
    } else if (!status.demo_ready) {
      hintText = "Full Demo 액션 준비 완료 후 작업 제어를 사용할 수 있습니다.";
    } else if (robot.error_code === "STOP_UNCONFIRMED") {
      hintText = "로봇 정지 미확인(STOP_UNCONFIRMED): 현장 확인 후 Full Demo를 재시작하세요.";
    } else if (robot.task_state === "RUNNING" || robot.task_state === "CANCELLING" || robot.task_state === "RECOVERING") {
      hintText = `로봇 상태(${robot.task_state}) 종료 대기 중입니다.`;
    }
  }
  show("#controls-hint", hintText);
  document.querySelector("#controls-hint").hidden = !hintText;

  const age = monitor.robot_status_age;
  const fresh = robot.robot_state_fresh && (mock || (age !== null && age < 2));
  tone("#freshness", fresh ? (mock ? "모의 상태" : "상태 수신 " + age.toFixed(1) + "초 전") :
    age === null ? "상태 수신 대기" : "상태 확인 필요", fresh ? "good" : "muted");

  const label = job && commandButtons.find(button => button.dataset.action === job.action)?.textContent.replace(/^[▶↻]\s*/, "");
  show("#action-status", job ? [label, labels[job.state]].filter(Boolean).join(" · ") :
    robot.task_state && robot.task_state !== "IDLE" ? robot.task_state : "대기 중");

  const detail = [...new Set([
    job?.detail, job?.error_code, fresh ? robot.detail : "", status.cycle_message,
    status.bringup_error, status.demo_error,
  ].filter(Boolean))].join("\n");
  show("#action-detail", detail);
  document.querySelector("#action-detail").hidden = !detail;

  show("#phase", fresh ? robot.phase || "—" : "—");
  show("#last-step", fresh ? robot.last_completed_step || "—" : "—");
  show("#controllers", monitor.controllers.length ? `${monitor.controllers.length}/4 활성` : "—");

  const looping = fresh && robot.loop_cycle > 0;
  const loopRunning = looping && (robot.task_state === "RUNNING" || robot.task_state === "RECOVERING" || robot.task_state === "CANCELLING");
  if (loopRunning) {
    const newOrigin = performance.now() - (robot.loop_elapsed || 0) * 1000;
    if (!elapsedClock.active || elapsedClock.originMs === null || Math.abs(newOrigin - elapsedClock.originMs) > 1800) {
      elapsedClock.originMs = newOrigin;
    }
    elapsedClock.active = true;
  } else {
    elapsedClock.active = false;
    elapsedClock.originMs = null;
  }
  const cycleText = looping ? robot.loop_cycle + "회차" : "—";
  const elapsedSec = elapsedClock.active
    ? Math.max(0, Math.floor((performance.now() - elapsedClock.originMs) / 1000))
    : (robot.loop_elapsed || 0);
  const elapsedText = looping ? duration(elapsedSec) : "—";
  const cellsNowText = looping ? cellCount(robot.cells_per_cycle) : "—";
  const cellsNextText = fresh ? cellCount(robot.next_cells_per_cycle) : "—";
  const pendingChange = looping && robot.next_cells_per_cycle !== robot.cells_per_cycle;

  show("#loop-cycle", cycleText);
  show("#loop-elapsed", elapsedText);
  show("#cells-now", cellsNowText);
  show("#cells-next", cellsNextText);
  show("#cells-next-kpi", cellsNextText);
  document.querySelector("#cells-next-badge").hidden = !pendingChange;
  document.querySelector("#cells-next").dataset.pending = String(pendingChange);
  document.querySelector("#cells-hint").dataset.pending = String(pendingChange);
  for (const button of cellButtons) {
    const selected = fresh && Number(button.dataset.cells) === robot.next_cells_per_cycle;
    button.setAttribute("aria-pressed", String(selected));
    button.dataset.pending = String(selected && pendingChange);
  }
  show("#cells-hint", pendingChange
    ? `이번 회차(${cellsNowText}) 종료 후 ${cellsNextText} 적용`
    : "시작 전이면 다음 데모부터 · 실행 중이면 다음 회차부터");

  // Fullscreen loop metrics ('이번 회차 3개' excluded in fullscreen; '*회차' applied)
  show("#fs-card-elapsed", elapsedText);
  show("#fs-card-cycle", cycleText);
  const fsHeaderElapsed = document.querySelector("#fs-header-elapsed");
  const fsHeaderCycle = document.querySelector("#fs-header-cycle");
  fsHeaderElapsed.hidden = true;
  fsHeaderCycle.hidden = true;

  // Red Alert State: fault / abnormal stop / operator stop (normal IDLE or acknowledged unlock stays calm)
  const unackedStop = robot.error_code === "STOP_UNCONFIRMED" && !status.stop_unconfirmed_acked;
  const robotFault = fresh && (
    robot.task_state === "FAULT" ||
    robot.task_state === "WAITING_FOR_OPERATOR" ||
    unackedStop ||
    (robot.task_state === "FAILED" && !(status.stop_unconfirmed_acked && robot.error_code === "STOP_UNCONFIRMED"))
  );
  const jobFault = job && (job.state === "failed" || job.state === "unconfirmed");
  if (robotFault || jobFault) {
    const code = robot.error_code || job?.error_code || robot.task_state || "FAULT";
    applyAlertState("fault", `⚠ 데모가 오류로 멈췄습니다 — 관리자 확인이 필요합니다 (${code})`);
    tone("#fs-live-badge", "⚠ 오류 정지", "bad");
  } else if (status.halted) {
    applyAlertState("halted", "■ 작업 정지 상태입니다 — 로봇 정지를 확인한 뒤 잠금을 해제하세요");
    tone("#fs-live-badge", "■ 정지됨", "bad");
  } else {
    applyAlertState("none", "");
  }

  renderFlow(fresh, robot, job);
  syncJetsonClock(status.clock);
  renderFullscreenRestOverlay(status.scheduler, robotFault || jobFault || status.halted);
  renderOpsSettings();
  renderCameras();
}

const WEEKDAYS_KO = ["일", "월", "화", "수", "목", "금", "토"];

function formatJetsonClock(epochMs) {
  // Format in KST (UTC+9) regardless of browser/container timezone.
  const d = new Date(epochMs + 9 * 3600 * 1000);
  const mm = String(d.getUTCMonth() + 1).padStart(2, "0");
  const dd = String(d.getUTCDate()).padStart(2, "0");
  const wd = WEEKDAYS_KO[d.getUTCDay()];
  const hh = String(d.getUTCHours()).padStart(2, "0");
  const mi = String(d.getUTCMinutes()).padStart(2, "0");
  const ss = String(d.getUTCSeconds()).padStart(2, "0");
  return `${mm}/${dd} (${wd}) ${hh}:${mi}:${ss}`;
}

function syncJetsonClock(clock) {
  if (!clock || clock.epoch_ms === null || clock.epoch_ms === undefined) return;
  const nowPerf = performance.now();
  if (jetsonClockAnchor.epochMs === null || jetsonClockAnchor.perfMs === null) {
    jetsonClockAnchor = { epochMs: clock.epoch_ms, perfMs: nowPerf };
  } else {
    const predicted = jetsonClockAnchor.epochMs + (nowPerf - jetsonClockAnchor.perfMs);
    if (Math.abs(clock.epoch_ms - predicted) > 1800) {
      jetsonClockAnchor = { epochMs: clock.epoch_ms, perfMs: nowPerf };
    }
  }
  const curMs = jetsonClockAnchor.epochMs + (nowPerf - jetsonClockAnchor.perfMs);
  show("#jetson-clock", formatJetsonClock(curMs));
}

function formatRestDuration(seconds) {
  const total = Math.max(0, Math.floor(seconds || 0));
  const hours = Math.floor(total / 3600);
  const minutes = Math.floor((total % 3600) / 60);
  const secs = total % 60;
  if (hours > 0) return `${hours}시간 ${String(minutes).padStart(2, "0")}분 ${String(secs).padStart(2, "0")}초`;
  return `${String(minutes).padStart(2, "0")}분 ${String(secs).padStart(2, "0")}초`;
}

function syncSchedClock(sc) {
  if (!sc || !sc.enabled || sc.remaining_sec === null || sc.remaining_sec === undefined) {
    schedClock = { phase: "", mode: "", targetMs: null };
    return null;
  }
  const now = performance.now();
  const newTarget = now + sc.remaining_sec * 1000;
  if (
    schedClock.phase !== sc.phase
    || schedClock.mode !== sc.mode
    || schedClock.targetMs === null
    || Math.abs(newTarget - schedClock.targetMs) > 1800
  ) {
    schedClock = { phase: sc.phase, mode: sc.mode, targetMs: newTarget };
  }
  return Math.max(0, Math.ceil((schedClock.targetMs - now) / 1000));
}

function renderSmoothTimers() {
  if (jetsonClockAnchor.epochMs !== null && jetsonClockAnchor.perfMs !== null) {
    const curMs = jetsonClockAnchor.epochMs + (performance.now() - jetsonClockAnchor.perfMs);
    show("#jetson-clock", formatJetsonClock(curMs));
  }
  if (!status) return;
  if (elapsedClock.active && elapsedClock.originMs !== null) {
    const sec = Math.max(0, Math.floor((performance.now() - elapsedClock.originMs) / 1000));
    const text = duration(sec);
    show("#loop-elapsed", text);
    show("#fs-card-elapsed", text);
    show("#fs-header-elapsed", "⏱ " + text);
  }
  const sc = status.scheduler;
  if (sc && sc.enabled && schedClock.targetMs !== null) {
    const rem = Math.max(0, Math.ceil((schedClock.targetMs - performance.now()) / 1000));
    const remText = formatRestDuration(rem);
    if (sc.phase === "resting" && !sc.next_start_hhmm) {
      show("#fs-rest-countdown", `${remText} 후`);
      tone("#fs-live-badge", `☕ 휴식 · ${remText} 후`, "info");
      show("#sched-live-status", `휴식 중 · ${remText} 후 자동 시작`);
    } else if (sc.phase === "running" && sc.mode === "interval") {
      show("#sched-live-status", `가동 중 · ${remText} 후 회차 마무리`);
    }
  }
}

const SCHED_DAYS_KO = ["월", "화", "수", "목", "금", "토", "일"];

function formatActiveDays(days) {
  if (!Array.isArray(days) || days.length === 0 || days.length === 7) return "매일";
  return days.map(d => SCHED_DAYS_KO[d]).filter(Boolean).join("·");
}

function renderFullscreenRestOverlay(sc, alertActive) {
  const overlay = document.querySelector("#fs-rest-overlay");
  const wrap = document.querySelector(".flow-diagram-wrap");
  if (!overlay || !wrap) return;
  const smoothRem = syncSchedClock(sc);
  const isResting = Boolean(sc && sc.enabled && sc.phase === "resting" && !alertActive);
  const isFinishing = Boolean(sc && sc.enabled && sc.phase === "finishing" && !alertActive);

  overlay.hidden = !isResting;
  wrap.dataset.resting = String(isResting && isFullscreen);

  if (isResting) {
    const remText = smoothRem !== null ? formatRestDuration(smoothRem) : "";
    if (sc.next_start_hhmm) {
      show("#fs-rest-kicker", "다음 시연 시간 안내");
      show("#fs-rest-countdown", `${sc.next_start_hhmm} 다시 시작`);
      show("#fs-rest-headline", "예정된 운영 시간에 시연이 자동으로 시작됩니다");
      const dayLabel = formatActiveDays(sc.days);
      show("#fs-rest-meta", `운영 요일: ${dayLabel}${sc.clock_hhmm ? " · 현재 " + sc.clock_hhmm : ""}`);
      tone("#fs-live-badge", `☕ ${sc.next_start_hhmm} 재시작`, "info");
    } else {
      show("#fs-rest-kicker", "잠시 휴식 중입니다");
      show("#fs-rest-countdown", remText ? `${remText} 후` : "곧 재시작");
      show("#fs-rest-headline", "시연이 자동으로 다시 시작됩니다");
      show("#fs-rest-meta", `${sc.run_minutes}분 가동 / ${sc.rest_minutes}분 휴식`);
      tone("#fs-live-badge", remText ? `☕ 휴식 · ${remText} 후` : "☕ 휴식 중", "info");
    }
    if (isFullscreen) {
      show("#fs-step-pill", "REST");
      show("#fs-arm-pill", "자동 휴식 스케줄");
      show("#fs-stage-title", "잠시 휴식 중");
      show("#fs-stage-en", "Scheduled Break");
    }
  } else if (isFinishing) {
    tone("#fs-live-badge", "⏳ 회차 마무리 후 휴식", "warn");
  }
}

function renderSchedWindows() {
  const list = document.querySelector("#sched-window-list");
  if (!list) return;
  list.textContent = "";
  schedDraft.windows.forEach((win, idx) => {
    const row = document.createElement("div");
    row.className = "ops-window-row";
    const startInp = document.createElement("input");
    startInp.type = "time";
    startInp.value = win.start;
    startInp.addEventListener("change", () => {
      schedDraft.windows[idx].start = startInp.value;
      schedDraft.dirty = true;
    });
    const tilde = document.createElement("span");
    tilde.textContent = "~";
    const endInp = document.createElement("input");
    endInp.type = "time";
    endInp.value = win.end;
    endInp.addEventListener("change", () => {
      schedDraft.windows[idx].end = endInp.value;
      schedDraft.dirty = true;
    });
    const delBtn = document.createElement("button");
    delBtn.type = "button";
    delBtn.className = "window-del-btn";
    delBtn.textContent = "✕";
    delBtn.disabled = schedDraft.windows.length <= 1;
    delBtn.addEventListener("click", () => {
      if (schedDraft.windows.length > 1) {
        schedDraft.windows.splice(idx, 1);
        schedDraft.dirty = true;
        renderSchedWindows();
      }
    });
    row.append(startInp, tilde, endInp, delBtn);
    list.appendChild(row);
  });
}

function updateDeskPreview() {
  const cm = Math.min(85, Math.max(65, Number(deskDraft.desk_cm) || 72.0));
  const delta = +(cm - 72.0).toFixed(1);
  const lift = -0.100 + delta / 100.0;
  show("#desk-delta-pill", `${delta >= 0 ? "+" : ""}${delta.toFixed(1)} cm (기준 72.0)`);
  show("#desk-calc-lift", `${lift.toFixed(3)} m`);
  show("#desk-calc-table", `${(cm / 100.0).toFixed(3)} m`);
  const tapeBtn = document.querySelector("#desk-tape-btn");
  if (tapeBtn) {
    const on = deskDraft.tape === "on";
    tapeBtn.setAttribute("aria-pressed", String(on));
    tapeBtn.textContent = on ? "ON (+2mm)" : "OFF";
  }
  for (const btn of document.querySelectorAll("[data-desk-preset]")) {
    const active = Math.abs(Number(btn.dataset.deskPreset) - cm) < 0.05;
    btn.setAttribute("aria-pressed", String(active));
  }
}

function renderOpsSettings() {
  const sc = status?.scheduler;
  const dk = status?.desk;
  if (sc) {
    if (!schedDraft.dirty) {
      schedDraft.enabled = Boolean(sc.enabled);
      schedDraft.mode = sc.mode || "interval";
      schedDraft.run_minutes = sc.run_minutes ?? 50;
      schedDraft.rest_minutes = sc.rest_minutes ?? 10;
      schedDraft.days = Array.isArray(sc.days) && sc.days.length ? [...sc.days] : [0, 1, 2, 3, 4, 5, 6];
      schedDraft.windows = (sc.windows || []).map(w => ({ ...w }));
      const runInp = document.querySelector("#sched-run-min");
      const restInp = document.querySelector("#sched-rest-min");
      if (runInp && document.activeElement !== runInp) runInp.value = String(schedDraft.run_minutes);
      if (restInp && document.activeElement !== restInp) restInp.value = String(schedDraft.rest_minutes);
      renderSchedWindows();
    }
    const phaseLabel = {
      off: "꺼짐", running: "가동 중", finishing: "회차 마무리",
      resting: "휴식 중", paused_safety: "안전 일시정지", waiting_ready: "준비 대기",
    }[sc.phase] || sc.phase;
    const phaseTone = sc.phase === "running" ? "good"
      : sc.phase === "paused_safety" ? "bad"
      : sc.enabled ? "warn" : "muted";
    tone("#sched-phase-badge", phaseLabel, phaseTone);
    show("#sched-live-status", sc.message || "꺼짐 (수동 제어)");
    const clockNote = document.querySelector("#sched-clock-note");
    if (clockNote) {
      clockNote.textContent = sc.clock_synced
        ? `현재 기준 시각 ${sc.clock_hhmm} (브라우저 시계 동기화됨). 인터넷 없는 Jetson 단독 실행 시 주기 반복을 권장합니다.`
        : `현재 기준 시각 ${sc.clock_hhmm} (Jetson 로컬 시계 — 저장 시 브라우저 시계와 자동 동기화). 오프라인 환경에서는 주기 반복을 권장합니다.`;
    }
  }
  const isEnabled = Boolean(status?.scheduler?.enabled);
  const actionsOff = document.querySelector("#sched-actions-off");
  const actionsOn = document.querySelector("#sched-actions-on");
  if (actionsOff) actionsOff.hidden = isEnabled;
  if (actionsOn) actionsOn.hidden = !isEnabled;
  show("#sched-summary-pill", isEnabled
    ? (schedDraft.mode === "interval" ? `${schedDraft.run_minutes}분 / ${schedDraft.rest_minutes}분` : `시간표 (${schedDraft.windows.length}구간)`)
    : "수동 제어");
  show("#sched-update-btn", schedDraft.dirty ? "변경된 시간 적용" : "시간 변경 적용");
  for (const btn of document.querySelectorAll("[data-sched-day]")) {
    const day = Number(btn.dataset.schedDay);
    btn.setAttribute("aria-pressed", String(schedDraft.days.includes(day)));
  }
  const isInt = schedDraft.mode === "interval";
  document.querySelector("#sched-mode-interval")?.setAttribute("aria-pressed", String(isInt));
  document.querySelector("#sched-mode-windows")?.setAttribute("aria-pressed", String(!isInt));
  const paneInt = document.querySelector("#sched-pane-interval");
  const paneWin = document.querySelector("#sched-pane-windows");
  if (paneInt) paneInt.hidden = !isInt;
  if (paneWin) paneWin.hidden = isInt;
  for (const btn of document.querySelectorAll("[data-sched-preset]")) {
    const [r, rest] = btn.dataset.schedPreset.split(",").map(Number);
    btn.setAttribute("aria-pressed", String(isInt && schedDraft.run_minutes === r && schedDraft.rest_minutes === rest));
  }

  if (dk) {
    if (!deskDraft.dirty && dk.desk_cm !== null && dk.desk_cm !== undefined) {
      deskDraft.desk_cm = dk.desk_cm;
      deskDraft.tape = dk.tape || "on";
      const cmInp = document.querySelector("#desk-cm-input");
      if (cmInp && document.activeElement !== cmInp) cmInp.value = Number(deskDraft.desk_cm).toFixed(1);
    }
    const badgeText = dk.error ? "조회 오류"
      : dk.mixed ? "값 불일치"
      : dk.restart_needed ? `재시작 필요 · ${Number(dk.desk_cm).toFixed(1)} cm`
      : dk.desk_cm != null ? `적용됨 · ${Number(dk.desk_cm).toFixed(1)} cm` : "확인 중";
    const badgeTone = dk.error || dk.mixed ? "bad" : dk.restart_needed ? "warn" : "good";
    tone("#desk-status-badge", badgeText, badgeTone);
    const restartNote = document.querySelector("#desk-restart-note");
    if (restartNote) restartNote.hidden = !(dk.restart_needed || deskDraft.dirty);
    const canEditDesk = Boolean(status?.enabled?.includes("set_desk")) && !sending;
    const saveBtn = document.querySelector("#desk-save-btn");
    const restartBtn = document.querySelector("#desk-save-restart-btn");
    if (saveBtn) saveBtn.disabled = !canEditDesk;
    if (restartBtn) restartBtn.disabled = !canEditDesk;
  }
  updateDeskPreview();
}

function applyAlertState(state, message) {
  document.body.dataset.alert = state || "none";
  const banner = document.querySelector("#alert-banner");
  if (!banner) return;
  const active = Boolean(state && state !== "none" && message);
  banner.hidden = !active;
  if (active) show("#alert-banner-text", message);
}

function renderProcesses(processes, orphaned) {
  const badge = document.querySelector("#process-count");
  const list = document.querySelector("#process-list");
  if (!badge || !list) return;
  show("#process-count", `${processes.length}개`);
  badge.dataset.tone = orphaned ? "warn" : processes.length ? "good" : "muted";
  list.textContent = "";
  if (!processes.length) {
    const li = document.createElement("li");
    li.className = "muted";
    li.textContent = "실행 중인 Full Demo 프로세스 없음";
    list.appendChild(li);
    return;
  }
  for (const proc of processes) {
    const li = document.createElement("li");
    const name = document.createElement("span");
    const pid = document.createElement("span");
    name.textContent = proc.name;
    pid.textContent = `PID ${proc.pid}`;
    pid.className = "muted";
    li.append(name, pid);
    list.appendChild(li);
  }
  if (orphaned) {
    document.querySelector("#process-drawer").open = true;
  }
}

function stopStream(feed) {
  if (feed.streamController) {
    feed.streamController.abort();
    feed.streamController = null;
  }
  feed.streamEndpoint = null;
}

function displayBlob(feed, blob) {
  const nextUrl = URL.createObjectURL(blob);
  const prevUrl = feed.url;
  feed.url = nextUrl;
  feed.image.src = nextUrl;
  feed.image.hidden = false;
  document.querySelector(feed.note).hidden = true;
  if (prevUrl) URL.revokeObjectURL(prevUrl);
}

function findSequence(buf, seq, start = 0) {
  const limit = buf.length - seq.length;
  outer: for (let i = start; i <= limit; i++) {
    for (let j = 0; j < seq.length; j++) {
      if (buf[i + j] !== seq[j]) continue outer;
    }
    return i;
  }
  return -1;
}

const HEADER_END = new Uint8Array([13, 10, 13, 10]); // \r\n\r\n
const ASCII_DECODER = new TextDecoder("ascii");

function streamKeyFor(endpoint) {
  return endpoint === "right" && isFullscreen ? "right:noguide" : endpoint;
}

async function startStream(feed, endpoint) {
  stopStream(feed);
  if (feed.timer !== null) {
    clearTimeout(feed.timer);
    feed.timer = null;
  }
  const streamKey = streamKeyFor(endpoint);
  const controller = new AbortController();
  feed.streamController = controller;
  feed.streamEndpoint = streamKey;
  try {
    const headers = token ? { Authorization: "Bearer " + token } : {};
    const query = endpoint === "right" && isFullscreen ? "?guide=0" : "";
    const response = await fetch("/api/camera/" + endpoint + "/stream" + query, {
      headers,
      signal: controller.signal,
    });
    if (!response.ok || !response.body) {
      throw new Error("stream unavailable");
    }
    const reader = response.body.getReader();
    let buffer = new Uint8Array(0);
    while (!controller.signal.aborted) {
      const { done, value } = await reader.read();
      if (done) break;
      if (!value || !value.length) continue;
      const merged = new Uint8Array(buffer.length + value.length);
      merged.set(buffer, 0);
      merged.set(value, buffer.length);
      buffer = merged;

      let latestFrame = null;
      while (true) {
        const headerIdx = findSequence(buffer, HEADER_END);
        if (headerIdx === -1) {
          if (buffer.length > 65536) buffer = buffer.slice(-1024);
          break;
        }
        const headerText = ASCII_DECODER.decode(buffer.subarray(0, headerIdx));
        const match = /content-length:\s*(\d+)/i.exec(headerText);
        if (!match) {
          buffer = buffer.subarray(headerIdx + 4);
          continue;
        }
        const length = Number(match[1]);
        const bodyStart = headerIdx + 4;
        const bodyEnd = bodyStart + length;
        if (buffer.length < bodyEnd) break;
        latestFrame = buffer.slice(bodyStart, bodyEnd);
        buffer = buffer.subarray(bodyEnd);
      }
      if (latestFrame && !controller.signal.aborted && wantsFrame(feed, endpoint)) {
        if (feed.key === "right") updateRightHeader(endpoint, false);
        displayBlob(feed, new Blob([latestFrame], { type: "image/jpeg" }));
      }
    }
  } catch (exception) {
    if (controller.signal.aborted) return;
  } finally {
    if (feed.streamController === controller) {
      feed.streamController = null;
      feed.streamEndpoint = null;
    }
  }
  // Fallback to single-frame poll and retry streaming once available.
  if (wantsFrame(feed, endpoint) && feed.streamEndpoint === null) {
    scheduleFeed(feed, 250);
  }
}

function clearFrame(feed, note) {
  stopStream(feed);
  if (feed.url) URL.revokeObjectURL(feed.url);
  feed.url = null;
  feed.image.removeAttribute("src");
  feed.image.hidden = true;
  show(feed.note, note);
  document.querySelector(feed.note).hidden = false;
}

function isObservingCellNow() {
  return activeStageKey === "PICK_DYNAMIXEL" && activeStepName === "detect_cell";
}

function isTrackingGraspNow() {
  return activeStageKey === "PICK_DYNAMIXEL" && GRASP_TRACK_STEPS.has(activeStepName);
}

function resolveLeftVision() {
  if (activeStageKey === "PLACE_CUP") return "left_rgb";
  const useRim =
    (activeStageKey === "REFINE_CUP" && (!activeStepName || activeStepName === "find_rim" || activeStepName === "correct_center")) ||
    (activeStageKey === "PICK_CUP" && activeStepName === "observe_cup");
  return useRim ? "left_rim" : "left";
}

// Plan A Fullscreen Top Spotlight: Left Depth ONLY during 03 (Cup Approach/Refine) and 04 (Pick Cup).
// 01 (Pick Dynamixel) projects 3D AR Grasp directly on live right RGB; 08 (Place Cup) shows left RGB alone.
function resolveSpotlightEndpoint() {
  if (!isFullscreen || !activeStageKey) return null;
  if (activeStageKey === "APPROACH_CUP") {
    if (activeStepName === "find_rim" || activeStepName === "correct_center" || activeStepName === "release_cell") {
      return "left_rim";
    }
    return "left";
  }
  if (activeStageKey === "REFINE_CUP") {
    if (activeStepName === "find_cup" || activeStepName === "move_to_observe") return "left";
    return "left_rim";
  }
  if (activeStageKey === "PICK_CUP") {
    return "left_rim";
  }
  return null;
}

// Plan A Main Live Feed: switches automatically between Right RGB (+ live AR) and Left RGB in Fullscreen.
function resolveRightVision() {
  if (isFullscreen) {
    if (activeStageKey === "APPROACH_CUP" || activeStageKey === "REFINE_CUP"
        || activeStageKey === "PICK_CUP" || activeStageKey === "PLACE_CUP") {
      return { endpoint: "left_rgb", highlight: false };
    }
    if (activeStageKey === "HANDOVER") {
      const leftLead = activeStepName === "receiver_close"
        || activeStepName === "giver_release"
        || activeStepName === "retreat_together";
      return { endpoint: leftLead ? "left_rgb" : "right", highlight: false };
    }
    if (activeStageKey === "HANDOVER_CUP") {
      return { endpoint: activeStepName === "cup_ready" ? "left_rgb" : "right", highlight: false };
    }
    if (activeStageKey === "HANDOVER_CUP_BACK") {
      return { endpoint: "left_rgb", highlight: false };
    }
    return { endpoint: "right", highlight: false };
  }
  if (rightTab === "grasp") return { endpoint: "grasp", highlight: true };
  if (rightTab === "right") return { endpoint: "right", highlight: false };
  return { endpoint: "right", highlight: false };
}

function updateLeftHeader(endpoint) {
  const meta = CAMERA_META[endpoint] || CAMERA_META.left;
  show("#left-cam-label", meta.title);
  const sensorEl = document.querySelector("#cam-card-left .sensor-pill");
  if (sensorEl) sensorEl.textContent = meta.sensor;
}

function updateSpotlightHeader(endpoint) {
  const wing = document.querySelector("#wing-right");
  const card = document.querySelector("#cam-card-spotlight");
  if (!card || !wing) return;
  if (!endpoint) {
    card.hidden = true;
    wing.dataset.spotlight = "false";
    return;
  }
  const meta = CAMERA_META[endpoint] || CAMERA_META.grasp;
  card.hidden = false;
  wing.dataset.spotlight = "true";
  card.dataset.side = meta.side;
  card.dataset.highlight = "true";
  const handPill = document.querySelector("#spotlight-hand-pill");
  if (handPill) {
    handPill.dataset.hand = meta.hand;
    handPill.textContent = `● ${meta.handLabel}`;
  }
  show("#spotlight-sensor-pill", meta.sensor);
  show("#spotlight-cam-label", meta.title);
  const badge = document.querySelector("#spotlight-badge");
  if (badge) {
    badge.dataset.accent = meta.accent;
    badge.textContent = `★ ${meta.badgeText}`;
  }
  const captionBox = document.querySelector("#spotlight-caption");
  if (captionBox) {
    captionBox.dataset.accent = meta.accent;
    show("#spotlight-caption-head", `${meta.handLabel} ${meta.sensor}`);
    show("#spotlight-caption-text", meta.caption);
  }
}

function updateRightHeader(endpoint, highlight = false) {
  const meta = CAMERA_META[endpoint] || CAMERA_META.right;
  const card = document.querySelector("#cam-card-right");
  const handPill = document.querySelector("#right-hand-pill");
  const highlightBadge = document.querySelector("#right-cam-highlight");
  const observing = endpoint === "right" && isObservingCellNow();
  const trackingAr = endpoint === "right" && isTrackingGraspNow();

  card.dataset.side = meta.side;
  card.dataset.highlight = String(Boolean(highlight || trackingAr));
  if (handPill) {
    handPill.dataset.hand = meta.hand;
    handPill.textContent = `● ${meta.handLabel}`;
  }
  show("#right-sensor-pill", trackingAr ? "RGB + AR" : meta.sensor);
  const titleText = endpoint === "right"
    ? (trackingAr ? "파지 목표 추적" : observing ? "셀 탐지 중" : (isFullscreen ? "실시간 영상" : meta.title))
    : meta.title;
  show("#right-cam-title-inline", titleText);
  show("#right-cam-port", meta.opPort);
  if (highlightBadge) {
    if (trackingAr) {
      highlightBadge.hidden = false;
      highlightBadge.dataset.accent = "ar";
      highlightBadge.textContent = "◎ AR 파지 추적 중";
    } else if (observing && isFullscreen) {
      highlightBadge.hidden = false;
      highlightBadge.dataset.accent = "grasp";
      highlightBadge.textContent = "● 탐지 박스 ON";
    } else if (endpoint === "left_rgb" && isFullscreen) {
      highlightBadge.hidden = false;
      highlightBadge.dataset.accent = "left";
      highlightBadge.textContent = "● 왼손 라이브";
    } else if (highlight) {
      highlightBadge.hidden = false;
      highlightBadge.dataset.accent = meta.accent;
      highlightBadge.textContent = `★ ${meta.badgeText}`;
    } else {
      highlightBadge.hidden = true;
    }
  }
}

function endpointForFeed(feed) {
  if (feed.key === "left") return isFullscreen ? null : resolveLeftVision();
  if (feed.key === "spotlight") return resolveSpotlightEndpoint();
  return resolveRightVision().endpoint;
}

function wantsFrame(feed, endpoint) {
  if (!endpoint) return false;
  return status?.mode === "live" && status.demo_state === "running" && status.monitor.cameras[endpoint];
}

function scheduleFeed(feed, delay) {
  if (feed.timer !== null) clearTimeout(feed.timer);
  feed.timer = setTimeout(() => {
    feed.timer = null;
    pollFeed(feed);
  }, delay);
}

function renderCameras() {
  for (const feed of feeds) {
    const endpoint = endpointForFeed(feed);
    if (feed.key === "spotlight") updateSpotlightHeader(endpoint);
    if (!endpoint) {
      stopStream(feed);
      if (feed.timer !== null) {
        clearTimeout(feed.timer);
        feed.timer = null;
      }
      continue;
    }
    const highlight = feed.key === "right" ? resolveRightVision().highlight : feed.key === "spotlight";
    if (feed.key === "right") updateRightHeader(endpoint, highlight);
    else if (feed.key === "left") updateLeftHeader(endpoint);

    const receiving = status?.monitor.cameras[endpoint];
    tone("#feed-" + feed.key, status?.mode === "mock" ? "모의 모드" :
      receiving ? "수신 중" : "수신 대기", receiving ? "good" : "muted");
    if (!wantsFrame(feed, endpoint)) {
      const meta = CAMERA_META[endpoint] || CAMERA_META.right;
      const mockNote = `실기 모드에서 ${meta.handLabel} ${meta.sensor} · ${meta.title} 표시`;
      clearFrame(feed, status?.mode === "mock" ? mockNote : "영상 대기 중");
    } else if (STREAM_ENDPOINTS.has(endpoint)) {
      if (feed.streamEndpoint !== streamKeyFor(endpoint)) {
        startStream(feed, endpoint);
      }
    } else {
      stopStream(feed);
      if (!feed.loading && feed.timer === null) {
        scheduleFeed(feed, 0);
      }
    }
  }
}

async function pollFeed(feed) {
  const endpoint = endpointForFeed(feed);
  if (!endpoint) return;
  const highlight = feed.key === "right" ? resolveRightVision().highlight : feed.key === "spotlight";
  if (!wantsFrame(feed, endpoint)) {
    scheduleFeed(feed, 500);
    return;
  }
  if (STREAM_ENDPOINTS.has(endpoint)) {
    if (feed.streamEndpoint !== streamKeyFor(endpoint)) {
      await updateFrame(feed, endpoint, highlight);
      if (wantsFrame(feed, endpoint) && feed.streamEndpoint !== streamKeyFor(endpoint)) {
        startStream(feed, endpoint);
      }
    }
    return;
  }
  const shown = await updateFrame(feed, endpoint, highlight);
  const nextEndpoint = shown || endpointForFeed(feed);
  if (nextEndpoint) scheduleFeed(feed, CAMERA_POLL_MS[nextEndpoint] ?? 350);
}

async function updateFrame(feed, endpoint, highlight = false) {
  feed.loading = true;
  let shown = endpoint;
  let shownHighlight = highlight;
  try {
    let frame;
    try {
      frame = await request("/api/camera/" + endpoint, null, true);
    } catch (firstError) {
      // In operator auto mode, fall back smoothly to live right RGB if grasp snapshot isn't ready yet.
      const isOperatorAutoRight = feed.key === "right" && !isFullscreen && rightTab === "auto" && endpoint !== "right";
      if (isOperatorAutoRight) {
        shown = "right";
        shownHighlight = false;
        frame = await request("/api/camera/right", null, true);
      } else {
        throw firstError;
      }
    }
    if (!wantsFrame(feed, shown)) return shown;
    if (feed.key === "right") updateRightHeader(shown, shownHighlight);
    else if (feed.key === "left") updateLeftHeader(shown);
    else if (feed.key === "spotlight") updateSpotlightHeader(shown);
    displayBlob(feed, frame);
    return shown;
  } catch (exception) {
    clearFrame(feed, exception.message);
    return shown;
  } finally {
    feed.loading = false;
  }
}

async function request(path, payload, binary = false) {
  const headers = token ? { Authorization: "Bearer " + token } : {};
  const options = { headers, signal: AbortSignal.timeout(4500) };
  if (payload) {
    headers["Content-Type"] = "application/json";
    options.method = "POST";
    options.body = JSON.stringify(payload);
  }
  const response = await fetch(path, options);
  if (response.ok && binary) return response.blob();
  const data = await response.json();
  if (response.status === 401) auth.hidden = false;
  if (!response.ok) throw new Error(data.error || "서버 요청 실패");
  return data;
}

async function refresh() {
  const number = ++refreshNumber;
  try {
    const latest = await request("/api/status");
    if (number !== refreshNumber) return;
    if (!latest.monitor) throw new Error("관제 서버를 다시 실행하세요.");
    status = latest;
    auth.hidden = true;
  } catch (exception) {
    if (number !== refreshNumber) return;
    status = null;
    tone("#connection", exception.message, "bad");
  }
  render();
}

auth.addEventListener("submit", async event => {
  event.preventDefault();
  const input = document.querySelector("#token");
  token = input.value;
  input.value = "";
  await refresh();
  await refreshLogs();
});

function markRecentButton(button) {
  recentButton = button;
  if (recentButtonTimer !== null) clearTimeout(recentButtonTimer);
  recentButtonTimer = setTimeout(() => {
    recentButton = null;
    recentButtonTimer = null;
    render();
  }, 1800);
}

async function send(button) {
  const { command, action, cells } = button.dataset;
  if (status?.mode === "live" && command === "bringup_up" &&
      !confirm("작업 공간이 비어 있고 물리 비상 정지 장치에 접근할 수 있습니까? Bringup 중 로봇이 움직일 수 있습니다.")) return;
  const isStop = command === "operator_stop";
  pendingButton = button;
  if (!isStop) sending = true;
  showError("");
  render();
  try {
    const payload = { command: command || "action", action };
    if (cells !== undefined) payload.cells = Number(cells);
    await request("/api/command", payload);
    if (command === "stop_after_cycle") stopAfterCycleRequested = true;
    markRecentButton(button);
  } catch (exception) {
    showError("요청 오류 · " + exception.message);
  } finally {
    if (pendingButton === button) pendingButton = null;
    if (!isStop) sending = false;
    await refresh();
    await refreshLogs();
  }
}

async function refreshLogs() {
  if (!status) return;
  const number = ++logRequest;
  let text;
  try {
    const data = await request("/api/logs/" + logSource);
    text = data.text || "표시할 로그가 없습니다.";
  } catch (exception) {
    text = exception.message;
  }
  if (number !== logRequest || text === output.textContent) return;
  const lastScroll = output.scrollTop;
  output.textContent = text;
  output.scrollTop = followLogs ? output.scrollHeight : lastScroll;
}

for (const button of commandButtons) {
  button.addEventListener("click", () => send(button));
}

async function sendOpsCommand(button, payload, onDone) {
  pendingButton = button;
  showError("");
  render();
  try {
    await request("/api/command", payload);
    if (onDone) onDone();
    markRecentButton(button);
  } catch (exception) {
    showError("요청 오류 · " + exception.message);
  } finally {
    if (pendingButton === button) pendingButton = null;
    await refresh();
    await refreshLogs();
  }
}

function submitScheduler(button, enabled) {
  schedDraft.enabled = enabled;
  if (!enabled && status?.job?.action === "loop" && status?.job?.state === "running") {
    stopAfterCycleRequested = true;
  }
  sendOpsCommand(button, {
    command: "configure_scheduler",
    enabled,
    mode: schedDraft.mode,
    run_minutes: schedDraft.run_minutes,
    rest_minutes: schedDraft.rest_minutes,
    days: schedDraft.days,
    windows: schedDraft.windows,
    client_epoch_ms: Date.now(),
  }, () => { schedDraft.dirty = false; });
}

for (const dayBtn of document.querySelectorAll("[data-sched-day]")) {
  dayBtn.addEventListener("click", () => {
    const day = Number(dayBtn.dataset.schedDay);
    const has = schedDraft.days.includes(day);
    if (has && schedDraft.days.length <= 1) return; // keep at least 1 day selected
    schedDraft.days = has
      ? schedDraft.days.filter(d => d !== day)
      : [...schedDraft.days, day].sort((a, b) => a - b);
    schedDraft.dirty = true;
    renderOpsSettings();
  });
}

for (const tab of document.querySelectorAll("[data-sched-mode]")) {
  tab.addEventListener("click", () => {
    schedDraft.mode = tab.dataset.schedMode;
    schedDraft.dirty = true;
    renderOpsSettings();
  });
}
document.querySelector("#sched-run-min")?.addEventListener("input", e => {
  schedDraft.run_minutes = Math.max(1, Number(e.target.value) || 1);
  schedDraft.dirty = true;
  renderOpsSettings();
});
document.querySelector("#sched-rest-min")?.addEventListener("input", e => {
  schedDraft.rest_minutes = Math.max(1, Number(e.target.value) || 1);
  schedDraft.dirty = true;
  renderOpsSettings();
});
for (const preset of document.querySelectorAll("[data-sched-preset]")) {
  preset.addEventListener("click", () => {
    const [r, rest] = preset.dataset.schedPreset.split(",").map(Number);
    schedDraft.mode = "interval";
    schedDraft.run_minutes = r;
    schedDraft.rest_minutes = rest;
    schedDraft.dirty = true;
    const runInp = document.querySelector("#sched-run-min");
    const restInp = document.querySelector("#sched-rest-min");
    if (runInp) runInp.value = String(r);
    if (restInp) restInp.value = String(rest);
    renderOpsSettings();
  });
}
document.querySelector("#sched-add-window")?.addEventListener("click", () => {
  if (schedDraft.windows.length < 8) {
    schedDraft.windows.push({ start: "14:00", end: "16:00" });
    schedDraft.dirty = true;
    renderSchedWindows();
  }
});
document.querySelector("#sched-start-btn")?.addEventListener("click", e => {
  submitScheduler(e.currentTarget, true);
});
document.querySelector("#sched-update-btn")?.addEventListener("click", e => {
  submitScheduler(e.currentTarget, true);
});
document.querySelector("#sched-stop-btn")?.addEventListener("click", e => {
  submitScheduler(e.currentTarget, false);
});

for (const preset of document.querySelectorAll("[data-desk-preset]")) {
  preset.addEventListener("click", () => {
    deskDraft.desk_cm = Number(preset.dataset.deskPreset);
    deskDraft.dirty = true;
    const cmInp = document.querySelector("#desk-cm-input");
    if (cmInp) cmInp.value = deskDraft.desk_cm.toFixed(1);
    renderOpsSettings();
  });
}
document.querySelector("#desk-minus-btn")?.addEventListener("click", () => {
  deskDraft.desk_cm = Math.max(65.0, +(Number(deskDraft.desk_cm) - 0.5).toFixed(1));
  deskDraft.dirty = true;
  const cmInp = document.querySelector("#desk-cm-input");
  if (cmInp) cmInp.value = deskDraft.desk_cm.toFixed(1);
  renderOpsSettings();
});
document.querySelector("#desk-plus-btn")?.addEventListener("click", () => {
  deskDraft.desk_cm = Math.min(85.0, +(Number(deskDraft.desk_cm) + 0.5).toFixed(1));
  deskDraft.dirty = true;
  const cmInp = document.querySelector("#desk-cm-input");
  if (cmInp) cmInp.value = deskDraft.desk_cm.toFixed(1);
  renderOpsSettings();
});
document.querySelector("#desk-cm-input")?.addEventListener("input", e => {
  const val = Number(e.target.value);
  if (!Number.isNaN(val)) {
    deskDraft.desk_cm = Math.min(85.0, Math.max(65.0, val));
    deskDraft.dirty = true;
    renderOpsSettings();
  }
});
document.querySelector("#desk-tape-btn")?.addEventListener("click", () => {
  deskDraft.tape = deskDraft.tape === "on" ? "off" : "on";
  deskDraft.dirty = true;
  renderOpsSettings();
});
document.querySelector("#desk-save-btn")?.addEventListener("click", e => {
  sendOpsCommand(e.currentTarget, {
    command: "set_desk",
    desk_cm: Number(deskDraft.desk_cm),
    tape: deskDraft.tape,
    restart_demo: false,
  }, () => { deskDraft.dirty = false; });
});
document.querySelector("#desk-save-restart-btn")?.addEventListener("click", e => {
  sendOpsCommand(e.currentTarget, {
    command: "set_desk",
    desk_cm: Number(deskDraft.desk_cm),
    tape: deskDraft.tape,
    restart_demo: true,
  }, () => { deskDraft.dirty = false; });
});
for (const button of rightTabButtons) {
  button.addEventListener("click", () => {
    rightTab = button.dataset.rightTab;
    for (const tab of rightTabButtons) tab.setAttribute("aria-pressed", String(tab === button));
    renderCameras();
    const rightFeed = feeds.find(feed => feed.key === "right");
    if (rightFeed && !rightFeed.loading && rightFeed.streamEndpoint === null) {
      scheduleFeed(rightFeed, 0);
    }
  });
}
for (const button of logButtons) {
  button.addEventListener("click", () => {
    logSource = button.dataset.log;
    for (const tab of logButtons) tab.setAttribute("aria-pressed", String(tab === button));
    output.textContent = "로그 수신 대기 중";
    refreshLogs();
  });
}
followButton.addEventListener("click", () => {
  followLogs = !followLogs;
  followButton.setAttribute("aria-pressed", String(followLogs));
  followButton.textContent = followLogs ? "자동 스크롤 켜짐" : "자동 스크롤 꺼짐";
  if (followLogs) output.scrollTop = output.scrollHeight;
});

async function poll() {
  await refresh();
  setTimeout(poll, 650);
}

setInterval(renderSmoothTimers, 200);

async function pollLogs() {
  await refreshLogs();
  setTimeout(pollLogs, 2000);
}

poll();
pollLogs();
for (const feed of feeds) scheduleFeed(feed, 150);
