const commandButtons = [...document.querySelectorAll("button[data-command], button[data-action]")];
const logButtons = [...document.querySelectorAll("[data-log]")];
const auth = document.querySelector("#auth");
const error = document.querySelector("#error");
const output = document.querySelector("#terminal-output");
const followButton = document.querySelector("#follow-log");
const labels = {
  off: "꺼짐", starting: "시작 중", running: "실행 중", stopping: "종료 중", failed: "실패",
  pending: "수락 대기", cancelling: "취소 요청 중", unconfirmed: "정지 또는 실행 상태 미확인",
  cancelled: "취소 완료", succeeded: "완료", rejected: "거절",
};
const feeds = ["left", "right"].map(side => ({
  side, image: document.querySelector("#camera-" + side),
  note: "#camera-" + side + "-note", url: null, loading: false,
}));
let token = "";
let status = null;
let sending = false;
let logSource = "events";
let followLogs = true;
let logRequest = 0;
let refreshNumber = 0;

function show(id, value) {
  const element = document.querySelector(id);
  if (element.textContent !== value) element.textContent = value;
}

function tone(id, text, state = "muted") {
  show(id, text);
  document.querySelector(id).dataset.tone = state;
}

function showError(message) {
  show("#error", message);
  error.hidden = !message;
}

function cellCount(count) {
  return count === undefined ? "—" : count ? count + "개" : "빌 때까지";
}

function duration(seconds) {
  const total = Math.floor(seconds), hours = Math.floor(total / 3600);
  return (hours ? hours + "시간 " : "") + Math.floor(total / 60) % 60 + "분 " + total % 60 + "초";
}

function render() {
  for (const button of commandButtons) {
    const { command, action } = button.dataset;
    const canStop = command === "operator_stop" && status;
    const enabled = action ? status?.actions.includes(action) : status?.enabled.includes(command);
    button.disabled = !canStop && (sending || !enabled);
  }
  if (!status) {
    tone("#freshness", "상태 수신 중단", "bad");
    tone("#bringup-status", "상태 확인 불가");
    tone("#demo-status", "상태 확인 불가");
    show("#phase", "—");
    show("#last-step", "—");
    show("#controllers", "—");
    for (const id of ["#loop-cycle", "#loop-elapsed", "#cells-now", "#cells-next"]) show(id, "—");
    show("#action-status", "현재 작업 확인 불가");
    document.querySelector("#action-detail").hidden = true;
    renderCameras();
    return;
  }

  const { job, robot, monitor } = status;
  const mock = status.mode === "mock";
  tone("#connection", mock ? "모의 모드" : "실기 연결", mock ? "info" : "good");
  const bringupText = status.bringup_error ? "조회 실패" :
    status.bringup_external ? "외부 실행 중" :
    labels[status.bringup_transition] ||
    (status.bringup_up === null ? "서비스 확인 중" :
      status.bringup_ready ? "준비 완료" : status.bringup_up ? "준비 중" : "꺼짐");
  tone("#bringup-status", bringupText, status.bringup_error ? "bad" : status.bringup_ready ? "good" :
    status.bringup_up || status.bringup_transition || status.bringup_external ? "warn" : "muted");
  const demoText = status.demo_external ? "외부 실행 중" : status.demo_ready ? "액션 준비 완료" :
    status.demo_state === "running" ? "로봇 상태 확인 중" : labels[status.demo_state];
  tone("#demo-status", demoText, status.demo_error ? "bad" : status.demo_ready ? "good" :
    status.demo_state !== "off" || status.demo_external ? "warn" : "muted");
  show("#stop-state", status.halted ? "웹 동작 잠금 활성화" : "웹 작업 정지는 액션 취소를 요청합니다.");

  const age = monitor.robot_status_age;
  const fresh = robot.robot_state_fresh && (mock || (age !== null && age < 2));
  tone("#freshness", fresh ? (mock ? "모의 상태" : "상태 수신 " + age.toFixed(1) + "초 전") :
    age === null ? "상태 수신 대기" : "상태 확인 필요", fresh ? "good" : "muted");
  const label = job && commandButtons.find(button => button.dataset.action === job.action)?.textContent.replace(/^▶\s*/, "");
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
  show("#controllers", monitor.controllers.length ? monitor.controllers.join(", ") : "—");
  const looping = fresh && robot.loop_cycle > 0;
  show("#loop-cycle", looping ? robot.loop_cycle + "회째" : "—");
  show("#loop-elapsed", looping ? duration(robot.loop_elapsed) : "—");
  show("#cells-now", looping ? cellCount(robot.cells_per_cycle) : "—");
  show("#cells-next", fresh ? cellCount(robot.next_cells_per_cycle) : "—");
  renderCameras();
}

function clearFrame(feed, note) {
  if (feed.url) URL.revokeObjectURL(feed.url);
  feed.url = null;
  feed.image.removeAttribute("src");
  feed.image.hidden = true;
  show(feed.note, note);
  document.querySelector(feed.note).hidden = false;
}

function wantsFrame(feed) {
  return status?.mode === "live" && status.demo_state === "running" && status.monitor.cameras[feed.side];
}

function renderCameras() {
  for (const feed of feeds) {
    const receiving = status?.monitor.cameras[feed.side];
    tone("#feed-" + feed.side, status?.mode === "mock" ? "모의 모드" :
      receiving ? "수신 중" : "수신 대기", receiving ? "good" : "muted");
    if (!wantsFrame(feed)) {
      clearFrame(feed, status?.mode === "mock" ? "실기 모드에서 실제 영상 표시" : "영상 대기 중");
    } else if (!feed.loading) {
      updateFrame(feed);
    }
  }
}

async function updateFrame(feed) {
  feed.loading = true;
  try {
    const frame = await request("/api/camera/" + feed.side, null, true);
    if (!wantsFrame(feed)) return;
    if (feed.url) URL.revokeObjectURL(feed.url);
    feed.url = URL.createObjectURL(frame);
    feed.image.src = feed.url;
    feed.image.hidden = false;
    document.querySelector(feed.note).hidden = true;
  } catch (exception) {
    clearFrame(feed, exception.message);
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

async function send(button) {
  const { command, action } = button.dataset;
  if (status?.mode === "live" && command === "bringup_up" &&
      !confirm("작업 공간이 비어 있고 물리 비상 정지 장치에 접근할 수 있습니까? Bringup 중 로봇이 움직일 수 있습니다.")) return;
  const isStop = command === "operator_stop";
  if (!isStop) sending = true;
  showError("");
  render();
  try {
    await request("/api/command", { command: command || "action", action });
  } catch (exception) {
    showError("요청 오류 · " + exception.message);
  } finally {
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

async function pollLogs() {
  await refreshLogs();
  setTimeout(pollLogs, 2000);
}

poll();
pollLogs();
