"""Control state for the web panel. Live ROS imports are isolated from mock mode."""

import http.client
import json
import os
import re
import signal
import subprocess
import sys
import tempfile
import threading
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from pathlib import Path

ACTIONS = {
    "initial": "1", "recovery": "b", "pick_cell": "2", "handover_cell": "3", "approach_cup": "4",
    "refine_cup": "5", "pick_cup": "6", "handover_cup": "7", "pour_cup": "8",
    "handover_cup_back": "9", "place_cup": "0", "start": "d", "loop": "l", "resume": "r",
}
ACTION_NAMES = {
    "demo": "/run_demo", "handover": "/handover", "approach": "/approach_cup",
    "refine": "/refine_cup", "pick": "/pick_cup", "handover_cup": "/handover_cup",
    "pour_cup": "/pour_cup", "handover_cup_back": "/handover_cup_back",
    "place_cup": "/place_cup",
}
DEPTH_TOPICS = (
    "/camera_left/camera_left/depth/image_rect_raw",
    "/camera_right/camera_right/aligned_depth_to_color/image_raw",
)
CONTROLLERS = {"arm_l_controller", "arm_r_controller", "head_controller", "lift_controller"}
DEMO_PID_FILE = Path("/tmp/aiw_demo_web_full_demo.json")
DEMO_PROCESS_PATTERNS = (
    ("full_demo.launch.py", "full_demo.launch.py"),
    ("demo_manager_node", "demo_manager_node"),
    ("move_group", "move_group"),
    ("wrist_cup_init.py", "wrist_cup_init"),
    ("wrist_basket_init.py", "wrist_basket_init"),
    ("wrist_table_init.py", "wrist_table_init"),
    ("wrist_perception.py", "wrist_perception"),
    ("wrist_cup_check.py", "wrist_cup_check"),
    ("perception_viewer.py", "perception_viewer"),
    ("demo_run_logger.py", "demo_run_logger"),
    ("pick_action_server", "pick_action_server"),
    ("grasp_planner", "grasp_planner"),
    ("object_detector", "object_detector"),
    ("pixel_observer", "pixel_observer"),
    ("web_select", "web_select"),
    ("demo_gripper_l_tcp", "demo_gripper_l_tcp"),
    ("demo_gripper_r_tcp", "demo_gripper_r_tcp"),
)
LOG_ID = re.compile(r"[0-9]{4}(?:_[0-9]{2}){4}(?:_[0-9]+)?")
ANSI_ESCAPE = re.compile(r"\x1b\[[0-?]*[ -/]*[@-~]")
# Same images as http://<jetson>:8765/all: left initial-pose cup view, right DYNAMIXEL detection,
# and right grasp plan (8765/depth/right_grasp.jpg in full_demo, or standalone 8766/frame).
CAMERA_PATHS = {
    "left": ((8765, "/depth/left_init.jpg"),),
    "left_rim": ((8765, "/depth/left_rim.jpg"), (8765, "/depth/left_init.jpg")),
    "right": ((8767, "/frame"),),
    "grasp": ((8765, "/depth/right_grasp.jpg"), (8766, "/frame")),
}
MAX_CELLS = 10  # demo.max_cell_rounds default; the node refuses more than its own limit.
MOVEIT_READY = b"You can start planning now!"
CLEANUP_SIGTERM_DELAY_SEC = 12.0  # Let ros2 launch finish its own ~10s shutdown escalation first.
CLEANUP_SIGKILL_DELAY_SEC = 3.0   # Force-kill only stubborn remaining demo processes after SIGTERM.


class Conflict(Exception):
    """The requested operation is unavailable in the current state."""


def require(condition, message):
    if not condition:
        raise Conflict(message)


def clean_log(text):
    return ANSI_ESCAPE.sub("", text).replace("\x1b", "")


def is_observing_cell(robot):
    """True only while the right arm is actively observing DYNAMIXEL cells."""
    if not robot or not robot.get("robot_state_fresh"):
        return False
    if robot.get("task_state") not in {"RUNNING", "RECOVERING"}:
        return False
    if robot.get("stage") != "PICK_DYNAMIXEL":
        return False
    steps = robot.get("steps") or []
    active = next((s.get("name") for s in steps if s.get("state") == 1), "")
    if active:
        return active == "detect_cell"
    return robot.get("phase") in {"PICK_OBSERVATION_POSE", "PICK_OBSERVE", "PICK_RESELECT"}


def scan_demo_processes():
    """Inspect /proc inside the demo container for running full_demo processes."""
    self_pid = os.getpid()
    found = []
    proc_root = Path("/proc")
    if not proc_root.is_dir():
        return found
    for entry in proc_root.iterdir():
        if not entry.name.isdigit():
            continue
        pid = int(entry.name)
        if pid == self_pid:
            continue
        try:
            raw = (entry / "cmdline").read_bytes()
        except OSError:
            continue
        if not raw:
            continue
        cmd = " ".join(part for part in raw.decode(errors="replace").split("\x00") if part)
        if "web_control/server.py" in cmd or "web_control\\server.py" in cmd:
            continue
        matched_label = None
        for token, label in DEMO_PROCESS_PATTERNS:
            if token in cmd:
                matched_label = label
                break
        if not matched_label:
            continue
        try:
            pgid = os.getpgid(pid)
        except OSError:
            pgid = pid
        found.append({"pid": pid, "pgid": pgid, "name": matched_label, "cmd": cmd[:180]})
    found.sort(key=lambda item: (item["name"] != "full_demo.launch.py", item["name"], item["pid"]))
    return found


def read_saved_demo_pgid():
    try:
        data = json.loads(DEMO_PID_FILE.read_text(encoding="utf-8"))
        pgid = data.get("pgid")
        return pgid if isinstance(pgid, int) and pgid > 1 else None
    except (OSError, ValueError, TypeError):
        return None


def write_saved_demo_pgid(pgid):
    try:
        DEMO_PID_FILE.write_text(json.dumps({"pgid": pgid, "started_at": time.time()}), encoding="utf-8")
    except OSError:
        pass


def clear_saved_demo_pgid():
    try:
        DEMO_PID_FILE.unlink()
    except OSError:
        pass


class RobotOutput:
    def __init__(self):
        self.lines = {source: deque(maxlen=160) for source in ("events", "demo", "bringup")}
        self.demo_stream = None

    def append(self, source, text):
        self.lines[source].append(clean_log(text).rstrip()[:1500])

    def read(self, source):
        if source == "demo" and self.demo_stream is not None:
            fd = self.demo_stream.fileno()
            end = os.fstat(fd).st_size
            start = max(0, end - 131072)
            data = os.pread(fd, end - start, start)
            return clean_log("\n".join(data.decode(errors="replace").splitlines()[-160:]))
        return "\n".join(self.lines[source])


class Control:
    def __init__(self, live):
        self.live = live
        self.bringup_up = False
        self.bringup_transition = None
        self.bringup_error = ""
        self.demo_state = "off"
        self.demo_error = ""
        self.demo_attached = False
        self.job = None
        self.halted = False
        self.operator_halted = False
        self.stop_unconfirmed_acked = False
        self.robot = {}
        self.cycle_message = ""
        self.output = RobotOutput()
        self.log_state = {}
        self.output.append("events", f"{'실기' if live else '모의'} 제어 세션 시작")

    def event(self, text):
        timestamp = datetime.now().astimezone().strftime("%H:%M:%S")
        self.output.append("events", f"[{timestamp}] {text}")

    def log_changes(self):
        job = self.job or {}
        observed = {
            "Bringup": (self.bringup_up, self.bringup_transition, self.bringup_error),
            "Full Demo": (self.demo_state, self.demo_error),
            "작업": (job.get("action"), job.get("state"), job.get("detail")),
            "로봇 단계": (self.robot.get("task_state"), self.robot.get("phase")),
        }
        for key, values in observed.items():
            if values == self.log_state.get(key):
                continue
            if values[0] is not None or any(values[1:]):
                self.event(f"{key} · " + " · ".join(str(value) for value in values if value is not None and value != ""))
        self.log_state = observed

    def monitor(self):
        return {
            "controllers": sorted(CONTROLLERS) if self.bringup_up else [],
            "cameras": {
                "left": bool(self.bringup_up),
                "left_rim": bool(self.bringup_up),
                "right": bool(self.bringup_up),
                "grasp": bool(self.bringup_up),
            },
            "robot_status_age": None,
            "processes": (
                [{"pid": 1001, "pgid": 1001, "name": "full_demo.launch.py", "cmd": "[mock] full_demo.launch.py"},
                 {"pid": 1002, "pgid": 1001, "name": "demo_manager_node", "cmd": "[mock] demo_manager_node"}]
                if self.demo_state in {"starting", "running", "stopping"} else []
            ),
        }

    def active_job(self):
        return self.job is not None and self.job["state"] in {
            "pending", "running", "cancelling",
        }

    def busy(self):
        return self.active_job() or (
            self.job is not None and self.job["state"] == "unconfirmed"
        )

    def robot_moving(self):
        return (
            self.robot.get("task_state") in {"RUNNING", "RECOVERING", "CANCELLING"}
            or self.robot.get("execution_state", "").lower() in {"running", "cancelling"}
        )

    def robot_busy(self):
        return (
            self.robot_moving()
            or (self.robot.get("error_code") == "STOP_UNCONFIRMED" and not self.stop_unconfirmed_acked)
        )

    def status(self):
        idle = not self.busy() and not self.robot_busy()
        can_stop_services = (
            not self.active_job()
            and not self.robot_moving()
            and getattr(self, "result_future", None) is None
        )
        bringup_ready, demo_ready = self.bringup_ready(), self.demo_ready()
        monitor = self.monitor()
        processes = monitor.get("processes", [])
        enabled = []
        own_off = self.demo_state in {"off", "failed"}
        bringup_external, demo_external = self.external() if own_off else (False, self.demo_attached)
        has_demo_procs = bool(processes) or demo_external
        if not self.bringup_transition:
            if self.bringup_up is True and can_stop_services:
                enabled.append("bringup_down")
            elif self.bringup_up is False and idle and own_off and not has_demo_procs and not self.halted and not bringup_external:
                enabled.append("bringup_up")
            if idle and own_off and not has_demo_procs and bringup_ready and not self.halted:
                enabled.append("demo_up")
        if self.bringup_error or self.bringup_up is None:
            enabled.append("refresh_bringup")
        if (self.demo_state in {"starting", "running"} or demo_external) and can_stop_services and self.demo_can_stop():
            enabled.append("demo_down")
        if (has_demo_procs or self.demo_state in {"starting", "running", "stopping"}) and can_stop_services:
            enabled.append("cleanup_demo")
        if self.active_job() or (
            self.job is not None and self.job["state"] == "unconfirmed"
            and getattr(self, "handle", None) is not None
        ):
            enabled.append("cancel")
            if self.job["action"] == "loop" and self.job["state"] == "running":
                enabled.append("stop_after_cycle")
        if self.cells_ready():
            enabled.append("set_cells")
            cells = self.robot.get("next_cells_per_cycle", 0)
            if cells > 0:
                enabled.append("cells_down")
            if cells < MAX_CELLS:
                enabled.append("cells_up")
        enabled.append("operator_stop")
        if self.halted and can_stop_services and not self.bringup_transition:
            enabled.append("reset_stop")
        return {
            "mode": "live" if self.live else "mock",
            "bringup_up": self.bringup_up, "bringup_ready": bringup_ready,
            "bringup_transition": self.bringup_transition, "bringup_error": self.bringup_error,
            "bringup_external": bringup_external, "demo_external": demo_external,
            "demo_attached": self.demo_attached,
            "demo_state": self.demo_state, "demo_ready": demo_ready, "demo_error": self.demo_error,
            "halted": self.halted, "stop_unconfirmed_acked": self.stop_unconfirmed_acked,
            "job": self.job, "robot": self.robot,
            "monitor": monitor,
            "cycle_message": self.cycle_message, "enabled": enabled,
            "actions": list(ACTIONS) if idle and demo_ready and not self.halted else [],
        }

    def demo_can_stop(self):
        return True

    def external(self):
        return False, False

    def dispatch(self, command, action=None, cells=None):
        status = self.status()
        if command == "action":
            require(action in status["actions"], "현재 실행할 수 없는 액션입니다.")
            self.stop_unconfirmed_acked = False
            self.start_action(action)
            self.event(f"명령 · {action}")
            return
        require(command in status["enabled"], "현재 상태에서는 이 요청을 실행할 수 없습니다.")
        if command == "operator_stop":
            self.halted = True
            self.operator_halted = True
            if self.busy():
                self.cancel()
        elif command == "reset_stop":
            self.halted = False
            self.operator_halted = False
            self.stop_unconfirmed_acked = True
            if self.job is not None and self.job["state"] == "unconfirmed":
                self.job.update(state="cancelled", detail="운영자가 정지 잠금을 해제했습니다.")
        elif command in {"bringup_up", "bringup_down"}:
            self.set_bringup(command == "bringup_up")
        elif command in {"demo_up", "demo_down"}:
            self.set_demo(command == "demo_up")
        elif command == "cleanup_demo":
            self.cleanup_demo()
        elif command == "refresh_bringup":
            self.refresh_bringup()
        elif command == "cancel":
            self.cancel()
        elif command == "stop_after_cycle":
            self.stop_after_cycle()
        elif command in {"cells_down", "cells_up"}:
            self.set_cells(self.robot["next_cells_per_cycle"] + (1 if command == "cells_up" else -1))
        elif command == "set_cells":
            require(
                isinstance(cells, int) and not isinstance(cells, bool) and 0 <= cells <= MAX_CELLS,
                f"셀 개수는 0~{MAX_CELLS} 범위여야 합니다.",
            )
            self.set_cells(cells)
        self.event(f"명령 · {command}" + (f" ({cells}개)" if command == "set_cells" else ""))

    def cleanup_demo(self):
        self.set_demo(False)

    def refresh_bringup(self):
        pass

    def new_job(self, action):
        self.job = {"action": action, "state": "pending", "detail": "수락 응답 대기 중"}
        self.cycle_message = ""


MOCK_STAGES = [
    ("INITIALIZE_ROBOT", ["open_left", "open_right", "observe_robot"]),
    ("PICK_DYNAMIXEL", ["detect_cell", "plan_pick", "open", "approach_cell", "close", "lift"]),
    ("HANDOVER", ["face_each_other", "open_approach", "receiver_close", "giver_release", "retreat_together"]),
    ("APPROACH_CUP", ["find_cup", "move_to_observe", "find_rim", "correct_center", "release_cell"]),
    ("REFINE_CUP", ["find_cup", "move_to_observe", "find_rim", "correct_center", "release_cell"]),
    ("PICK_CUP", ["pick_open", "observe_cup", "approach_grasp", "grasp_cup", "lift_cup"]),
    ("HANDOVER_CUP", ["cup_ready", "approach_right", "close_right", "release_left", "withdraw"]),
    ("POUR_CUP", ["pour_above", "pour_tilt", "pour_sweep", "pour_hold", "pour_shake", "pour_return"]),
    ("HANDOVER_CUP_BACK", ["receiver_open", "approach_left", "close_left", "release_right", "withdraw"]),
    ("PLACE_CUP", ["place_carry", "place_lower", "place_open", "place_retreat"]),
]
MOCK_ACTION_STAGES = {
    "initial": "INITIALIZE_ROBOT", "recovery": "INITIALIZE_ROBOT", "pick_cell": "PICK_DYNAMIXEL", "handover_cell": "HANDOVER",
    "approach_cup": "APPROACH_CUP", "refine_cup": "REFINE_CUP", "pick_cup": "PICK_CUP",
    "handover_cup": "HANDOVER_CUP", "pour_cup": "POUR_CUP",
    "handover_cup_back": "HANDOVER_CUP_BACK", "place_cup": "PLACE_CUP",
}


class MockControl(Control):
    def __init__(self):
        super().__init__(live=False)
        self.deadline = 0
        self.mock_stage_idx = 0
        self.mock_step_idx = 0
        self.loop_started = 0.0

    def bringup_ready(self):
        return self.bringup_up

    def demo_ready(self):
        return self.demo_state == "running"

    def set_bringup(self, up):
        self.bringup_up = up
        self.output.append("bringup", f"[mock] SG2 bringup {'시작 · 컨트롤러 활성화' if up else '종료'}")

    def set_demo(self, up):
        self.demo_state = "running" if up else "off"
        self.output.append("demo", f"[mock] full_demo.launch.py {'시작 · /run_demo 준비 완료' if up else '종료'}")
        self.robot = {
            "robot_state_fresh": True, "task_state": "IDLE",
            "stage": "", "steps": [], "next_cells_per_cycle": 3,
        } if up else {}

    def start_action(self, action):
        self.new_job(action)
        self.output.append("demo", f"[mock] 액션 요청: {action}")
        self.deadline = time.monotonic() + 0.4

    def cancel(self):
        self.job.update(state="cancelling", detail="모의 취소 처리 중")
        self.deadline = time.monotonic() + 0.4

    def stop_after_cycle(self):
        self.cycle_message = "모의 동작이 이번 회차 뒤 종료됩니다."

    def cells_ready(self):
        return self.demo_ready()

    def set_cells(self, cells):
        self.robot["next_cells_per_cycle"] = cells

    def apply_mock_stage(self, stage_name, step_idx):
        step_names = dict(MOCK_STAGES).get(stage_name, [])
        steps = [
            {"name": name, "state": 2 if i < step_idx else (1 if i == step_idx else 0)}
            for i, name in enumerate(step_names)
        ]
        phase = step_names[step_idx] if step_idx < len(step_names) else stage_name
        last = step_names[step_idx - 1] if step_idx > 0 and step_idx - 1 < len(step_names) else ""
        self.robot.update(stage=stage_name, phase=phase, last_completed_step=last, steps=steps)

    def start_cycle(self, first=False):
        self.mock_stage_idx = 0 if first else 1
        self.mock_step_idx = 0
        self.robot.update(
            loop_cycle=self.robot.get("loop_cycle", 0) + 1,
            cells_per_cycle=self.robot["next_cells_per_cycle"],
        )
        self.apply_mock_stage(MOCK_STAGES[self.mock_stage_idx][0], 0)

    def tick(self):
        if self.robot.get("loop_cycle"):
            self.robot["loop_elapsed"] = time.monotonic() - self.loop_started
        if not self.busy() or time.monotonic() < self.deadline:
            return
        state = self.job["state"]
        action = self.job["action"]
        if state == "pending":
            self.job.update(state="running", detail="모의 동작 실행 중")
            self.robot.update(task_state="RUNNING")
            if action == "loop":
                self.loop_started = time.monotonic()
                self.start_cycle(first=True)
                self.deadline = time.monotonic() + 1.2
            elif action == "start":
                self.mock_stage_idx, self.mock_step_idx = 0, 0
                self.robot.update(
                    loop_cycle=0, cells_per_cycle=self.robot.get("next_cells_per_cycle", 3),
                )
                self.apply_mock_stage(MOCK_STAGES[0][0], 0)
                self.deadline = time.monotonic() + 1.0
            else:
                stage = MOCK_ACTION_STAGES.get(action, "")
                self.apply_mock_stage(stage, 1)
                self.robot["stage"] = ""  # Standalone actions leave stage empty like DemoStatus.
                self.deadline = time.monotonic() + 2.0
        elif state == "cancelling":
            self.job.update(state="cancelled", detail="모의 취소 완료")
            self.robot.update(task_state="IDLE", stage="", phase="", steps=[], loop_cycle=0)
            self.output.append("demo", "[mock] 액션 취소 완료")
        elif action in {"loop", "start"}:
            stage_name, step_names = MOCK_STAGES[self.mock_stage_idx]
            if self.mock_step_idx + 1 < len(step_names):
                self.mock_step_idx += 1
                self.apply_mock_stage(stage_name, self.mock_step_idx)
                self.deadline = time.monotonic() + 0.9
            elif self.mock_stage_idx + 1 < len(MOCK_STAGES):
                self.mock_stage_idx += 1
                self.mock_step_idx = 2 if MOCK_STAGES[self.mock_stage_idx][0] == "REFINE_CUP" else 0
                self.apply_mock_stage(MOCK_STAGES[self.mock_stage_idx][0], self.mock_step_idx)
                self.deadline = time.monotonic() + 0.9
            elif action == "loop" and not self.cycle_message:
                self.start_cycle(first=False)
                self.deadline = time.monotonic() + 1.0
            else:
                self.job.update(state="succeeded", detail="모의 동작 완료")
                self.robot.update(
                    task_state="IDLE", stage="", phase="", steps=[], loop_cycle=0,
                    last_completed_step=action,
                )
                self.output.append("demo", "[mock] 액션 완료")
        else:
            self.job.update(state="succeeded", detail="모의 동작 완료")
            self.robot.update(
                task_state="IDLE", stage="", phase="", steps=[], loop_cycle=0,
                last_completed_step=action,
            )
            self.output.append("demo", "[mock] 액션 완료")

    def close(self):
        pass


class CycloManager:
    """Fixed API requests to the Cyclo Manager on the Jetson host."""

    def __init__(self, port, container):
        self.port = port
        self.path = f"/{container}/services/ai_worker_bringup"

    def request(self, up=None):
        connection = http.client.HTTPConnection("127.0.0.1", self.port, timeout=32)
        try:
            if up is None:
                connection.timeout = 2
                connection.request("GET", self.path + "/status")
            else:
                payload = {"action": "up" if up else "down"}
                if up:
                    payload.update(robot_type="sg2", launch_args={"launch_cameras": "demo"})
                connection.request(
                    "POST", self.path, json.dumps(payload), {"Content-Type": "application/json"},
                )
            response = connection.getresponse()
            data = json.loads(response.read(65536))
            if response.status != 200:
                raise RuntimeError(f"Cyclo Manager HTTP {response.status}: {data.get('detail', '')}")
            if up is None:
                if not isinstance(data.get("is_up"), bool):
                    raise RuntimeError("Cyclo Manager 응답에 is_up 상태가 없습니다.")
                return data["is_up"]
            if data.get("result") != "ok":
                raise RuntimeError("Cyclo Manager가 서비스 요청 완료를 확인하지 못했습니다.")
        except ConnectionRefusedError as error:
            raise OSError(
                f"Cyclo Manager(127.0.0.1:{self.port})에 연결할 수 없습니다. "
                "Jetson에서 Cyclo Manager가 실행 중인지 확인하세요."
            ) from error
        finally:
            connection.close()

    def read_logs(self):
        connection = http.client.HTTPConnection("127.0.0.1", self.port, timeout=2)
        try:
            connection.request("GET", self.path + "/logs/history")
            response = connection.getresponse()
            if response.status != 200:
                raise OSError(f"Cyclo Manager 로그 조회 실패 (HTTP {response.status})")
            history = json.loads(response.read(524288))
            if history.get("supported") is False:
                raise OSError("현재 Cyclo Manager 에이전트가 로그 이력 API를 지원하지 않습니다.")
            log_id = history.get("current_log_id")
            if not log_id and history.get("history"):
                log_id = history["history"][0].get("log_id")
            if not isinstance(log_id, str) or not LOG_ID.fullmatch(log_id):
                return ""
            connection.request("GET", self.path + f"/logs/history/{log_id}?lines=120")
            response = connection.getresponse()
            if response.status != 200:
                raise OSError(f"Cyclo Manager 로그 읽기 실패 (HTTP {response.status})")
            return clean_log(json.loads(response.read(2097152))["logs"])[-180000:]
        finally:
            connection.close()


_CAMERA_CACHE = {}
_CAMERA_CACHE_LOCK = threading.Lock()


def read_camera(side):
    import cv2
    import numpy as np

    content = None
    last_error = OSError("영상 수신 대기 중입니다.")
    for port, path in CAMERA_PATHS[side]:
        connection = http.client.HTTPConnection("127.0.0.1", port, timeout=1)
        try:
            connection.request("GET", path)
            response = connection.getresponse()
            data = response.read(2097153)
            if response.status != 200 or response.getheader("Content-Type") != "image/jpeg":
                last_error = OSError("영상 수신 대기 중입니다.")
                continue
            if len(data) > 2097152:
                last_error = OSError("영상 응답이 너무 큽니다.")
                continue
            content = data
            break
        except (OSError, http.client.HTTPException) as error:
            last_error = error
        finally:
            connection.close()
    if content is None:
        raise last_error
    with _CAMERA_CACHE_LOCK:
        cached = _CAMERA_CACHE.get(side)
        if cached is not None and cached[0] == content:
            return cached[1]
    image = cv2.imdecode(np.frombuffer(content, np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise OSError("영상을 해석할 수 없습니다.")
    ok, jpeg = cv2.imencode(".jpg", cv2.rotate(image, cv2.ROTATE_90_COUNTERCLOCKWISE))
    if not ok:
        raise OSError("영상 회전 실패")
    rotated = jpeg.tobytes()
    with _CAMERA_CACHE_LOCK:
        _CAMERA_CACHE[side] = (content, rotated)
    return rotated


class LiveControl(Control):
    def __init__(self, manager):
        super().__init__(live=True)
        import rclpy
        from action_msgs.msg import GoalStatus
        from controller_manager_msgs.srv import ListControllers
        from demo_1f.action import ApproachCup, Handover, RunDemo
        from demo_1f.msg import DemoStatus
        from rcl_interfaces.srv import SetParameters
        from rclpy.action import ActionClient
        from rclpy.parameter import Parameter
        from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import Image
        from std_msgs.msg import Bool
        from std_srvs.srv import Trigger

        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
        try:
            from action_runner import selection
        finally:
            sys.path.pop(0)

        self.rclpy, self.goal_status, self.bool_msg = rclpy, GoalStatus, Bool
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node("demo_web_control")
        latched_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.show_boxes_pub = self.node.create_publisher(
            Bool, "/ffw_vision/right_wrist/show_boxes", latched_qos,
        )
        self.last_show_boxes = None
        self.publish_show_boxes(False)
        self.selection = selection
        # The client needs the generated action type; Goal supplies only the request message.
        action_types = {"demo": RunDemo, "handover": Handover}
        self.clients = {
            key: ActionClient(self.node, action_types.get(key, ApproachCup), name)
            for key, name in ACTION_NAMES.items()
        }
        self.node.create_subscription(
            DemoStatus, "/demo_manager/status", self.on_robot,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.depth_times = {}
        for topic in DEPTH_TOPICS:
            self.node.create_subscription(
                Image, topic, lambda msg, topic=topic: self.on_depth(topic, msg),
                qos_profile_sensor_data,
            )
        self.controller_client = self.node.create_client(ListControllers, "/controller_manager/list_controllers")
        self.controller_request = ListControllers.Request
        self.controller_future = None
        self.controller_poll = 0
        self.controllers_at = 0
        self.active_controllers = set()
        self.cycle_client = self.node.create_client(Trigger, "/demo_manager/stop_after_cycle")
        self.cycle_request = Trigger.Request
        self.cycle_future = None
        self.cells_client = self.node.create_client(SetParameters, "/demo_manager/set_parameters")
        self.cells_request = lambda cells: SetParameters.Request(
            parameters=[Parameter("demo.cells_per_basket", value=cells).to_parameter_msg()])
        self.cells_future = None
        self.manager = manager
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.manager_future = None
        self.manager_poll = 0
        self.bringup_up = None
        self.process = None
        self.robot_at = 0
        self.proc_cache = []
        self.proc_poll = 0
        self.cleanup_stage = None
        self.cleanup_deadline = None
        self.goal_future = self.handle = self.result_future = self.cancel_future = None
        self.cancel_requested = False
        self.response_deadline = None

    def publish_show_boxes(self, enabled):
        enabled = bool(enabled)
        if self.last_show_boxes == enabled:
            return
        self.last_show_boxes = enabled
        self.show_boxes_pub.publish(self.bool_msg(data=enabled))

    def on_robot(self, msg):
        prev_error = self.robot.get("error_code")
        self.robot = {name: getattr(msg, name) for name in (
            "task_state", "phase", "stage", "execution_state", "error_code", "detail",
            "robot_state_fresh", "last_completed_step",
            "loop_cycle", "loop_elapsed", "cells_per_cycle", "next_cells_per_cycle",
        )}
        self.robot["steps"] = [
            {"name": step.name, "state": int(step.state)}
            for step in getattr(msg, "steps", ())
        ]
        if self.robot.get("error_code") != "STOP_UNCONFIRMED":
            self.stop_unconfirmed_acked = False
        elif prev_error != "STOP_UNCONFIRMED":
            self.stop_unconfirmed_acked = False
        self.robot_at = time.monotonic()
        self.publish_show_boxes(is_observing_cell(self.robot))

    def on_depth(self, topic, msg):
        self.depth_times[topic] = (
            time.monotonic() if msg.encoding.upper() in {"16UC1", "32FC1"} else 0
        )

    def monitor(self):
        now = time.monotonic()
        left_ok = now - self.depth_times.get(DEPTH_TOPICS[0], 0) < 3
        right_ok = now - self.depth_times.get(DEPTH_TOPICS[1], 0) < 3
        return {
            "controllers": sorted(self.active_controllers) if now - self.controllers_at < 3 else [],
            "cameras": {
                "left": left_ok,
                "left_rim": left_ok,
                "right": right_ok,
                "grasp": right_ok,
            },
            "robot_status_age": round(now - self.robot_at, 1) if self.robot_at else None,
            "processes": list(self.proc_cache),
        }

    def hardware_ready(self):
        now = time.monotonic()
        return (
            now - self.controllers_at < 3 and CONTROLLERS <= self.active_controllers
            and all(now - self.depth_times.get(topic, 0) < 3 for topic in DEPTH_TOPICS)
        )

    def bringup_ready(self):
        return not self.bringup_transition and self.hardware_ready()

    def demo_ready(self):
        return (
            self.demo_state == "running" and self.bringup_ready()
            and time.monotonic() - self.robot_at < 2 and self.robot.get("robot_state_fresh", False)
            and self.clients["demo"].server_is_ready()
        )

    def external_demo(self):
        return self.clients["demo"].server_is_ready() or (
            ("demo_manager", "/") in self.node.get_node_names_and_namespaces()
        ) or bool(self.proc_cache)

    def demo_can_stop(self):
        return (
            self.demo_state == "starting"
            or self.demo_attached
            or self.bringup_up is not True
            or bool(self.proc_cache)
            or time.monotonic() - self.robot_at < 2
        )

    def external(self):
        # Cyclo Manager does not see a terminal launch, but its controllers are still listed.
        bringup = self.bringup_up is not True and bool(self.monitor()["controllers"])
        return bringup, self.external_demo()

    def refresh_bringup(self):
        self.bringup_error = ""
        self.manager_poll = 0

    def set_bringup(self, up):
        if up:
            require(not self.external_demo(), "실행 중인 Full Demo 프로세스를 먼저 정리하세요.")
        # A running status read is allowed to finish before the queued command.
        self.bringup_transition = "starting" if up else "stopping"
        self.bringup_error = ""
        self.manager_future = self.pool.submit(self.manager.request, up)

    def signal_demo_processes(self, sig, include_pgids=True):
        signaled = []
        pgids = set()
        procs = scan_demo_processes()
        self.proc_cache = procs
        if include_pgids:
            # The file outlives a container restart, after which its number can belong to another program.
            saved = read_saved_demo_pgid()
            if saved in {proc["pgid"] for proc in procs}:
                pgids.add(saved)
            if self.process is not None and self.process.poll() is None:
                pgids.add(self.process.pid)
            for pgid in pgids:
                try:
                    if pgid != os.getpgid(os.getpid()):
                        os.killpg(pgid, sig)
                        signaled.append(f"pgid:{pgid}")
                except ProcessLookupError:
                    pass
                except PermissionError:
                    pass
        for proc in procs:
            try:
                os.kill(proc["pid"], sig)
                signaled.append(f"{proc['name']}({proc['pid']})")
            except (ProcessLookupError, PermissionError):
                pass
        return signaled

    def cleanup_demo(self):
        require(self.cycle_future is None, "회차 종료 요청 처리 중입니다.")
        signaled = self.signal_demo_processes(signal.SIGINT)
        self.demo_state = "stopping" if signaled else "off"
        self.demo_attached = False
        self.demo_error = ""
        self.demo_stop_at = time.monotonic()
        self.cleanup_stage = "sigterm" if signaled else None
        self.cleanup_deadline = self.demo_stop_at + CLEANUP_SIGTERM_DELAY_SEC if signaled else None
        if not signaled:
            clear_saved_demo_pgid()
            self.robot = {}
            self.robot_at = 0
            self.event("실행 중인 Full Demo 프로세스가 없습니다.")
        else:
            self.event(f"Full Demo 프로세스 정리 요청 (SIGINT): {', '.join(signaled[:6])}")

    def set_demo(self, up):
        if up:
            self.proc_cache = scan_demo_processes()
            require(not self.external_demo(), "이미 실행 중인 Full Demo 프로세스가 있습니다. 먼저 정리하세요.")
            child_env = os.environ.copy()
            child_env.pop("DEMO_WEB_TOKEN", None)
            stream = None
            try:
                stream = tempfile.TemporaryFile()
                self.process = subprocess.Popen(
                    ["ros2", "launch", "demo_1f", "full_demo.launch.py", "use_sim_time:=false"],
                    stdin=subprocess.DEVNULL, start_new_session=True, env=child_env,
                    stdout=stream, stderr=subprocess.STDOUT,
                )
            except OSError as error:
                if stream is not None:
                    stream.close()
                raise Conflict(f"Full Demo 실행 실패: {error}") from error
            write_saved_demo_pgid(self.process.pid)
            if self.output.demo_stream is not None:
                self.output.demo_stream.close()
            self.output.demo_stream = stream
            self.moveit_ready, self.demo_scan = False, 0
            self.demo_state, self.demo_error = "starting", ""
            self.demo_attached = False
            self.cleanup_stage = None
            self.cleanup_deadline = None
            self.robot_at = 0
            self.robot = {}
        else:
            self.cleanup_demo()

    def start_action(self, action):
        key, goal = self.selection(ACTIONS[action], "cup")
        client = self.clients[key]
        require(client.server_is_ready(), f"{ACTION_NAMES[key]} 액션 서버가 준비되지 않았습니다.")
        self.new_job(action)
        self.cancel_requested = False
        self.response_deadline = time.monotonic() + 8
        try:
            self.goal_future = client.send_goal_async(goal)
        except Exception as error:
            self.unconfirmed(f"수락 여부를 확인할 수 없습니다: {error}")

    def unconfirmed(self, detail):
        self.halted = True
        self.stop_unconfirmed_acked = False
        self.job.update(state="unconfirmed", detail=detail)
        self.response_deadline = None

    def cancel(self):
        self.cancel_requested = True
        if self.job["state"] == "unconfirmed" and self.handle is None:
            return
        if self.job["state"] != "cancelling":
            self.job.update(state="cancelling", detail="취소 요청 중 · 결과 대기")
            self.response_deadline = time.monotonic() + 25
        self.send_cancel()

    def send_cancel(self):
        if self.handle is None or self.cancel_future is not None:
            return
        try:
            self.cancel_future = self.handle.cancel_goal_async()
        except Exception as error:
            self.unconfirmed(f"취소 요청 오류: {error}")

    def stop_after_cycle(self):
        require(self.cycle_future is None, "이미 회차 종료를 요청했습니다.")
        require(self.cycle_client.service_is_ready(), "회차 종료 서비스가 준비되지 않았습니다.")
        self.cycle_future = self.cycle_client.call_async(self.cycle_request())
        self.cycle_message = "회차 종료 요청 중"

    def cells_ready(self):
        return (
            self.cells_future is None and "next_cells_per_cycle" in self.robot
            and time.monotonic() - self.robot_at < 2 and self.cells_client.service_is_ready()
        )

    def set_cells(self, cells):
        self.cells_wanted = cells
        self.cells_future = self.cells_client.call_async(self.cells_request(cells))

    def read_cells(self):
        future, self.cells_future = self.cells_future, None
        try:
            result = future.result().results[0]
        except Exception as error:
            self.cycle_message = f"셀 개수 변경 응답 오류: {error}"
            return
        if not result.successful:
            self.cycle_message = f"셀 개수 변경 거절: {result.reason}"
            return
        if self.robot:
            self.robot["next_cells_per_cycle"] = self.cells_wanted  # Before the next status arrives.
        self.event(
            "다음 회차 셀 0개 (빌 때까지)" if self.cells_wanted == 0
            else f"다음 회차 셀 {self.cells_wanted}개"
        )

    def read_goal(self):
        future, self.goal_future = self.goal_future, None
        try:
            handle = future.result()
            if not handle.accepted:
                self.job.update(state="rejected", detail="ROS 2 액션 서버가 요청을 거절했습니다.")
                self.response_deadline = None
                return
            self.handle = handle
            self.result_future = handle.get_result_async()
        except Exception as error:
            self.unconfirmed(f"액션 상태를 확인할 수 없습니다: {error}")
            return
        if self.cancel_requested:
            self.job.update(state="cancelling", detail="취소 요청 중 · 결과 대기")
            self.response_deadline = time.monotonic() + 25
            self.send_cancel()
        else:
            self.job.update(state="running", detail="ROS 2 액션 수락")
            self.response_deadline = None

    def read_result(self):
        future, self.result_future = self.result_future, None
        try:
            response = future.result()
            result = response.result
            if result.error_code == "STOP_UNCONFIRMED":
                self.unconfirmed(result.message or "로봇 정지 여부가 확인되지 않았습니다.")
            elif response.status == self.goal_status.STATUS_CANCELED:
                self.job.update(state="cancelled", detail=result.message or "액션 취소 완료")
                if not self.operator_halted:
                    self.halted = False
            elif response.status == self.goal_status.STATUS_SUCCEEDED:
                self.job.update(state="succeeded", detail=result.message or "액션 완료")
                if not self.operator_halted:
                    self.halted = False
            elif response.status == self.goal_status.STATUS_ABORTED:
                self.job.update(state="failed", detail=result.message or "액션 실패")
                if not self.operator_halted:
                    self.halted = False
            else:
                self.unconfirmed("알 수 없는 액션 결과입니다.")
            self.job["error_code"] = result.error_code
            self.handle = self.cancel_future = None
            self.response_deadline = None
        except Exception as error:
            self.unconfirmed(f"최종 결과 수신 오류: {error}")

    def tick_manager(self, now):
        if self.manager_future is not None and self.manager_future.done():
            try:
                result = self.manager_future.result()
                self.bringup_up = result
                self.bringup_error = ""
            except Exception as error:
                self.bringup_up = None
                self.bringup_error = str(error)
            self.manager_future = self.bringup_transition = None
            self.manager_poll = now + 1
        if self.manager_future is None and now >= self.manager_poll:
            self.manager_future = self.pool.submit(self.manager.request)

    def tick_controllers(self, now):
        if self.controller_future is not None and self.controller_future.done():
            try:
                response = self.controller_future.result()
                self.active_controllers = {item.name for item in response.controller if item.state == "active"} & CONTROLLERS
                self.controllers_at = now
            except Exception:
                self.controllers_at = 0
            self.controller_future = None
        if now >= self.controller_poll and self.controller_client.service_is_ready():
            # Move on from an unanswered read-only probe.
            if self.controller_future is not None:
                self.controller_future.cancel()
            self.controller_future = self.controller_client.call_async(self.controller_request())
            self.controller_poll = now + 1

    def tick(self):
        self.rclpy.spin_once(self.node, timeout_sec=0)
        now = time.monotonic()
        if not self.robot or now - self.robot_at >= 2:
            self.publish_show_boxes(False)
        self.tick_manager(now)
        self.tick_controllers(now)
        if now >= self.proc_poll:
            self.proc_cache = scan_demo_processes()
            self.proc_poll = now + 1.0
        if self.process is not None and self.process.poll() is not None:
            if self.busy():
                # No reply can come from a dead server: end the job and keep the lock for the operator.
                self.halted = True
                self.job.update(state="failed", detail="Full Demo가 종료되어 작업 정지 여부를 확인할 수 없습니다. "
                                "현장에서 로봇 정지를 확인한 뒤 웹 정지 잠금을 해제하세요.")
            self.goal_future = self.result_future = self.cancel_future = self.handle = None
            self.cycle_future = self.response_deadline = None
            returncode = self.process.returncode
            self.process = None
            self.proc_cache = scan_demo_processes()
            self.robot = {}  # The last status came from the dead node.
            if self.demo_state == "stopping" and self.proc_cache:
                # Keep stopping until stubborn child processes are also gone (SIGTERM -> SIGKILL).
                self.demo_error = ""
            else:
                clean_stop = self.demo_state == "stopping" and returncode in {0, -2, -15, 130, 143}
                self.demo_state = "off" if clean_stop else "failed"
                self.demo_error = "" if clean_stop else f"Full Demo 종료: {returncode}"
                self.cleanup_stage = None
                self.cleanup_deadline = None
                clear_saved_demo_pgid()
        # Auto re-attach to an already running full_demo (e.g., after browser/SSH reconnect).
        if (
            self.process is None and self.demo_state in {"off", "failed"}
            and self.cleanup_deadline is None
            and now - self.robot_at < 2
            and self.clients["demo"].server_is_ready()
        ):
            self.demo_state = "running"
            self.demo_attached = True
            self.demo_error = ""
            self.event("기존 실행 중인 Full Demo 세션에 자동 재연결됨")
        if self.demo_attached and now - self.robot_at >= 3 and not self.proc_cache:
            self.demo_attached = False
            self.demo_state = "off"
            self.robot = {}
            clear_saved_demo_pgid()
        if self.demo_state == "starting" and self.demo_ready_signals():
            self.demo_state = "running"
        if self.demo_state == "stopping":
            if self.process is None and not self.proc_cache:
                self.demo_state = "off"
                self.demo_attached = False
                self.demo_error = ""
                self.cleanup_stage = None
                self.cleanup_deadline = None
                clear_saved_demo_pgid()
                self.robot = {}
                self.event("Full Demo 프로세스 정리 완료")
            elif self.cleanup_deadline is not None and now >= self.cleanup_deadline:
                if self.cleanup_stage == "sigterm":
                    signaled = self.signal_demo_processes(signal.SIGTERM)
                    self.cleanup_stage = "sigkill" if signaled else None
                    self.cleanup_deadline = now + CLEANUP_SIGKILL_DELAY_SEC if signaled else None
                    if signaled:
                        self.event(f"잔여 Full Demo 프로세스 종료 요청 (SIGTERM): {', '.join(signaled[:6])}")
                elif self.cleanup_stage == "sigkill":
                    signaled = self.signal_demo_processes(signal.SIGKILL, include_pgids=False)
                    self.cleanup_stage = "done"
                    self.cleanup_deadline = None
                    if signaled:
                        self.event(f"잔여 Full Demo 프로세스 강제 종료 (SIGKILL): {', '.join(signaled[:6])}")
            elif now - self.demo_stop_at >= 20:
                self.demo_error = "Full Demo 종료 확인 지연 · 프로세스 목록을 확인하세요."
        if self.goal_future is not None and self.goal_future.done():
            self.read_goal()
        if self.result_future is not None and self.result_future.done():
            self.read_result()
        if self.cancel_future is not None and self.cancel_future.done():
            future, self.cancel_future = self.cancel_future, None
            try:
                if not future.result().goals_canceling:
                    if self.result_future is not None:
                        self.job.update(detail="취소 대상 없음 · 최종 결과 대기 중")
                    else:
                        self.unconfirmed("취소 요청이 거절되었습니다. 로봇 상태를 확인하세요.")
            except Exception as error:
                self.unconfirmed(f"취소 응답 오류: {error}")
        if self.response_deadline is not None and now >= self.response_deadline:
            self.unconfirmed("응답 시간 초과 · 최종 상태 확인 대기 중")
        if self.cycle_future is not None and self.cycle_future.done():
            future, self.cycle_future = self.cycle_future, None
            try:
                self.cycle_message = future.result().message
            except Exception as error:
                self.cycle_message = f"회차 종료 응답 오류: {error}"
        if self.cells_future is not None:
            if self.cells_future.done():
                self.read_cells()
            elif now - self.robot_at >= 2:
                self.cells_future = None  # The node is gone; no answer will come.

    def demo_ready_signals(self):
        # Actions need move_group; its readiness is only visible in the Full Demo output.
        if not self.moveit_ready:
            fd = self.output.demo_stream.fileno()
            end = os.fstat(fd).st_size
            start = max(0, self.demo_scan - len(MOVEIT_READY))
            self.moveit_ready = MOVEIT_READY in os.pread(fd, end - start, start)
            self.demo_scan = end
        return (
            self.moveit_ready and time.monotonic() - self.robot_at < 2
            and self.clients["demo"].server_is_ready()
        )

    def close(self):
        if self.busy():
            self.cancel()
            deadline = time.monotonic() + 5
            while self.busy() and time.monotonic() < deadline:
                self.tick()
                time.sleep(0.02)
        if self.process is not None:
            if self.busy() or self.robot_busy() or not self.demo_can_stop():
                print("Full Demo 종료 보류: 현장에서 로봇 상태를 확인하세요.", file=sys.stderr)
            else:
                self.process.send_signal(signal.SIGINT)
        self.pool.shutdown(wait=False, cancel_futures=True)
        if self.output.demo_stream is not None:
            self.output.demo_stream.close()
        self.node.destroy_node()
        self.rclpy.shutdown()
