"""Control state for the web panel. Live ROS imports are isolated from mock mode."""

import http.client
import json
import os
import re
import signal
import subprocess
import sys
import tempfile
import time
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from pathlib import Path

ACTIONS = {
    "initial": "1", "pick_cell": "2", "handover_cell": "3", "approach_cup": "4",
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
LOG_ID = re.compile(r"[0-9]{4}(?:_[0-9]{2}){4}(?:_[0-9]+)?")
ANSI_ESCAPE = re.compile(r"\x1b\[[0-?]*[ -/]*[@-~]")
# Same images as http://<jetson>:8765/all: left initial-pose cup view, right DYNAMIXEL detection.
CAMERA_PATHS = {"left": (8765, "/depth/left_init.jpg"), "right": (8767, "/frame")}
MAX_CELLS = 10  # demo.max_cell_rounds default; the node refuses more than its own limit.
MOVEIT_READY = b"You can start planning now!"


class Conflict(Exception):
    """The requested operation is unavailable in the current state."""


def require(condition, message):
    if not condition:
        raise Conflict(message)


def clean_log(text):
    return ANSI_ESCAPE.sub("", text).replace("\x1b", "")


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
        self.job = None
        self.halted = False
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
            "cameras": {"left": bool(self.bringup_up), "right": bool(self.bringup_up)},
            "robot_status_age": None,
        }

    def busy(self):
        return self.job is not None and self.job["state"] in {
            "pending", "running", "cancelling", "unconfirmed",
        }

    def robot_busy(self):
        return (
            self.robot.get("task_state") in {"RUNNING", "RECOVERING", "CANCELLING"}
            or self.robot.get("execution_state", "").lower() in {"running", "cancelling"}
            or self.robot.get("error_code") == "STOP_UNCONFIRMED"
        )

    def status(self):
        idle = not self.busy() and not self.robot_busy()
        bringup_ready, demo_ready = self.bringup_ready(), self.demo_ready()
        enabled = []
        own_off = self.demo_state in {"off", "failed"}
        bringup_external, demo_external = self.external() if own_off else (False, False)
        if not self.bringup_transition and idle and own_off and not demo_external:
            if self.bringup_up is True:
                enabled.append("bringup_down")
                if bringup_ready and not self.halted:
                    enabled.append("demo_up")
            elif self.bringup_up is False and not self.halted and not bringup_external:
                enabled.append("bringup_up")
        if self.demo_state in {"starting", "running"} and idle and self.demo_can_stop():
            enabled.append("demo_down")
        if self.busy():
            enabled.append("cancel")
            if self.job["action"] == "loop" and self.job["state"] == "running":
                enabled.append("stop_after_cycle")
        if self.cells_ready():
            cells = self.robot.get("next_cells_per_cycle", 0)
            if cells > 1:
                enabled.append("cells_down")
            if cells < MAX_CELLS:
                enabled.append("cells_up")
        enabled.append("operator_stop")
        if self.halted and idle and not self.bringup_transition:
            enabled.append("reset_stop")
        return {
            "mode": "live" if self.live else "mock",
            "bringup_up": self.bringup_up, "bringup_ready": bringup_ready,
            "bringup_transition": self.bringup_transition, "bringup_error": self.bringup_error,
            "bringup_external": bringup_external, "demo_external": demo_external,
            "demo_state": self.demo_state, "demo_ready": demo_ready, "demo_error": self.demo_error,
            "halted": self.halted, "job": self.job, "robot": self.robot,
            "monitor": self.monitor(),
            "cycle_message": self.cycle_message, "enabled": enabled,
            "actions": list(ACTIONS) if idle and demo_ready and not self.halted else [],
        }

    def demo_can_stop(self):
        return True

    def external(self):
        return False, False

    def dispatch(self, command, action=None):
        status = self.status()
        if command == "action":
            require(action in status["actions"], "현재 실행할 수 없는 액션입니다.")
            self.start_action(action)
            self.event(f"명령 · {action}")
            return
        require(command in status["enabled"], "현재 상태에서는 이 요청을 실행할 수 없습니다.")
        if command == "operator_stop":
            self.halted = True
            if self.busy():
                self.cancel()
        elif command == "reset_stop":
            self.halted = False
        elif command in {"bringup_up", "bringup_down"}:
            self.set_bringup(command == "bringup_up")
        elif command in {"demo_up", "demo_down"}:
            self.set_demo(command == "demo_up")
        elif command == "cancel":
            self.cancel()
        elif command == "stop_after_cycle":
            self.stop_after_cycle()
        elif command in {"cells_down", "cells_up"}:
            self.set_cells(self.robot["next_cells_per_cycle"] + (1 if command == "cells_up" else -1))
        self.event(f"명령 · {command}")

    def new_job(self, action):
        self.job = {"action": action, "state": "pending", "detail": "수락 응답 대기 중"}
        self.cycle_message = ""


class MockControl(Control):
    def __init__(self):
        super().__init__(live=False)
        self.deadline = 0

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
            "robot_state_fresh": True, "task_state": "IDLE", "next_cells_per_cycle": 3,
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

    def start_cycle(self):
        self.robot.update(
            loop_cycle=self.robot.get("loop_cycle", 0) + 1,
            cells_per_cycle=self.robot["next_cells_per_cycle"],
        )

    def tick(self):
        if self.robot.get("loop_cycle"):
            self.robot["loop_elapsed"] = time.monotonic() - self.loop_started
        if not self.busy() or time.monotonic() < self.deadline:
            return
        state = self.job["state"]
        if state == "pending":
            self.job.update(state="running", detail="모의 동작 실행 중")
            self.robot.update(task_state="RUNNING", phase="MOCK_EXECUTE")
            self.deadline = time.monotonic() + 3.0
            if self.job["action"] == "loop":
                self.loop_started = time.monotonic()
                self.start_cycle()
        elif state == "cancelling":
            self.job.update(state="cancelled", detail="모의 취소 완료")
            self.robot.update(task_state="IDLE", phase="", loop_cycle=0)
            self.output.append("demo", "[mock] 액션 취소 완료")
        elif self.job["action"] != "loop" or self.cycle_message:
            self.job.update(state="succeeded", detail="모의 동작 완료")
            self.robot.update(task_state="IDLE", phase="", loop_cycle=0, last_completed_step=self.job["action"])
            self.output.append("demo", "[mock] 액션 완료")
        else:
            self.start_cycle()
            self.deadline = time.monotonic() + 3.0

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


def read_camera(side):
    import cv2
    import numpy as np

    port, path = CAMERA_PATHS[side]
    connection = http.client.HTTPConnection("127.0.0.1", port, timeout=1)
    try:
        connection.request("GET", path)
        response = connection.getresponse()
        content = response.read(2097153)
        if response.status != 200 or response.getheader("Content-Type") != "image/jpeg":
            raise OSError("영상 수신 대기 중입니다.")
        if len(content) > 2097152:
            raise OSError("영상 응답이 너무 큽니다.")
    finally:
        connection.close()
    image = cv2.imdecode(np.frombuffer(content, np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise OSError("영상을 해석할 수 없습니다.")
    ok, jpeg = cv2.imencode(".jpg", cv2.rotate(image, cv2.ROTATE_90_COUNTERCLOCKWISE))
    if not ok:
        raise OSError("영상 회전 실패")
    return jpeg.tobytes()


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
        from std_srvs.srv import Trigger

        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
        try:
            from action_runner import selection
        finally:
            sys.path.pop(0)

        self.rclpy, self.goal_status = rclpy, GoalStatus
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node("demo_web_control")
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
        self.goal_future = self.handle = self.result_future = self.cancel_future = None
        self.cancel_requested = False
        self.response_deadline = None

    def on_robot(self, msg):
        self.robot = {name: getattr(msg, name) for name in (
            "task_state", "phase", "execution_state", "error_code", "detail",
            "robot_state_fresh", "last_completed_step",
            "loop_cycle", "loop_elapsed", "cells_per_cycle", "next_cells_per_cycle",
        )}
        self.robot_at = time.monotonic()

    def on_depth(self, topic, msg):
        self.depth_times[topic] = (
            time.monotonic() if msg.encoding.upper() in {"16UC1", "32FC1"} else 0
        )

    def monitor(self):
        now = time.monotonic()
        return {
            "controllers": sorted(self.active_controllers) if now - self.controllers_at < 3 else [],
            "cameras": {
                side: now - self.depth_times.get(topic, 0) < 3
                for side, topic in zip(("left", "right"), DEPTH_TOPICS, strict=True)
            },
            "robot_status_age": round(now - self.robot_at, 1) if self.robot_at else None,
        }

    def bringup_ready(self):
        now = time.monotonic()
        return (
            self.bringup_up is True and not self.bringup_transition
            and now - self.controllers_at < 3 and CONTROLLERS <= self.active_controllers
            and all(now - self.depth_times.get(topic, 0) < 3 for topic in DEPTH_TOPICS)
        )

    def demo_ready(self):
        return (
            self.demo_state == "running" and self.bringup_ready()
            and time.monotonic() - self.robot_at < 2 and self.robot.get("robot_state_fresh", False)
            and self.clients["demo"].server_is_ready()
        )

    def external_demo(self):
        return self.clients["demo"].server_is_ready() or (
            ("demo_manager", "/") in self.node.get_node_names_and_namespaces()
        )

    def demo_can_stop(self):
        return self.demo_state == "starting" or time.monotonic() - self.robot_at < 2

    def external(self):
        # Cyclo Manager does not see a terminal launch, but its controllers are still listed.
        bringup = self.bringup_up is False and bool(self.monitor()["controllers"])
        return bringup, self.external_demo()

    def set_bringup(self, up):
        require(not self.external_demo(), "외부에서 실행 중인 데모를 먼저 확인하세요.")
        # A running status read is allowed to finish before the queued command.
        self.bringup_transition = "starting" if up else "stopping"
        self.bringup_error = ""
        self.manager_future = self.pool.submit(self.manager.request, up)

    def set_demo(self, up):
        if up:
            require(not self.external_demo(), "이미 실행 중인 데모 노드가 있습니다.")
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
            if self.output.demo_stream is not None:
                self.output.demo_stream.close()
            self.output.demo_stream = stream
            self.moveit_ready, self.demo_scan = False, 0
            self.demo_state, self.demo_error = "starting", ""
            self.robot_at = 0
            self.robot = {}
        else:
            require(self.cycle_future is None, "회차 종료 요청 처리 중입니다.")
            try:
                self.process.send_signal(signal.SIGINT)
            except ProcessLookupError:
                pass  # tick() reports the exit.
            self.demo_state = "stopping"
            self.demo_stop_at = time.monotonic()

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
        self.job.update(state="unconfirmed", detail=detail)
        self.response_deadline = None

    def cancel(self):
        self.cancel_requested = True
        if self.job["state"] == "unconfirmed" and self.handle is None:
            return
        if self.job["state"] != "cancelling":
            self.job.update(state="cancelling", detail="취소 요청 중 · 결과 대기")
            self.response_deadline = time.monotonic() + 15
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
        self.event(f"다음 회차 셀 {self.cells_wanted}개")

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
            self.response_deadline = time.monotonic() + 15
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
            elif response.status == self.goal_status.STATUS_SUCCEEDED:
                self.job.update(state="succeeded", detail=result.message or "액션 완료")
            elif response.status == self.goal_status.STATUS_ABORTED:
                self.job.update(state="failed", detail=result.message or "액션 실패")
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
        self.tick_manager(now)
        self.tick_controllers(now)
        if self.process is not None and self.process.poll() is not None:
            if self.busy():
                # No reply can come from a dead server: end the job and keep the lock for the operator.
                self.halted = True
                self.job.update(state="failed", detail="Full Demo가 종료되어 작업 정지 여부를 확인할 수 없습니다. "
                                "현장에서 로봇 정지를 확인한 뒤 웹 정지 잠금을 해제하세요.")
            self.goal_future = self.result_future = self.cancel_future = self.handle = None
            self.cycle_future = self.response_deadline = None
            clean_stop = self.demo_state == "stopping" and self.process.returncode in {0, -2, 130}
            self.demo_state = "off" if clean_stop else "failed"
            self.demo_error = "" if clean_stop else f"Full Demo 종료: {self.process.returncode}"
            self.process = None
            self.robot = {}  # The last status came from the dead node.
        if self.demo_state == "starting" and self.demo_ready_signals():
            self.demo_state = "running"
        if self.demo_state == "stopping" and now - self.demo_stop_at >= 20:
            self.demo_error = "Full Demo 종료 확인 지연 · Jetson 로그를 확인하세요."
        if self.goal_future is not None and self.goal_future.done():
            self.read_goal()
        if self.result_future is not None and self.result_future.done():
            self.read_result()
        if self.cancel_future is not None and self.cancel_future.done():
            future, self.cancel_future = self.cancel_future, None
            try:
                if not future.result().goals_canceling:
                    self.unconfirmed("취소 요청이 거절되었습니다. 최종 결과 대기 중")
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
