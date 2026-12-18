#!/usr/bin/env python3
"""Append every d/l run's step times, pick timings and trajectory limits to CSV files (read-only).

Subscribes only: /rosout (handover_demo and pick_moveit lines) and
/handover_demo/planned_trajectory. Writes <out_dir>/runs.csv, steps.csv and picks.csv.
Summarize with tools/summarize_runs.py; <out_dir>/plots is redrawn after each run.
"""

import csv
import os
import re
import subprocess
import sys
import time
from datetime import datetime

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rcl_interfaces.msg import Log
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from trajectory_msgs.msg import JointTrajectory

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from trajectory_limits import analyze, load_limits, verdict  # noqa: E402

COMMAND = re.compile(r"^Demo command (\w+) accepted")
STEP = re.compile(r"^Step (\w+) done in ([\d.]+) s")
ROUND = re.compile(r"^(Round|Cycle) (\d+) done in ([\d.]+) s")
RESULT = re.compile(r"^Demo (SUCCEEDED|STOPPED): (.*)")
SUMMARY = re.compile(r"^Demo summary: rounds (\d+), cell section ([\d.]+) s, "
                     r"cup section ([\d.]+) s, total ([\d.]+) s")
PICK = re.compile(r"^pick timing: (.*)")
PICK_FIELD = re.compile(r"(init|plan|wait|search|hold|open|approach|close|lift|other|total) ([\d.]+)")
PICK_RESULT = re.compile(r"result ([\w ]+?)(?:, code (\w+))?$")

RUNS = ["run", "command", "started", "ended", "result", "detail", "rounds", "cell_s", "cup_s",
        "total_s", "steps_sum_s", "override", "arm_max_jerk", "stopped_velocity", "pick_speed",
        "pick_accel", "arm_max_accel"]
OLD_RUN_DEFAULTS = {"arm_max_accel": 3.0}  # Runs logged before the column existed.
STEPS = ["run", "command", "time", "kind", "step", "seconds", "traj_s", "joint", "v_pct", "a_pct",
         "jerk_pct", "jerk_share", "accel_share", "cruise_share", "verdict"]
PICKS = ["run", "time", "init", "plan", "wait", "search", "hold", "open", "approach", "close",
         "lift", "other", "total", "result", "code"]
FINALIZE_AFTER = 5.0  # s after the result line, if the summary line never comes


def share(package, path):
    try:
        return os.path.join(get_package_share_directory(package), path)
    except Exception:  # Package not installed (e.g. ffw_pick without the pick venv).
        return ""


def read_yaml(path):
    try:
        with open(path) as handle:
            return yaml.safe_load(handle) or {}
    except (OSError, yaml.YAMLError):
        return {}


def upgrade(path, fields, defaults):
    """Rewrite an older CSV with the current columns; missing values come from defaults."""
    with open(path, newline="") as handle:
        rows = list(csv.DictReader(handle))
        handle.seek(0)
        header = next(csv.reader(handle), [])
    if header == fields:
        return
    with open(path, "w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        for row in rows:
            writer.writerow({k: row.get(k) or defaults.get(k, "") for k in fields})


class Writer:
    def __init__(self, path, fields, defaults=None):
        self.fields = fields
        new = not os.path.exists(path) or os.path.getsize(path) == 0
        if not new:
            upgrade(path, fields, defaults or {})
        self.handle = open(path, "a", newline="")
        self.csv = csv.DictWriter(self.handle, fieldnames=fields)
        if new:
            self.csv.writeheader()
            self.handle.flush()

    def write(self, row):
        self.csv.writerow({k: row.get(k, "") for k in self.fields})
        self.handle.flush()


class DemoRunLogger(Node):
    def __init__(self):
        super().__init__("demo_run_logger")
        self.out_dir = self.declare_parameter("out_dir", "/root/demo_runs").value
        self.limits_file = self.declare_parameter(
            "limits_file", share("demo_1f", "config/sg2_joint_limits.yaml")).value
        self.speeds_file = self.declare_parameter(
            "speeds_file", share("demo_1f", "config/speeds.yaml")).value
        self.handover_file = self.declare_parameter(
            "handover_file", share("demo_1f", "config/handover.yaml")).value
        self.pick_file = self.declare_parameter(
            "pick_file", share("ffw_pick", "config/pick.yaml")).value
        os.makedirs(self.out_dir, exist_ok=True)
        self.runs = Writer(os.path.join(self.out_dir, "runs.csv"), RUNS, OLD_RUN_DEFAULTS)
        self.steps = Writer(os.path.join(self.out_dir, "steps.csv"), STEPS)
        self.picks = Writer(os.path.join(self.out_dir, "picks.csv"), PICKS)
        self.run = None
        self.trajectories = []  # [received, analysis or None, used]
        self.create_subscription(Log, "/rosout", self.on_log,
                                 QoSProfile(depth=1000, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(JointTrajectory, "/handover_demo/planned_trajectory",
                                 self.on_trajectory,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        self.create_timer(1.0, self.on_timer)
        self.get_logger().info(f"Logging demo runs to {self.out_dir}")

    def snapshot(self):
        speeds = read_yaml(self.speeds_file).get("handover_demo", {}).get("ros__parameters", {})
        handover = read_yaml(self.handover_file).get("handover_demo", {}).get("ros__parameters", {})
        limits = read_yaml(self.limits_file).get("joint_limits", {})
        pick = read_yaml(self.pick_file).get("/**", {}).get("ros__parameters", {})
        return {"override": speeds.get("speeds", {}).get("override", ""),
                "arm_max_jerk": limits.get("arm_r_joint1", {}).get("max_jerk", ""),
                "stopped_velocity": handover.get("stopped_velocity", ""),
                "pick_speed": pick.get("speed", ""), "pick_accel": pick.get("accel", ""),
                "arm_max_accel": limits.get("arm_r_joint1", {}).get("max_acceleration", "")}

    def on_trajectory(self, msg):
        try:
            result = analyze(msg, load_limits(self.limits_file))
        except Exception as error:  # Never stop logging over one odd trajectory.
            self.get_logger().warn(f"Trajectory not analyzed: {error}")
            result = None
        now = time.time()
        self.trajectories = [t for t in self.trajectories if now - t[0] < 120] + [[now, result, False]]

    def on_log(self, msg):
        text = msg.msg
        stamp = msg.stamp.sec + msg.stamp.nanosec * 1e-9
        if msg.name == "pick_moveit":
            match = PICK.match(text)
            if match:
                self.on_pick(stamp, match[1])
            return
        if msg.name != "handover_demo":
            return
        if match := COMMAND.match(text):
            self.finalize("interrupted")
            self.start(stamp, match[1])
        elif match := STEP.match(text):
            self.on_step(stamp, match[1], float(match[2]))
        elif match := ROUND.match(text):
            self.write_step(stamp, match[1].lower(), f"{match[1].upper()}_{match[2]}", float(match[3]))
        elif match := RESULT.match(text):
            if self.run:
                self.run.update(result=match[1], detail=match[2], ended=self.iso(stamp))
                self.run["result_at"] = time.time()
        elif match := SUMMARY.match(text):
            if self.run:
                self.run.update(rounds=match[1], cell_s=match[2], cup_s=match[3], total_s=match[4])
                if self.run.get("result"):
                    self.finalize()

    @staticmethod
    def iso(stamp):
        return datetime.fromtimestamp(stamp).isoformat(timespec="seconds")

    def start(self, stamp, command):
        self.run = {"run": datetime.fromtimestamp(stamp).strftime("%Y%m%d-%H%M%S"), "command": command,
                    "started": self.iso(stamp), "steps_sum": 0.0, **self.snapshot()}
        self.get_logger().info(f"Run {self.run['run']} ({command})")

    def finalize(self, result=None):
        if not self.run:
            return
        if result and not self.run.get("result"):
            self.run["result"] = result
        self.run["steps_sum_s"] = f"{self.run['steps_sum']:.2f}"
        self.runs.write(self.run)
        self.get_logger().info(f"Run {self.run['run']} written: {self.run.get('result')}, "
                               f"steps {self.run['steps_sum_s']} s")
        self.run = None
        # Redraw the plots in the background; a plotting error never stops logging.
        plot = os.path.join(os.path.dirname(os.path.abspath(__file__)), "plot_runs.py")
        subprocess.Popen([sys.executable, plot, "--dir", self.out_dir],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def on_timer(self):
        if self.run and self.run.get("result_at") and time.time() - self.run["result_at"] > FINALIZE_AFTER:
            self.finalize()

    def on_step(self, stamp, name, seconds):
        # The trajectory is published right before execution: earliest unused one inside the step.
        row = {}
        for entry in self.trajectories:
            received, result, used = entry
            if not used and stamp - seconds - 0.5 <= received <= stamp:
                entry[2] = True
                if result:
                    s = result["share"]
                    row = {"traj_s": f"{result['duration']:.2f}", "joint": result["joint"],
                           "v_pct": f"{result['v'] / result['v_lim'] * 100:.0f}",
                           "a_pct": f"{result['a'] / result['a_lim'] * 100:.0f}",
                           "jerk_pct": f"{result['j'] / result['jerk_cap'] * 100:.0f}",
                           "jerk_share": f"{s['jerk']:.0f}", "accel_share": f"{s['accel']:.0f}",
                           "cruise_share": f"{s['cruise']:.0f}", "verdict": verdict(result)}
                break
        if self.run:
            self.run["steps_sum"] += seconds
        self.write_step(stamp, "step", name, seconds, row)

    def write_step(self, stamp, kind, name, seconds, extra=None):
        self.steps.write({"run": self.run["run"] if self.run else "", "time": self.iso(stamp),
                          "command": self.run["command"] if self.run else "manual",
                          "kind": kind, "step": name, "seconds": f"{seconds:.2f}", **(extra or {})})

    def on_pick(self, stamp, text):
        row = {"run": self.run["run"] if self.run else "", "time": self.iso(stamp)}
        row.update(PICK_FIELD.findall(text))
        if match := PICK_RESULT.search(text):
            row.update(result=match[1], code=match[2] or "")
        self.picks.write(row)


def main():
    rclpy.init()
    node = DemoRunLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.finalize("logger stopped")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
