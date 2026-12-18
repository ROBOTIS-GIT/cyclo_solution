#!/usr/bin/env python3
"""Switch the desk-height and basket-tape values (host side, edits files only).

  python3 tools/set_desk.py --check               # which desk / tape state each value matches
  python3 tools/set_desk.py 72 --dry-run          # show the changes, write nothing
  python3 tools/set_desk.py 72                    # desk only; then run the printed docker cp commands
  python3 tools/set_desk.py 74.5 --tape on        # desk and basket tape together
  python3 tools/set_desk.py --tape off            # tape only
"""
import argparse
import re
import sys
from pathlib import Path

DESKS = {"72": 0.720, "74.5": 0.745}  # tape-measured top in base_link [m]
REF_DESK = "72"  # desk values below are written for this desk
TAPE_STATES = ("off", "on")  # 2 mm tape on the basket floor
NUM = r"-?\d+\.\d+"


class Entry:
    """One switchable value. The regex has a named group `v`; `comments` maps state -> text after '#'."""

    def __init__(self, axis, path, pattern, values, count=1, comments=None):
        self.axis, self.path, self.regex, self.count = axis, path, re.compile(pattern), count
        self.values = values  # state -> value
        self.comments = comments or {}

    def state_of(self, text):
        """State whose value equals `text`, or None."""
        for state, value in self.values.items():
            if abs(float(text) - value) < 1e-6:
                return state
        return None


def desk(path, pattern, base, **kw):
    return Entry("desk", path, pattern, {k: base + z - DESKS[REF_DESK] for k, z in DESKS.items()}, **kw)


def tape(path, pattern, off, **kw):
    return Entry("tape", path, pattern, {"off": off, "on": off + 0.002}, **kw)


HANDOVER_Z = rf"^\s+- (?P<v>{NUM})(\s+#.*)?$"
HANDOVER_NOTE = {k: f"desk {k} cm, tools/set_desk.py" for k in DESKS}
TABLE_NOTE = {k: f"tape-measured top in base_link (desk {k} cm, tools/set_desk.py)" for k in DESKS}
GRASP = "modules/dynamixel_pick/ffw_grasp/config/dynamixel_top_grasp.yaml"
HYBRID = "modules/dynamixel_pick/ffw_vision/config/dynamixel_basket_hybrid.yaml"

ENTRIES = [
    desk("config/demo.yaml", rf"^\s+(?P<v>{NUM}), 0\.69, 0\.0\]\s*$", -0.100),
    desk("scripts/initial_pose_check.py", rf"^INITIAL_LIFT = (?P<v>{NUM})\s*$", -0.100),
    desk("test/test_initial_pose_check.py", rf"^def state\(.*lift=(?P<v>{NUM}),", -0.100),
    desk("scripts/wrist_table_init.py", rf'p\("table_z", (?P<v>{NUM})\)', 0.720, comments=TABLE_NOTE),
    desk("launch/perception_test.launch.py", rf'^\s+"table_z": "(?P<v>{NUM})"', 0.725),
    desk("scripts/wrist_cup_init.py", rf'declare_parameter\("table_z", (?P<v>{NUM})\)', 0.725),
    desk("scripts/wrist_basket_init.py", rf'"guide_target", \[0\.445, -0\.227, (?P<v>{NUM}), ', 0.724),
    # menu 7 right insert and menu 9 right retreat
    desk("config/handover.yaml", HANDOVER_Z, 0.988, count=2, comments=HANDOVER_NOTE),
    # menu 7 left retreat and menu 9 left insert
    desk("config/handover.yaml", HANDOVER_Z, 0.939235, count=2, comments=HANDOVER_NOTE),
    tape(GRASP, rf"^\s+standing_min_height: (?P<v>{NUM})", 0.042, comments={
        "off": "pose from the median top height (same as ffw_vision's value)",
        "on": "pose from the median top height (same as ffw_vision's value); +2 mm basket tape (2026-12-04)"}),
    tape(GRASP, rf"^\s+floor_height: (?P<v>{NUM})", 0.005),
    tape(GRASP, rf"^\s+basket_height: (?P<v>{NUM})", 0.035),
    tape(GRASP, rf"^\s+basket_wall_height: (?P<v>{NUM})", 0.035),
    tape(GRASP, rf"^\s+basket_slope_height: (?P<v>{NUM})", 0.025),
    tape(HYBRID, rf"^\s+standing_min_height: (?P<v>{NUM})", 0.042, comments={
        "off": "lying 28-39 mm, standing 44-53 mm above the table",
        "on": "lying 30-41 mm, standing 46-55 mm above the table (2 mm basket tape, 2026-12-04)"}),
]


def fmt(x):
    s = f"{x:.6f}".rstrip("0")  # keep at least 3 decimals
    return s + "0" * (3 - len(s.split(".")[1]))


def rewrite(entry, line, m, state):
    new = line[:m.start("v")] + fmt(entry.values[state]) + line[m.end("v"):]
    note = entry.comments.get(state)
    if note and "#" in new:
        new = new[:new.index("#")] + "# " + note
    elif note and entry.path.endswith(".py"):
        new = new.rstrip() + "  # " + note
    return new if new.endswith("\n") else new + "\n"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("desk", nargs="?", choices=list(DESKS), help="desk height in cm")
    ap.add_argument("--tape", choices=TAPE_STATES, help="2 mm basket tape")
    ap.add_argument("--check", action="store_true", help="report the current state, write nothing")
    ap.add_argument("--dry-run", action="store_true", help="show the changes, write nothing")
    ap.add_argument("--root", default=str(Path(__file__).resolve().parent.parent), help="repo root")
    args = ap.parse_args()
    if not args.check and not args.desk and not args.tape:
        ap.error("give a desk height, --tape on|off, or --check")
    root = Path(args.root)
    wanted = {"desk": args.desk, "tape": args.tape}

    # edits are collected first so a failure writes nothing
    files, report, errors, changed = {}, [], [], set()
    for e in ENTRIES:
        if not args.check and not wanted[e.axis]:
            continue
        if e.path not in files:
            files[e.path] = (root / e.path).read_text().splitlines(keepends=True)
        lines = files[e.path]
        found = []
        for i, line in enumerate(lines):
            m = e.regex.search(line)
            if m and e.state_of(m.group("v")):
                found.append((i, m))
        if len(found) != e.count:
            errors.append(f"{e.path}: expected {e.count} {e.axis} line(s) at a known value, found {len(found)}")
            continue
        for i, m in found:
            report.append((e.axis, e.path, i + 1, e.state_of(m.group("v"))))
            if not args.check:
                lines[i] = rewrite(e, lines[i], m, wanted[e.axis])
                changed.add(e.path)

    if errors:
        print("\n".join("ERROR " + x for x in errors), file=sys.stderr)
        return 1

    for axis, path, ln, state in report:
        print(f"{path}:{ln}  {axis} {state}")
    if args.check:
        mixed = False
        for axis, unit in (("desk", " cm"), ("tape", "")):
            states = {s for a, _, _, s in report if a == axis}
            mixed |= len(states) > 1
            print(f"{axis}: " + (f"{states.pop()}{unit}" if len(states) == 1 else f"MIXED {sorted(states)}"))
        return 2 if mixed else 0
    if not args.dry_run:
        for rel in changed:
            (root / rel).write_text("".join(files[rel]))
    what = ", ".join(f"{k} {v}" for k, v in wanted.items() if v)
    print(f"\n{'would set' if args.dry_run else 'set'} {what} in {len(changed)} files")
    return 0


if __name__ == "__main__":
    sys.exit(main())
