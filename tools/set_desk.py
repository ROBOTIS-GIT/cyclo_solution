#!/usr/bin/env python3
"""Switch the desk-height and basket-tape values (run in the demo container, then restart full_demo).

  python3 tools/set_desk.py --check               # which desk / tape state each value matches
  python3 tools/set_desk.py 72 --dry-run          # show the changes, write nothing
  python3 tools/set_desk.py 72                    # desk only (65.0 ~ 85.0 cm)
  python3 tools/set_desk.py 74.5 --tape on        # desk and basket tape together
  python3 tools/set_desk.py --tape off            # tape only
"""
import argparse
import re
import sys
from pathlib import Path

REF_DESK_CM = 72.0  # tape-measured top in base_link [cm] for base values below
MIN_DESK_CM = 65.0
MAX_DESK_CM = 85.0
TAPE_STATES = ("off", "on")  # 2 mm tape on the basket floor
NUM = r"-?\d+\.\d+"


def format_cm(desk_cm):
    val = round(float(desk_cm), 2)
    return f"{int(val)}" if abs(val - round(val)) < 1e-6 else f"{val:g}"


class Entry:
    """One switchable value. The regex has a named group `v`; `comment_fn` formats text after '#'."""

    def __init__(self, axis, path, pattern, base, count=1, comment_fn=None, tape_on=None):
        self.axis, self.path, self.regex, self.count = axis, path, re.compile(pattern), count
        self.base = base
        self.tape_on = tape_on
        self.comment_fn = comment_fn

    def value_for(self, state):
        if self.axis == "desk":
            return self.base + (float(state) - REF_DESK_CM) / 100.0
        return self.tape_on if state == "on" else self.base

    def state_of(self, text, match=None):
        val = float(text)
        if self.axis == "desk":
            cm = round((val - self.base) * 100.0 + REF_DESK_CM, 2)
            if match is not None and "cm" in match.groupdict() and match.group("cm"):
                if abs(cm - float(match.group("cm"))) > 0.05:
                    return None
            if MIN_DESK_CM - 0.01 <= cm <= MAX_DESK_CM + 0.01:
                return format_cm(cm)
            return None
        if abs(val - self.base) < 1e-6:
            return "off"
        if self.tape_on is not None and abs(val - self.tape_on) < 1e-6:
            return "on"
        return None


def desk(path, pattern, base, comment_fn=None, count=1):
    return Entry("desk", path, pattern, base, count=count, comment_fn=comment_fn)


def tape(path, pattern, off, comments=None):
    comment_fn = (lambda st: comments.get(st)) if comments else None
    return Entry("tape", path, pattern, off, tape_on=off + 0.002, comment_fn=comment_fn)


HANDOVER_Z = rf"^\s+- (?P<v>{NUM})\s+#\s*desk\s+(?P<cm>\d+(?:\.\d+)?)\s*cm,\s*tools/set_desk\.py\s*$"
HANDOVER_NOTE = lambda cm: f"desk {format_cm(cm)} cm, tools/set_desk.py"
TABLE_NOTE = lambda cm: f"tape-measured top in base_link (desk {format_cm(cm)} cm, tools/set_desk.py)"
GRASP = "modules/dynamixel_pick/ffw_grasp/config/dynamixel_top_grasp.yaml"
HYBRID = "modules/dynamixel_pick/ffw_vision/config/dynamixel_basket_hybrid.yaml"

ENTRIES = [
    # initial_pose and recovery_pose lift_joint in config/demo.yaml
    desk("config/demo.yaml", rf"^\s+(?P<v>{NUM}), 0\.69, 0\.0\]\s*$", -0.100, count=2),
    desk("scripts/initial_pose_check.py", rf"^INITIAL_LIFT = (?P<v>{NUM})\s*$", -0.100),
    desk("test/test_initial_pose_check.py", rf"^def state\(.*lift=(?P<v>{NUM}),", -0.100),
    desk("scripts/wrist_table_init.py", rf'p\("table_z", (?P<v>{NUM})\)', 0.720, comment_fn=TABLE_NOTE),
    desk("launch/perception_test.launch.py", rf'^\s+"table_z": "(?P<v>{NUM})"', 0.725),
    desk("scripts/wrist_cup_init.py", rf'declare_parameter\("table_z", (?P<v>{NUM})\)', 0.725),
    desk("scripts/wrist_basket_init.py", rf'"guide_target", \[0\.445, -0\.227, (?P<v>{NUM}), ', 0.724),
    # menu 7 right insert and menu 9 right retreat
    desk("config/handover.yaml", HANDOVER_Z, 0.988, count=2, comment_fn=HANDOVER_NOTE),
    # menu 7 left retreat and menu 9 left insert
    desk("config/handover.yaml", HANDOVER_Z, 0.939235, count=2, comment_fn=HANDOVER_NOTE),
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
    new = line[:m.start("v")] + fmt(entry.value_for(state)) + line[m.end("v"):]
    note = entry.comment_fn(state) if entry.comment_fn else None
    if note and "#" in new:
        new = new[:new.index("#")] + "# " + note
    elif note and entry.path.endswith(".py"):
        new = new.rstrip() + "  # " + note
    return new if new.endswith("\n") else new + "\n"


def run_desk_config(root, desk_cm=None, tape_state=None, check_only=False, dry_run=False):
    """Inspect or update desk-height and basket-tape settings across the repo."""
    root = Path(root)
    wanted = {
        "desk": format_cm(desk_cm) if desk_cm is not None else None,
        "tape": tape_state,
    }
    if wanted["desk"] is not None:
        val = float(wanted["desk"])
        if not (MIN_DESK_CM <= val <= MAX_DESK_CM):
            raise ValueError(f"책상 높이는 {MIN_DESK_CM:.1f} ~ {MAX_DESK_CM:.1f} cm 범위여야 합니다.")
    if wanted["tape"] is not None and wanted["tape"] not in TAPE_STATES:
        raise ValueError(f"tape 값은 {TAPE_STATES} 중 하나여야 합니다.")

    files, report, errors, changed = {}, [], [], set()
    for e in ENTRIES:
        if not check_only and not wanted[e.axis]:
            continue
        if e.path not in files:
            target = root / e.path
            if not target.exists():
                errors.append(f"{e.path}: file not found")
                continue
            files[e.path] = target.read_text().splitlines(keepends=True)
        lines = files[e.path]
        found = []
        for i, line in enumerate(lines):
            m = e.regex.search(line)
            if m and e.state_of(m.group("v"), m) is not None:
                found.append((i, m))
        if len(found) != e.count:
            errors.append(f"{e.path}: expected {e.count} {e.axis} line(s) at a known value, found {len(found)}")
            continue
        for i, m in found:
            report.append((e.axis, e.path, i + 1, e.state_of(m.group("v"), m)))
            if not check_only:
                lines[i] = rewrite(e, lines[i], m, wanted[e.axis])
                changed.add(e.path)

    if errors:
        raise RuntimeError("\n".join(errors))

    if not check_only and not dry_run:
        for rel in changed:
            (root / rel).write_text("".join(files[rel]))

    desk_states = sorted({s for a, _, _, s in report if a == "desk"})
    tape_states = sorted({s for a, _, _, s in report if a == "tape"})
    current_desk = float(desk_states[0]) if len(desk_states) == 1 else None
    if not check_only and wanted["desk"] is not None:
        current_desk = float(wanted["desk"])
    current_tape = tape_states[0] if len(tape_states) == 1 else None
    if not check_only and wanted["tape"] is not None:
        current_tape = wanted["tape"]
    return {
        "desk_cm": current_desk,
        "desk_mixed": len(desk_states) > 1,
        "desk_states": desk_states,
        "tape": current_tape,
        "tape_mixed": len(tape_states) > 1,
        "lift_joint": round(-0.100 + (current_desk - REF_DESK_CM) / 100.0, 4) if current_desk is not None else None,
        "table_z": round(current_desk / 100.0, 4) if current_desk is not None else None,
        "changed_files": sorted(changed),
        "report": report,
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument("desk", nargs="?", type=float, help=f"desk height in cm ({MIN_DESK_CM:g}~{MAX_DESK_CM:g})")
    ap.add_argument("--tape", choices=TAPE_STATES, help="2 mm basket tape")
    ap.add_argument("--check", action="store_true", help="report the current state, write nothing")
    ap.add_argument("--dry-run", action="store_true", help="show the changes, write nothing")
    ap.add_argument("--root", default=str(Path(__file__).resolve().parent.parent), help="repo root")
    args = ap.parse_args()
    if not args.check and args.desk is None and not args.tape:
        ap.error("give a desk height, --tape on|off, or --check")
    try:
        res = run_desk_config(
            args.root, desk_cm=args.desk, tape_state=args.tape,
            check_only=args.check, dry_run=args.dry_run,
        )
    except (ValueError, RuntimeError) as error:
        for line in str(error).splitlines():
            print("ERROR " + line, file=sys.stderr)
        return 1

    for axis, path, ln, state in res["report"]:
        print(f"{path}:{ln}  {axis} {state}")
    if args.check:
        mixed = res["desk_mixed"] or res["tape_mixed"]
        desk_label = f"{format_cm(res['desk_cm'])} cm" if res["desk_cm"] is not None else f"MIXED {res['desk_states']}"
        tape_label = res["tape"] if res["tape"] is not None else "MIXED"
        print(f"desk: {desk_label}")
        print(f"tape: {tape_label}")
        return 2 if mixed else 0
    parts = []
    if args.desk is not None:
        parts.append(f"desk {format_cm(args.desk)}")
    if args.tape:
        parts.append(f"tape {args.tape}")
    print(f"\n{'would set' if args.dry_run else 'set'} {', '.join(parts)} in {len(res['changed_files'])} files")
    return 0


if __name__ == "__main__":
    sys.exit(main())
