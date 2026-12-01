#!/usr/bin/env python3
"""Add runs from old handover_demo logs to demo_run_logger.py CSVs (offline, no ROS).

Old logs have no run-start line: each "Demo summary ... total X s" ends a run (one loop cycle
in l) that started X s earlier. Settings are not in the logs, so each log file gets the
--setting whose start time is the latest one at or before the log's start.
  backfill_runs.py --setting 1796083000:1.0,6.0,0.03,0.2,0.2 --setting ... [--apply]
Without --apply it writes to <out-dir>/backfill_preview; with it, the CSVs are merged in
place (copies kept as *.bak) and runs already present are skipped.
"""

import argparse
import csv
import glob
import os
import re
import shutil
import sys
from datetime import datetime

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from demo_run_logger import PICK_FIELD, PICK_RESULT, PICKS, RUNS, STEPS  # noqa: E402

LINE = re.compile(r"\[INFO\] \[(\d+\.\d+)\] \[(handover_demo|pick_moveit)\]: (.*)")
STEP = re.compile(r"^Step (\w+) done in ([\d.]+) s")
ROUND = re.compile(r"^(Round|Cycle) (\d+) done in ([\d.]+) s")
RESULT = re.compile(r"^Demo (SUCCEEDED|STOPPED): (.*)")
SUMMARY = re.compile(r"^Demo summary: rounds (\d+), cell section ([\d.]+) s, "
                     r"cup section ([\d.]+) s, total ([\d.]+) s")
PICK = re.compile(r"^pick timing: (.*)")
KEYS = ("override", "arm_max_jerk", "stopped_velocity", "pick_speed", "pick_accel")


def iso(stamp):
    return datetime.fromtimestamp(stamp).isoformat(timespec="seconds")


def lines(path, names=("handover_demo", "pick_moveit")):
    with open(path, errors="replace") as handle:
        for raw in handle:
            match = LINE.search(raw)
            if match and match[2] in names:
                yield float(match[1]), match[2], match[3]


def setting_for(start, settings):
    chosen = None
    for since, values in settings:
        if since <= start:
            chosen = values
    return chosen


def backfill(log_dir, settings, since, until):
    runs, steps, picks = [], [], []
    pick_lines = []
    for path in glob.glob(os.path.join(log_dir, "python3_*.log")):
        pick_lines += [(t, text) for t, name, text in lines(path, ("pick_moveit",))
                       if PICK.match(text)]
    for path in sorted(glob.glob(os.path.join(log_dir, "handover_demo_node_*.log"))):
        start_ms = int(re.search(r"_(\d+)\.log$", path)[1])
        if not since <= start_ms / 1000 < until:
            continue
        values = setting_for(start_ms / 1000, settings)
        if values is None:
            continue
        events = [(t, text) for t, _, text in lines(path)]
        for t, text in events:
            summary = SUMMARY.match(text)
            if not summary:
                continue
            begin = t - float(summary[4])
            near = [x for s, x in events if abs(s - t) <= 2.0]
            result = next((RESULT.match(x) for x in near if RESULT.match(x)), None)
            cycle = next((ROUND.match(x) for x in near
                          if ROUND.match(x) and ROUND.match(x)[1] == "Cycle"), None)
            command = "loop" if cycle else "start"
            run_id = datetime.fromtimestamp(begin).strftime("%Y%m%d-%H%M%S")
            run = {"run": run_id, "command": command, "started": iso(begin), "ended": iso(t),
                   "result": result[1] if result else "SUCCEEDED",
                   "detail": (result[2] if result else "loop cycle") + " [backfilled]",
                   "rounds": summary[1], "cell_s": summary[2], "cup_s": summary[3],
                   "total_s": summary[4], **dict(zip(KEYS, values))}
            total = 0.0
            for s, x in events:
                if not begin <= s <= t + 0.5:
                    continue
                if match := STEP.match(x):
                    total += float(match[2])
                    steps.append({"run": run_id, "command": command, "time": iso(s), "kind": "step",
                                  "step": match[1], "seconds": match[2]})
                elif (match := ROUND.match(x)) and (match[1] == "Round" or abs(s - t) <= 2.0):
                    # A Cycle line belongs to its own summary, not to the next cycle's window.
                    steps.append({"run": run_id, "command": command, "time": iso(s),
                                  "kind": match[1].lower(), "step": f"{match[1].upper()}_{match[2]}",
                                  "seconds": match[3]})
            run["steps_sum_s"] = f"{total:.2f}"
            runs.append(run)
            for s, x in pick_lines:
                if begin <= s <= t:
                    row = {"run": run_id, "time": iso(s), **dict(PICK_FIELD.findall(x))}
                    if match := PICK_RESULT.search(x):
                        row.update(result=match[1], code=match[2] or "")
                    picks.append(row)
    return runs, steps, picks


def read(path):
    if not os.path.exists(path):
        return []
    with open(path, newline="") as handle:
        return list(csv.DictReader(handle))


def write(path, rows, fields):
    with open(path, "w", newline="") as handle:
        out = csv.DictWriter(handle, fieldnames=fields)
        out.writeheader()
        for row in rows:
            out.writerow({k: row.get(k, "") for k in fields})


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--log-dir", default=os.path.expanduser("~/.ros/log"))
    parser.add_argument("--out-dir", default="/root/demo_runs")
    parser.add_argument("--setting", action="append", required=True,
                        help="EPOCH:override,max_jerk,stopped_velocity,pick_speed,pick_accel")
    parser.add_argument("--since", type=float, default=0, help="log start epoch, inclusive")
    parser.add_argument("--until", type=float, default=float("inf"), help="log start epoch, exclusive")
    parser.add_argument("--apply", action="store_true")
    args = parser.parse_args()
    settings = sorted((float(s.split(":")[0]), s.split(":")[1].split(",")) for s in args.setting)
    runs, steps, picks = backfill(args.log_dir, settings, args.since, args.until)
    names = {"runs.csv": RUNS, "steps.csv": STEPS, "picks.csv": PICKS}
    target = args.out_dir if args.apply else os.path.join(args.out_dir, "backfill_preview")
    os.makedirs(target, exist_ok=True)
    present = {r["run"] for r in read(os.path.join(args.out_dir, "runs.csv"))}
    new = {"runs.csv": [r for r in runs if r["run"] not in present],
           "steps.csv": [r for r in steps if r["run"] not in present],
           "picks.csv": [r for r in picks if r["run"] not in present]}
    for name, fields in names.items():
        source = os.path.join(args.out_dir, name)
        old = read(source)
        if args.apply and os.path.exists(source):
            shutil.copy2(source, source + ".bak")
        merged = old + new[name]
        # Stable sort by run id (start time) keeps each run's step order.
        merged.sort(key=lambda r: r.get("run", ""))
        write(os.path.join(target, name), merged, fields)
    print(f"{len(new['runs.csv'])} runs, {len(new['steps.csv'])} step rows, "
          f"{len(new['picks.csv'])} picks added -> {target}")


if __name__ == "__main__":
    main()
