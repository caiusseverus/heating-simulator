"""Run a scenario, or compare its variants, faster than real time."""

from __future__ import annotations

import argparse
import csv
import json
import os
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import Any
from zoneinfo import ZoneInfo

from .clock import SimClock
from .compare import compare, summarise, table
from .scenario import ScenarioError, load, seconds, select, variant_names
from .score import score


def _count(text: str) -> int:
    if (value := int(text)) < 1:
        raise argparse.ArgumentTypeError("must be at least 1")
    return value


def _arguments() -> argparse.Namespace:
    parser = argparse.ArgumentParser(prog="simrunner", description=__doc__)
    parser.add_argument("scenario", type=Path)
    parser.add_argument("--csv", type=Path, help="write the samples to this file")
    parser.add_argument("--debug", type=Path, metavar="FOLDER", help="write every state and the debug log here")
    parser.add_argument("--json", action="store_true", help="print a comparison as JSON instead of a table")
    parser.add_argument("--repeats", type=_count, help="runs of each variant (default 3)")
    parser.add_argument("--jobs", type=_count, default=max(1, (os.cpu_count() or 2) // 2), help="runs at once")
    parser.add_argument("--variant", help="run only this variant, once")
    parser.add_argument("--repeat", type=_count, default=1, help="which repeat to run, when running once")
    parser.add_argument("--real-time", action="store_true", help="do not speed up the clock")
    parser.add_argument("--low-priority", action="store_true", help="give way to other programs")
    parser.add_argument("--attributes", action="store_true", help="include the final climate attributes")
    return parser.parse_args()


def _run_once(args: argparse.Namespace, scenario: dict[str, Any]) -> int:
    scenario = select(scenario, args.variant)
    after, duration = seconds(scenario.get("score_after", 0)), seconds(scenario["duration"])
    if after >= duration:
        raise ScenarioError("score_after must be less than duration")
    # Each repeat has its own sensor noise and timer lateness, shared by all variants.
    scenario["seed"] = scenario.get("seed", 0) + args.repeat - 1
    zone = ZoneInfo(scenario.get("time_zone", "Europe/London"))
    start = datetime.fromisoformat(str(scenario.get("start", "2026-01-05 00:00"))).replace(tzinfo=zone)

    wall = time.perf_counter()
    clock = SimClock(start, args.real_time, scenario["seed"])
    clock.install()
    from .engine import run  # noqa: PLC0415 - must follow the clock

    result = run(scenario, args.scenario.resolve().parent, clock, args.debug)
    rows = result["rows"]
    if args.csv:
        with args.csv.open("w", newline="") as file:
            writer = csv.DictWriter(file, rows[0])
            writer.writeheader()
            writer.writerows(rows)
    summary = {
        "scenario": args.scenario.stem,
        "simulated_h": round(rows[-1]["elapsed_s"] / 3600, 3),
        "took_s": round(time.perf_counter() - wall, 1),
        **score(rows, after),
    }
    if args.attributes:
        summary["climate_attributes"] = result["climate_attributes"]
    print(json.dumps(summary, indent=2, default=str))
    return 0


def _compare(args: argparse.Namespace, scenario: dict[str, Any]) -> int:
    options = [flag for flag, on in (("--real-time", args.real_time), ("--attributes", args.attributes)) if on]
    variants = variant_names(scenario) or [None]
    runs = compare(args.scenario, variants, args.repeats or 3, args.jobs, options, args.csv, args.debug)
    summary = summarise(runs)
    print(json.dumps({"summary": summary, "runs": runs}, indent=2) if args.json else table(summary))
    failed = [run for run in runs if "error" in run]
    for run in failed:
        print(f"{run['variant']}, repeat {run['repeat']} failed: {run['error']}", file=sys.stderr)
    return 1 if failed else 0


def main() -> int:
    args = _arguments()
    if os.environ.get("PYTHONHASHSEED") != "0":
        # Set order depends on the hash seed, and can change the order of events.
        os.environ["PYTHONHASHSEED"] = "0"
        os.execv(sys.executable, [sys.executable, "-m", "simrunner", *sys.argv[1:]])
    if args.low_priority:
        os.nice(10)  # the runs of a comparison inherit this
    sys.dont_write_bytecode = True  # leave the tested integrations' folders untouched
    try:
        scenario = load(args.scenario)
        if args.variant is None and (variant_names(scenario) or args.repeats):
            return _compare(args, scenario)
        return _run_once(args, scenario)
    except ScenarioError as err:
        print(f"Error: {err}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130


if __name__ == "__main__":
    sys.exit(main())
