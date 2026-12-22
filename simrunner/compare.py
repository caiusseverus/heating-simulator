"""Run variants of a scenario side by side and summarise the results.

Each run is a separate `python -m simrunner` process, so runs cannot affect one
another, and any of them can be repeated alone with --variant and --repeat.
"""

from __future__ import annotations

import csv
import json
import re
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
from typing import Any

METRICS = {
    "mean_abs_error_c": ("Mean error °C", 3),
    "within_band_percent": ("In band %", 1),
    "overshoot_c": ("Overshoot °C", 3),
    "energy_kwh": ("Energy kWh", 2),
    "actuator_changes": ("Changes", 0),
}


def compare(
    scenario: Path, variants: list[str | None], repeats: int, jobs: int, options: list[str],
    csv_file: Path | None, debug_folder: Path | None = None,
) -> list[dict[str, Any]]:
    """Run every variant `repeats` times and return one record per run."""
    planned = [(variant, repeat) for repeat in range(1, repeats + 1) for variant in variants]
    runs = {}
    with tempfile.TemporaryDirectory(prefix="simrunner_") as folder, ThreadPoolExecutor(jobs) as pool:

        def start(index: int) -> dict[str, Any]:
            variant, repeat = planned[index]
            command = [sys.executable, "-m", "simrunner", str(scenario), "--repeat", str(repeat), *options]
            if variant is not None:
                command.append(f"--variant={variant}")
            if csv_file:
                command += ["--csv", f"{folder}/{index}.csv"]
            if debug_folder:
                name = _folder_name(variants.index(variant) + 1, variant or scenario.stem)
                command += ["--debug", str(debug_folder / name / f"repeat-{repeat}")]
            done = subprocess.run(command, capture_output=True, text=True, check=False)
            record = {"variant": variant or scenario.stem, "repeat": repeat}
            if done.returncode:
                lines = done.stderr.strip().splitlines() or [f"exit code {done.returncode}"]
                return {**record, "error": lines[-1].removeprefix("Error: ")}
            return {**record, **json.loads(done.stdout)}

        futures = {pool.submit(start, index): index for index in range(len(planned))}
        try:
            for count, future in enumerate(as_completed(futures), 1):
                runs[futures[future]] = future.result()
                print(f"{count} of {len(planned)} runs finished", file=sys.stderr, flush=True)
        except BaseException:
            pool.shutdown(wait=False, cancel_futures=True)
            raise
        ordered = [runs[index] for index in range(len(planned))]
        if csv_file:
            _join_samples(Path(folder), ordered, csv_file)
    return ordered


def _folder_name(number: int, variant: str) -> str:
    """Return a name that is safe on any system. The number keeps similar names apart."""
    return f"{number}-{re.sub(r'[^\w.-]+', '-', variant).strip('-.')}"


def _join_samples(folder: Path, runs: list[dict[str, Any]], csv_file: Path) -> None:
    """Write the samples of all runs to one file."""
    with csv_file.open("w", newline="") as output:
        writer = None
        for index, run in enumerate(runs):
            if "error" in run:
                continue
            with (folder / f"{index}.csv").open(newline="") as samples:
                for row in csv.DictReader(samples):
                    row = {"variant": run["variant"], "repeat": run["repeat"], **row}
                    if writer is None:
                        writer = csv.DictWriter(output, row)
                        writer.writeheader()
                    writer.writerow(row)


def summarise(runs: list[dict[str, Any]]) -> dict[str, dict[str, Any]]:
    """Return the mean, lowest and highest of each score, by variant."""
    summary: dict[str, dict[str, Any]] = {}
    for name in dict.fromkeys(run["variant"] for run in runs):
        good = [run for run in runs if run["variant"] == name and "error" not in run]
        summary[name] = {"runs": len(good)}
        for metric in METRICS:
            values = [run[metric] for run in good if run[metric] is not None]
            summary[name][metric] = (
                {"mean": sum(values) / len(values), "min": min(values), "max": max(values)} if values else None
            )
    return summary


def table(summary: dict[str, dict[str, Any]]) -> str:
    """Format a summary as text, with the range of each score in brackets."""
    lines = [["Variant", "Runs", *(title for title, _ in METRICS.values())]]
    for name, scores in summary.items():
        cells = [name, str(scores["runs"])]
        for metric, (_, places) in METRICS.items():
            value = scores[metric]
            if value is None:
                cells.append("-")
                continue
            mean, low, high = (f"{value[key]:.{places}f}" for key in ("mean", "min", "max"))
            cells.append(mean if scores["runs"] == 1 else f"{mean} ({low} to {high})")
        lines.append(cells)
    widths = [max(map(len, column)) for column in zip(*lines, strict=True)]
    return "\n".join(
        "  ".join(cell.ljust(width) for cell, width in zip(line, widths, strict=True)).rstrip() for line in lines
    )
