"""Summarise how well a run kept the room at its target."""

from __future__ import annotations

from typing import Any

BAND = 0.5  # °C either side of the target


def score(rows: list[dict[str, Any]], after: float = 0) -> dict[str, float | None]:
    """Score samples that have a target, using the true room temperature.

    Samples before `after` seconds are not scored. Overshoot counts once the room
    has warmed up to its target from below, whether the target was raised or
    lowered. A room that cools down to a lower target has not overshot it.
    """
    errors = []
    overshoot = 0.0
    previous = None
    reached = False
    for row in rows:
        target = row["target"]
        if target is None:
            continue
        error = row["room_true"] - target
        if target != previous:
            previous, reached, rising = target, False, error < 0
        reached = reached or (rising and error >= 0)
        if row["elapsed_s"] < after:
            continue
        errors.append(error)
        if reached:
            overshoot = max(overshoot, error)
    before = [row for row in rows if row["elapsed_s"] <= after] if after else []
    totals = {
        key: round(rows[-1][key] - (before[-1][key] if before else 0), 3)
        for key in ("energy_kwh", "actuator_changes")
    }
    if not errors:
        return {"mean_abs_error_c": None, "within_band_percent": None, "overshoot_c": None, **totals}
    return {
        "mean_abs_error_c": round(sum(map(abs, errors)) / len(errors), 3),
        "within_band_percent": round(100 * sum(abs(e) <= BAND for e in errors) / len(errors), 1),
        "overshoot_c": round(overshoot, 3),
        **totals,
    }
