"""Find a simulated room that responds like a real one, from its history.

The history is the heat from an electric heater, the outdoor temperature and the
room temperature. The room is the one in R2C2ThermalModel: air, walls and a heater
that may be slow to warm up. An exact copy is not possible, because sun, people and
neighbouring rooms are not recorded. So the result comes with a verdict, and with a
lighter and a heavier room where the history does not settle the question.

docs/room-copy.md explains the method and its limits. This module uses no Home
Assistant code.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, field, replace
from datetime import datetime, tzinfo
from typing import Any

try:
    from . import const as c, profiles
except ImportError:  # used outside Home Assistant
    import const as c
    import profiles

HOUR = 3600.0

GOOD, ROUGH, UNUSABLE = "good", "rough", "not_usable"

# What the history must contain.
MIN_HOURS = 36.0
MIN_SEGMENT = 6.0  # h without a gap
MIN_FULL_POWER = 1.0  # h, or as much energy in shorter pulses
MIN_OFF = 8.0  # h with the heater off

# A room that warms this much in an hour with the heater off has another heat source.
OTHER_HEAT_RISE = 0.6  # °C
HEATER_REST = 2.0  # h since the heater was last on

# Errors that build up over longer than this come from heat nobody recorded, not from
# the room's own response, so they are filtered out before the fit.
DRIFT_TIME = 5 * HOUR

# Temperatures are compared as averages over this time. A sensor that rounds to 0.1 °C
# flickers between two values, which would count for too much minute by minute.
COMPARED = 600.0  # s

SAME_FIT = 1.05  # fits with errors within 5% of the best explain the history equally well
SAME_ROOM = 0.10  # rooms that behave this alike are given as one
ROUGH_SPREAD = 0.25  # between the likely room and the lighter or heavier one
# Heat each day seems to have had, against the record: the highest day over the lowest. In
# trials it stayed below 1.2 with sound records, and was above 2.3 where the heater ran on
# a lower setting for some days.
UNEVEN_HEAT = 1.3
VERY_UNEVEN_HEAT = 1.8
# Share of the temperature's movement that the room does not explain. In trials it stayed
# within 0.12 with sound records, and was nearly always higher with a hidden heater, or
# where the heater's own thermostat switched it off.
UNEXPLAINED = 0.12
MOSTLY_UNEXPLAINED = 0.5
WORSE_GUESS = 1.5  # times the error of a simple guess, for a room that is no use
COARSE_STEP = 900.0  # s, too long to see the start of a warm-up

# Fitted as logarithms: J/K, W/K and s.
_NAMES = ("air", "walls", "link", "outside", "leak", "lag")
_FORM_LIMITS = {
    "air": (1e5, 2e6), "walls": (3e5, 5e7), "link": (20.0, 2000.0), "outside": (2.0, 500.0),
    "leak": (1.0, 200.0), "lag": (5.0, 3600.0),
}
_SPREAD = {"air": 0.7, "walls": 0.8, "link": 0.7, "outside": 0.8, "leak": 0.6, "lag": 1.2}
_USUAL_LAG = 90.0


@dataclass(frozen=True)
class History:
    """Averages over equal steps. None where a value is not known."""

    start: float  # s, Unix time
    step: float  # s
    heat: Sequence[float | None]  # W
    outdoor: Sequence[float | None]  # °C
    room: Sequence[float | None]  # °C
    # Whether the room sensor reported in each step. Values between reports are joined by
    # straight lines. None if every step has a value of its own, as with hourly statistics.
    reported: Sequence[bool] | None = None


@dataclass(frozen=True)
class Room:
    air: float
    walls: float
    link: float
    outside: float
    leak: float
    lag: float
    extra_heat: float = 0.0  # W

    @property
    def heat_loss(self) -> float:
        """W for each °C between the room and outdoors, once settled."""
        return self.leak + 1 / (1 / self.link + 1 / self.outside)


@dataclass
class Result:
    verdict: str
    problems: list[str] = field(default_factory=list)  # why it is not usable
    warnings: list[str] = field(default_factory=list)
    used_hours: float = 0.0
    left_out: list[dict[str, Any]] = field(default_factory=list)
    prediction: dict[str, float] | None = None
    rooms: dict[str, dict[str, Any]] = field(default_factory=dict)


# ---------------------------------------------------------------------------
# Turning readings into equal steps
# ---------------------------------------------------------------------------

Readings = Sequence[tuple[float, float | None]]  # time and value, None while unavailable


def even_temperatures(readings: Readings, start: float, step: float, count: int) -> list[float | None]:
    """Return the temperature in the middle of each step, with readings joined by straight lines."""
    result: list[float | None] = []
    index = 0
    for number in range(count):
        moment = start + (number + 0.5) * step
        while index < len(readings) and readings[index][0] <= moment:
            index += 1
        before = readings[index - 1] if index else (moment, None)
        after = readings[index] if index < len(readings) else before
        if before[1] is None:
            result.append(None)
        elif after[1] is None or after[0] == before[0]:
            result.append(before[1])
        else:
            share = (moment - before[0]) / (after[0] - before[0])
            result.append(before[1] + share * (after[1] - before[1]))
    return result


def reports(readings: Readings, start: float, step: float, count: int) -> list[bool]:
    """Return whether there is a reading in each step."""
    result = [False] * count
    for moment, value in readings:
        number = math.floor((moment - start) / step)
        if value is not None and 0 <= number < count:
            result[number] = True
    return result


def even_heat(readings: Readings, start: float, step: float, count: int) -> list[float | None]:
    """Return the average heat of each step. Each reading holds until the next."""
    result: list[float | None] = []
    index = 0
    value: float | None = None
    for number in range(count):
        now, end = start + number * step, start + (number + 1) * step
        total: float | None = 0.0
        while now < end:
            while index < len(readings) and readings[index][0] <= now:
                value = readings[index][1]
                index += 1
            until = min(end, readings[index][0]) if index < len(readings) else end
            total = None if value is None or total is None else total + value * (until - now)
            now = until
        result.append(None if total is None else total / step)
    return result


# ---------------------------------------------------------------------------
# The room over one step
# ---------------------------------------------------------------------------

def _multiply(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    columns = list(zip(*b))
    return [[math.sumprod(row, column) for column in columns] for row in a]


def _exponential(matrix: list[list[float]]) -> list[list[float]]:
    size = range(len(matrix))
    largest = max(sum(map(abs, row)) for row in matrix)
    halvings = max(0, math.ceil(math.log2(largest)) + 2) if largest > 0 else 0
    small = [[value / 2**halvings for value in row] for row in matrix]
    result = [[float(i == j) for j in size] for i in size]
    term = result
    for order in range(1, 10):
        term = [[value / order for value in row] for row in _multiply(term, small)]
        result = [[a + b for a, b in zip(x, y)] for x, y in zip(result, term)]
    for _ in range(halvings):
        result = _multiply(result, result)
    return result


def _transition(room: Room, step: float) -> tuple[list[float], ...]:
    """Return how heater output, air and walls change over a step, and the average air temperature.

    Each row applies to: heater output, air, walls, heater input, outdoor, extra heat.
    """
    into_air, into_walls, warm_up = step / room.air, step / room.walls, step / room.lag
    # The fourth row adds up the air temperature over the step.
    exact = _exponential([
        [-warm_up, 0, 0, 0, warm_up, 0, 0],
        [into_air, -(room.link + room.leak) * into_air, room.link * into_air, 0, 0, room.leak * into_air, into_air],
        [0, room.link * into_walls, -(room.link + room.outside) * into_walls, 0, 0, room.outside * into_walls, 0],
        [0, 1, 0, 0, 0, 0, 0],
        [0] * 7, [0] * 7, [0] * 7,
    ])
    return tuple([*row[:3], *row[4:]] for row in exact[:4])


def _respond(transition, heat, outdoor, air=0.0, walls=0.0, extra=0.0) -> list[float]:
    """Return the average air temperature of each step."""
    to_output, to_air, to_walls, to_mean = transition
    keep, take = to_output[0], to_output[3]
    a0, a1, a2, a3, a4, a5 = to_air
    w0, w1, w2, w3, w4, w5 = to_walls
    m0, m1, m2, m3, m4, m5 = to_mean
    a5, w5, m5 = a5 * extra, w5 * extra, m5 * extra
    output = heat[0] if heat else 0.0
    result = []
    for power, outside in zip(heat, outdoor):
        result.append(m0 * output + m1 * air + m2 * walls + m3 * power + m4 * outside + m5)
        output, air, walls = (
            keep * output + take * power,
            a0 * output + a1 * air + a2 * walls + a3 * power + a4 * outside + a5,
            w0 * output + w1 * air + w2 * walls + w3 * power + w4 * outside + w5,
        )
    return result


# ---------------------------------------------------------------------------
# Fitting
# ---------------------------------------------------------------------------

@dataclass(frozen=True)
class _Segment:
    """A stretch of history without gaps."""

    first: int  # step number in the history
    heat: list[float]
    outdoor: list[float]
    room: list[float]
    reports: list[int] | None = None  # steps in which the room sensor reported

    def part(self, start: int, end: int) -> _Segment:
        reports = None if self.reports is None else [i - start for i in self.reports if start <= i < end]
        return _Segment(
            self.first + start, self.heat[start:end], self.outdoor[start:end], self.room[start:end], reports
        )

    def seen(self, values: list[float]) -> list[float]:
        """Return the values as the room sensor would have shown them.

        A sensor reports only after a change, so its readings hide when a change began.
        Simulated temperatures are taken at the same moments and joined the same way,
        so the comparison is fair.
        """
        if self.reports is None:
            return values
        marks = self.reports or [len(values) // 2]
        result = [values[marks[0]]] * marks[0]
        for left, right in zip(marks, marks[1:]):
            begin = values[left]
            slope = (values[right] - begin) / (right - left)
            result += [begin + slope * i for i in range(right - left)]
        return result + [values[marks[-1]]] * (len(values) - marks[-1])

    def __len__(self) -> int:
        return len(self.room)


def _without_drift(values: list[float], keep: float) -> list[float]:
    first = values[0] * math.sqrt(1 - keep * keep)
    return [first, *(now - keep * before for before, now in zip(values, values[1:]))]


def _remove(directions: list[list[float]], values: list[float]) -> list[float]:
    for direction in directions:
        overlap = math.sumprod(direction, values)
        values = [value - overlap * part for value, part in zip(values, direction)]
    return values


class _Problem:
    """The errors of a room against some stretches of history.

    Start temperatures and extra heat act linearly, so they are solved directly.
    """

    EXTRA_SPREAD = 500.0  # W either way without much penalty

    def __init__(self, segments: list[_Segment], step: float, extra_heat: bool) -> None:
        self.segments, self.step, self.extra_heat = segments, step, extra_heat
        self._group = max(1, round(COMPARED / step))
        self._keep = math.exp(-self._group * step / DRIFT_TIME)
        self._measured = [self._compared(segment, segment.room) for segment in segments]

    def _compared(self, segment: _Segment, values: list[float]) -> list[float]:
        """Return the values as the sensor shows them, averaged over some minutes and without slow drift."""
        shown, group = segment.seen(values), self._group
        return _without_drift(
            [sum(shown[i : i + group]) / group for i in range(0, len(shown) - group + 1, group)], self._keep
        )

    def _starts(self, transition, segment: _Segment) -> list[list[float]]:
        """Return the effect of the start temperatures of air and walls, as unit vectors at right angles."""
        zeros = [0.0] * len(segment)
        found: list[list[float]] = []
        for start in ({"air": 1.0}, {"walls": 1.0}):
            effect = _remove(found, self._compared(segment, _respond(transition, zeros, zeros, **start)))
            if (size := math.hypot(*effect)) > 1e-9:
                found.append([value / size for value in effect])
        return found

    def solve(self, room: Room, noise: float = 0.05) -> tuple[list[float], Room]:
        """Return the errors, and the room with its extra heat."""
        transition = _transition(room, self.step)
        zeros = [0.0] * max(map(len, self.segments))
        one_watt = _respond(transition, zeros, zeros, extra=1.0)
        errors, extras = [], []
        for segment, measured in zip(self.segments, self._measured):
            starts = self._starts(transition, segment)
            driven = self._compared(segment, _respond(transition, segment.heat, segment.outdoor))
            errors.append(_remove(starts, [a - b for a, b in zip(measured, driven)]))
            extras.append(_remove(starts, self._compared(segment, one_watt[: len(segment)])))
        extra = 0.0
        if self.extra_heat:
            top = sum(map(math.sumprod, extras, errors))
            bottom = sum(math.sumprod(part, part) for part in extras)
            extra = top / (bottom + (noise / self.EXTRA_SPREAD) ** 2)
        joined = [a - extra * b for error, part in zip(errors, extras) for a, b in zip(error, part)]
        return joined, replace(room, extra_heat=extra)

    def unexplained(self, room: Room) -> float:
        """Return the errors as a share of the temperature's movement."""
        transition = _transition(room, self.step)
        movement = math.hypot(*(
            math.hypot(*_remove(self._starts(transition, segment), measured))
            for segment, measured in zip(self.segments, self._measured)
        ))
        return math.hypot(*self.solve(room)[0]) / movement if movement else 1.0

    def heat_ratio(self, room: Room) -> float:
        """Return how much heat the room seems to have had, against the heat recorded."""
        transition = _transition(room, self.step)
        top = bottom = 0.0
        for segment, measured in zip(self.segments, self._measured):
            starts = self._starts(transition, segment)
            nothing = [0.0] * len(segment)
            warmed = _remove(starts, self._compared(segment, _respond(transition, segment.heat, nothing)))
            without = self._compared(segment, _respond(transition, nothing, segment.outdoor, extra=room.extra_heat))
            top += math.sumprod(warmed, _remove(starts, [a - b for a, b in zip(measured, without)]))
            bottom += math.sumprod(warmed, warmed)
        return top / bottom if bottom else 1.0


def _usual_room() -> list[float]:
    """Return the middle of the electric room profiles, as logarithms."""
    rooms = [profiles.room_config(building, "electric") for building in profiles.BUILDINGS]

    def middle(value) -> float:
        return sum(math.log(value(room)) for room in rooms) / len(rooms)

    return [
        middle(lambda room: room[c.CONF_C_AIR]), middle(lambda room: room[c.CONF_C_FABRIC]),
        middle(lambda room: 1 / room[c.CONF_R_FABRIC]), middle(lambda room: 1 / room[c.CONF_R_EXT]),
        middle(lambda room: 1 / room[c.CONF_R_INF]), math.log(_USUAL_LAG),
    ]


def _room(values: Sequence[float]) -> Room:
    return Room(*map(math.exp, values))


def _solve_linear(matrix: list[list[float]], right: list[float]) -> list[float]:
    """Solve a small symmetric positive system."""
    size = len(right)
    rows = [[*row, value] for row, value in zip(matrix, right)]
    for i in range(size):
        for j in range(i + 1, size):
            factor = rows[j][i] / rows[i][i]
            rows[j] = [b - factor * a for a, b in zip(rows[i], rows[j])]
    answer = [0.0] * size
    for i in reversed(range(size)):
        answer[i] = (rows[i][size] - math.sumprod(rows[i][i + 1 : size], answer[i + 1 :])) / rows[i][i]
    return answer


def _fit(problem: _Problem, start: Sequence[float], rounds: int = 25) -> tuple[list[float], float]:
    """Return the best room as logarithms, and its typical error. Damped least squares."""
    usual = _usual_room()
    spread = [_SPREAD[name] for name in _NAMES]
    limits = [tuple(map(math.log, _FORM_LIMITS[name])) for name in _NAMES]
    values = [min(high, max(low, value)) for value, (low, high) in zip(start, limits)]

    def cost(errors: list[float], values: list[float], noise: float) -> float:
        return math.sumprod(errors, errors) / noise**2 + sum(
            ((value - middle) / width) ** 2 for value, middle, width in zip(values, usual, spread)
        )

    errors, _ = problem.solve(_room(values))
    noise = max(0.005, math.sqrt(math.sumprod(errors, errors) / len(errors)))
    damping = 1e-2
    for _ in range(rounds):
        columns = []
        for i in range(len(values)):
            moved = list(values)
            moved[i] += 0.01
            shifted, _ = problem.solve(_room(moved), noise)
            columns.append([(b - a) / 0.01 for a, b in zip(errors, shifted)])
        matrix = [[math.sumprod(a, b) / noise**2 for b in columns] for a in columns]
        slope = [
            -math.sumprod(column, errors) / noise**2 - (value - middle) / width**2
            for column, value, middle, width in zip(columns, values, usual, spread)
        ]
        for i, width in enumerate(spread):
            matrix[i][i] += 1 / width**2
        before = cost(errors, values, noise)
        for _ in range(8):
            damped = [[v * (1 + damping) if i == j else v for j, v in enumerate(row)] for i, row in enumerate(matrix)]
            change = _solve_linear(damped, slope)
            tried = [
                min(high, max(low, value + max(-1.0, min(1.0, move))))
                for value, move, (low, high) in zip(values, change, limits)
            ]
            new_errors, _ = problem.solve(_room(tried), noise)
            if (after := cost(new_errors, tried, noise)) < before:
                damping = max(1e-6, damping / 5)
                break
            damping *= 5
        else:
            break
        moved_by = max(abs(a - b) for a, b in zip(values, tried))
        values, errors = tried, new_errors
        noise = max(0.005, math.sqrt(math.sumprod(errors, errors) / len(errors)))
        if moved_by < 0.003 or before - after < 1e-4 * before:
            break
    return values, noise


# ---------------------------------------------------------------------------
# What the history is worth
# ---------------------------------------------------------------------------

def _other_heat(history: History, on: float) -> list[bool]:
    """Mark the steps where the room warms clearly although the heater is off."""
    steps = len(history.room)
    hour = max(1, round(HOUR / history.step))
    smooth = max(1, round(600 / history.step))
    rest = round(HEATER_REST * HOUR / history.step)
    marked = [False] * steps
    last_on = -rest

    def around(index: int) -> float | None:
        values = [value for value in history.room[index - smooth + 1 : index + 1] if value is not None]
        return sum(values) / len(values) if values else None

    for index in range(steps):
        if history.heat[index] is None or history.heat[index] > on:
            last_on = index
        if index < hour + smooth or index - hour - last_on < rest:
            continue
        now, before = around(index), around(index - hour)
        if now is not None and before is not None and now - before > OTHER_HEAT_RISE:
            for near in range(index - hour, min(steps, index + hour)):
                marked[near] = True
    return marked


def _stretches(marked: Sequence[bool]) -> list[tuple[int, int]]:
    """Return the start and end of each run of True."""
    found, start = [], None
    for index, value in enumerate([*marked, False]):
        if value and start is None:
            start = index
        elif not value and start is not None:
            found.append((start, index))
            start = None
    return found


def _segments(history: History, skip: Sequence[bool]) -> list[_Segment]:
    known = [
        not leave and None not in values
        for leave, *values in zip(skip, history.heat, history.outdoor, history.room)
    ]
    found = []
    for first, end in _stretches(known):
        marks = None if history.reported is None else [i - first for i in range(first, end) if history.reported[i]]
        values = (list(part[first:end]) for part in (history.heat, history.outdoor, history.room))
        if (end - first) * history.step >= MIN_SEGMENT * HOUR and marks != []:
            found.append(_Segment(first, *values, marks))
    return found


def _halves(segments: list[_Segment]) -> tuple[list[_Segment], list[_Segment]]:
    """Split the usable history in the middle."""
    left = sum(map(len, segments)) // 2
    first, second = [], []
    for segment in segments:
        cut = min(len(segment), max(0, left))
        left -= cut
        first += [segment.part(0, cut)] if cut else []
        second += [segment.part(cut, len(segment))] if cut < len(segment) else []
    return first, second


def _forecast(room: Room, segment: _Segment, start: int, now: int, end: int, step: float) -> list[float]:
    """Predict from now to end, given the room temperature from start to now."""
    transition = _transition(room, step)
    heat, outdoor = segment.heat[start:end], segment.outdoor[start:end]
    driven = _respond(transition, heat, outdoor, extra=room.extra_heat)
    zeros = [0.0] * len(heat)
    air, walls = (_respond(transition, zeros, zeros, **one) for one in ({"air": 1.0}, {"walls": 1.0}))
    seen = now - start
    error = [a - b for a, b in zip(segment.room[start:now], driven)]
    known = air[:seen], walls[:seen]
    matrix = [[math.sumprod(a, b) + 1e-6 * (a is b) for b in known] for a in known]
    first, second = _solve_linear(matrix, [math.sumprod(column, error) for column in known])
    return [a + first * b + second * d for a, b, d in zip(driven[seen:], air[seen:], walls[seen:])]


def _prediction(
    rooms: list[tuple[Room, list[_Segment]]], segments: list[_Segment], step: float
) -> dict[str, float] | None:
    """Return the typical error for the next day, on the half each room was not fitted to."""
    day, half_day = round(24 * HOUR / step), round(12 * HOUR / step)
    totals = {"room": 0.0, "no_change": 0.0, "day_before": 0.0}
    count = repeated = 0
    for room, unseen in rooms:
        for part in unseen:
            segment = next(item for item in segments if item.first <= part.first < item.first + len(item))
            begin = part.first - segment.first
            for now in range(max(begin, half_day), begin + len(part) - half_day + 1, half_day):
                end = min(begin + len(part), now + day)
                actual = segment.room[now:end]
                expected = _forecast(room, segment, max(0, now - day), now, end, step)
                totals["room"] += math.dist(expected, actual) ** 2
                totals["no_change"] += sum((value - segment.room[now - 1]) ** 2 for value in actual)
                count += len(actual)
                if now >= day:
                    totals["day_before"] += math.dist(segment.room[now - day : end - day], actual) ** 2
                    repeated += len(actual)
    if not count:
        return None
    result = {key: round(math.sqrt(totals[key] / count), 2) for key in ("room", "no_change")}
    if repeated:
        result["day_before"] = round(math.sqrt(totals["day_before"] / repeated), 2)
    return result


# ---------------------------------------------------------------------------
# The result
# ---------------------------------------------------------------------------

COMFORT = 20.0  # °C, for the power that holds the room


def behaviour(room: Room, power: float, outdoor: float) -> dict[str, float]:
    """Return what a thermostat would notice about the room."""
    step = 300.0
    transition = _transition(room, step)

    def change(watts: float, hours: float) -> float:
        """Return the change after the heat has changed for some hours in a settled room."""
        steps = round(hours * HOUR / step)
        return _respond(transition, [0.0] + [watts] * steps, [0.0] * (steps + 1))[-1]

    holding = max(0.0, room.heat_loss * (COMFORT - outdoor) - room.extra_heat)
    return {
        "rise_in_1h": change(power, 1), "drop_in_3h": change(holding, 3), "holding_watts": holding,
        "heater_lag_minutes": room.lag / 60,
    }


def _settings(room: Room, power: float, outdoor: float, swing: float, start: float) -> dict[str, Any]:
    return {
        c.CONF_MODEL_TYPE: c.MODEL_R2C2,
        c.CONF_HEATER_POWER_R2C2: round(power),
        c.CONF_C_AIR: round(room.air),
        c.CONF_C_FABRIC: round(room.walls),
        c.CONF_R_FABRIC: round(1 / room.link, 5),
        c.CONF_R_EXT: round(1 / room.outside, 5),
        c.CONF_R_INF: round(1 / room.leak, 5),
        c.CONF_THERMAL_INERTIA: round(room.lag),
        c.CONF_EXTRA_HEAT: round(room.extra_heat),
        c.CONF_INITIAL_TEMP: round(start, 1),
        c.CONF_EXT_TEMP_PROFILE_ENABLED: True,
        c.CONF_EXT_TEMP_BASE: round(outdoor, 1),
        c.CONF_EXT_TEMP_AMPLITUDE: round(swing / 2, 1),
    }


def _apart(one: float, other: float) -> float:
    """Return how far apart two amounts are, as a share of the smaller."""
    low, high = sorted((abs(one), abs(other)))
    return high / low - 1 if low > 1e-9 else (0.0 if high < 1e-9 else math.inf)


def fit_room(history: History, power: float, zone: tzinfo | None = None) -> Result:
    """Fit a room with an electric heater of this power, in watts, and judge the result."""
    step = history.step
    on = 0.02 * power

    def moment(index: int) -> str:
        return datetime.fromtimestamp(history.start + index * step, zone).isoformat(timespec="minutes")

    def refuse(*problems: str) -> Result:
        return replace(result, verdict=UNUSABLE, problems=list(problems), rooms={})

    other = _other_heat(history, on)
    segments = _segments(history, other)
    used = sum(map(len, segments))
    result = Result(GOOD, used_hours=round(used * step / HOUR, 1), left_out=[
        {"from": moment(first), "to": moment(end), "reason": "The room warmed while the heater was off"}
        for first, end in _stretches(other)
    ])
    if used * step < MIN_HOURS * HOUR:
        return refuse(
            f"Only {used * step / HOUR:.0f} hours can be used, and {MIN_HOURS:.0f} are needed. Gaps in the "
            "history, and times when the room warmed with the heater off, do not count."
        )
    heat = [value for segment in segments for value in segment.heat]
    full_hours = sum(heat) * step / HOUR / power
    off_hours = sum(value <= on for value in heat) * step / HOUR
    if full_hours < MIN_FULL_POWER:
        return refuse(
            f"The heater gave as much heat as {full_hours:.1f} hours at full power. "
            f"At least {MIN_FULL_POWER:.0f} is needed."
        )
    if off_hours < MIN_OFF:
        return refuse(
            f"The heater was off for {off_hours:.0f} hours. At least {MIN_OFF:.0f} are needed to see the room cool."
        )
    if full_hours * HOUR / step > 1.05 * len(heat):
        return refuse("The heater gave more heat than its power allows. Check the power.")

    whole = _Problem(segments, step, extra_heat=True)
    usual = _usual_room()
    starts = [usual, [usual[0] - 0.7, *usual[1:]], [usual[0] + 0.7, *usual[1:]]]
    values, noise = min((_fit(whole, start) for start in starts), key=lambda found: found[1])

    def judged(values: list[float], extra_heat: bool = True) -> tuple[float, Room]:
        errors, room = _Problem(segments, step, extra_heat).solve(_room(values), noise)
        return math.sqrt(math.sumprod(errors, errors) / len(errors)), room

    first, second = _halves(segments)
    by_half = []
    for part, unseen in ((first, second), (second, first)):
        problem = _Problem(part, step, extra_heat=True)
        found, part_noise = _fit(problem, values)
        by_half.append((found, problem.solve(_room(found), part_noise)[1], unseen))
    result.prediction = _prediction([(room, unseen) for _, room, unseen in by_half], segments, step)
    steady_values, _ = _fit(_Problem(segments, step, extra_heat=False), values)

    best_error, likely = judged(values)
    without_extra = judged(steady_values, extra_heat=False)
    fits = [*(judged(found) for found, _, _ in by_half), without_extra]
    accepted = [likely, *(room for error, room in fits if error <= SAME_FIT * best_error)]

    # Does the room warm in step with the heat, day by day?
    day = round(24 * HOUR / step)
    ratios = []
    for segment in segments:
        for begin in range(0, len(segment), day):
            part = segment.part(begin, min(len(segment), begin + day))
            if len(part) * step >= MIN_SEGMENT * HOUR and sum(part.heat) * step >= 0.25 * HOUR * power:
                ratio = _Problem([part], step, extra_heat=False).heat_ratio(likely)
                ratios.append((max(0.0, ratio), moment(part.first)))
    least, most = min(ratios, default=(1.0, "")), max(ratios, default=(1.0, ""))
    uneven = most[0] > UNEVEN_HEAT * least[0]
    if uneven:
        message = (
            "The room did not warm in step with the heat recorded. For the same heat, the day from "
            f"{least[1]} warmed the room {least[0]:.0%} as much as expected, and the day from {most[1]} {most[0]:.0%}. "
            "The plug may have been offline, the heater on another setting, or something else heating the room."
        )
        if most[0] > VERY_UNEVEN_HEAT * least[0]:
            return refuse(message)
        result.warnings.append(message)
    share = _Problem(segments, step, extra_heat=True).unexplained(likely)
    if share > UNEXPLAINED:
        message = (
            f"The heater and the weather do not explain {share:.0%} of how the temperature moved. Something else may "
            "have heated or cooled the room, or the heater's own thermostat may have switched it off."
        )
        if share > MOSTLY_UNEXPLAINED:
            return refuse(message)
        result.verdict = ROUGH
        result.warnings.append(message)
    if result.prediction:
        error = result.prediction["room"]
        guess = max(value for name, value in result.prediction.items() if name != "room")
        if error >= guess:
            message = (
                f"On days it had not seen, the room was {error} °C out. A simple guess was {guess} °C out."
            )
            if error > WORSE_GUESS * guess:
                return refuse(message)
            result.verdict = ROUGH
            result.warnings.append(message)
    if step > COARSE_STEP:
        result.verdict = ROUGH
        result.warnings.append("Hourly values hide the start of each warm-up, so the heater's delay is a guess.")

    outdoor = [value for segment in segments for value in segment.outdoor]
    mean = sum(outdoor) / len(outdoor)
    days = [segment.outdoor[i : i + day] for segment in segments for i in range(0, len(segment) - day + 1, day)]
    swing = sum(max(values) - min(values) for values in days) / len(days) if days else max(outdoor) - min(outdoor)
    indoor = sum(value for segment in segments for value in segment.room) / used

    def speed(room: Room) -> float:
        found = behaviour(room, power, COMFORT - 1000 / room.heat_loss)  # the same power to hold every room
        return found["rise_in_1h"] * found["drop_in_3h"]

    ordered = sorted(accepted, key=speed)
    chosen = {"likely": likely, "lighter": ordered[-1], "heavier": ordered[0]}
    found = {name: behaviour(room, power, mean) for name, room in chosen.items()}
    apart = {
        name: max(_apart(found[name][key], found["likely"][key]) for key in ("rise_in_1h", "drop_in_3h"))
        for name in ("lighter", "heavier")
    }
    for name, room in chosen.items():
        if name == "likely" or apart[name] > SAME_ROOM:
            result.rooms[name] = {
                "behaviour": {key: round(value, 2) for key, value in found[name].items()},
                "heat_loss_watts_per_degree": round(room.heat_loss, 1),
                "extra_heat_watts": round(room.extra_heat),
                "settings": _settings(room, power, mean, swing, indoor),
            }

    if max(apart.values()) > ROUGH_SPREAD:
        result.verdict = ROUGH
        result.warnings.append("Rooms that explain the history equally well behave differently. Test in all of them.")
    if without_extra[0] <= SAME_FIT * best_error and _apart(without_extra[1].heat_loss, likely.heat_loss) > 0.5:
        result.warnings.append(
            f"Heat loss is uncertain. It is {likely.heat_loss:.0f} W/°C with {likely.extra_heat:.0f} W of heat nobody "
            f"recorded, or {without_extra[1].heat_loss:.0f} W/°C without. Warm-up and cooling are less affected."
        )
    # The two ways heat is lost cannot be told apart, so only their total is judged.
    middle = _room(usual)
    unusual = [
        name for name, value, common, spread in (
            ("a light or heavy air mass", likely.air, middle.air, _SPREAD["air"]),
            ("light or heavy walls", likely.walls, middle.walls, _SPREAD["walls"]),
            ("a weak or strong link between air and walls", likely.link, middle.link, _SPREAD["link"]),
            ("a small or large heat loss", likely.heat_loss, middle.heat_loss, _SPREAD["outside"]),
        ) if abs(math.log(value / common)) > 2.5 * spread
    ]
    if unusual:
        result.verdict = ROUGH
        result.warnings.append("The room is unusual, with " + " and ".join(unusual) + ". Check the heater's power.")
    if uneven:
        result.verdict = ROUGH
    return result
