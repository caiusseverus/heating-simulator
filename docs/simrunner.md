# Simulation runner

`simrunner` runs a real thermostat integration against a simulated room, much faster than real time. It starts a temporary Home Assistant in its own process. It never connects to your live one.

## Setup

Use a separate Python environment, with the Home Assistant version your thermostat needs. Versatile Thermostat 13 needs 2026.11 or later.

```bash
uv venv --python 3.14 ~/simrunner-env
uv pip install --python ~/simrunner-env/bin/python -r simrunner/requirements.txt
```

The runner does not install a thermostat's own requirements. For Versatile Thermostat, add `vtherm_api numpy scipy`.

## Running

Run from the root of this repository:

```bash
~/simrunner-env/bin/python -m simrunner simrunner/scenarios/generic_thermostat.yaml --csv run.csv
```

| Option | Effect |
|---|---|
| `--csv FILE` | Write every sample. A comparison writes all its runs to this one file. |
| `--repeats N` | Runs of each variant in a comparison, 3 by default |
| `--jobs N` | Runs at once, by default half the processor's threads. Each needs about 250 MB of memory. |
| `--debug FOLDER` | Write everything the thermostat published and logged. See [Debug output](#debug-output). |
| `--json` | Print a comparison as JSON, with every run, instead of a table |
| `--variant NAME`, `--repeat N` | Run one part of a comparison alone, with the same result |
| `--attributes` | Include the thermostat's final attributes in the summary |
| `--real-time` | Run at normal speed, to check the fast clock |

The SmartPI scenario also needs `VTHERM_DIR` and `SMARTPI_DIR` set to the two integration folders.

## Comparing side by side

Add `variants` to a scenario. Each one lists only what it changes:

```yaml
base: generic_thermostat.yaml
variants:
  Tolerance 0.3: {}
  Tolerance 0.1:
    thermostat: {entries: {generic: {options: {cold_tolerance: 0.1, hot_tolerance: 0.1}}}}
```

Settings merge key by key. To change items in a list, name them by `id`, as with `generic` above. A list replaces the whole list, so a variant can use a different thermostat integration by giving its own `thermostat.entries`. A variant can also change the `room`.

A scenario with variants runs as a comparison and prints a table:

```
Variant        Runs  Mean error °C           In band %            ...
Tolerance 0.3  3     0.310 (0.302 to 0.319)  87.8 (87.4 to 88.1)  ...
Tolerance 0.1  3     0.239 (0.238 to 0.240)  87.5 (87.4 to 87.5)  ...
```

Each score is the mean, then the lowest and highest of the repeats. Every repeat has different sensor noise and timer lateness, the same for all variants. If two ranges overlap, do not treat the difference as real. Above, only the mean error differs.

Two comparisons are included: `compare_generic_tolerance.yaml` and `compare_smartpi_tpi.yaml`.

## Scenario files

| Key | Meaning |
|---|---|
| `duration`, `record_every` | Seconds, or text such as `1d 6h` |
| `start`, `time_zone`, `seed` | Default `2026-01-05 00:00`, `Europe/London` and `0` |
| `base` | Another scenario file to start from, relative to this one |
| `variants` | Changes for each side of a comparison |
| `score_after` | Leave the time before this out of the scores, for example while a controller learns |
| `room` | Simulator settings, with the names in [configuration.md](configuration.md) |
| `thermostat.integrations` | Folder of each custom integration. Built-in ones need no entry. |
| `thermostat.entries` | Config entries to create, in order: `id`, `domain`, `data`, `options`, `version` |
| `thermostat.actuator` | Entity whose changes are counted |
| `thermostat.entity` | Climate entity. Needed only if there is more than one. |
| `events` | Actions to call, each with `at`, `action` and `data`. The target defaults to the thermostat. |

`{room:KEY}` stands for a simulator entity, such as `{room:temperature}`, `{room:external_temp}`, `{room:heater_switch}` or `{room:power_input}`. Rooms with a radiator or underfloor heating also have `{room:flow_temperature}`, for a thermostat that reads the boiler's water temperature.

Use a changing outdoor temperature with Versatile Thermostat. A constant one sends no updates, so its safety mode takes over after `safety_delay_min`.

A room can name a [profile](room-profiles.md) instead of listing every setting. Other keys override it:

```yaml
room:
  building: filled_cavity_semi
  heating: boiler_radiator
```

### Simulated TRV

With `simulate_trv: true` in `room`, or **Simulate a TRV** turned on for a room in Home Assistant, the room gets a radiator valve with its own thermostat, like a Sonoff TRVZB: `{room:trv}` (climate), `{room:trv_opening}` and `{room:trv_closing}` (numbers). Use them for a Versatile Thermostat of type `over_climate` with direct valve control, and `{room:power_input}`, the resulting valve position, as the actuator.

The opening degree applies while the TRV calls for heat: from 0.2 °C below its target until it reaches it. The closing degree applies otherwise, and when the TRV is off. It counts from the open end, so 100% is shut. Versatile Thermostat sends both, adding up to 100%, so the valve stays where it was put whatever the TRV wants. Without a closing degree, the valve shuts whenever the TRV is satisfied.

The TRV's own reading is the model's exact air temperature, as if a perfect external sensor were linked to it. This has no effect on the valve when Versatile Thermostat sends both degrees. Versatile Thermostat itself uses the room's ordinary temperature sensor, with any lag, noise or rounding you set. A real TRV can also respond late to save its battery, which is not simulated.

## Results

Scores use the true room temperature, not the sensor reading.

| Value | Meaning |
|---|---|
| `mean_abs_error_c` | Mean distance from the target |
| `within_band_percent` | Share of samples within 0.5 °C of the target |
| `overshoot_c` | Highest temperature above the target, after the room has warmed up to it |
| `energy_kwh` | Heat delivered to the room |
| `actuator_changes` | State changes of the valve or switch |

The first two include warm-up and cool-down after each target change.

## Debug output

`--debug FOLDER` records what the thermostat did and why. A comparison makes a subfolder for each run, such as `1-SmartPI/repeat-1`. Each has two compressed files, with simulated times:

| File | Contents |
|---|---|
| `states.jsonl.gz` | One JSON object per line for every state the thermostat's entities wrote: `time`, `elapsed_s`, `entity_id`, `state` and `attributes` |
| `log.txt.gz` | The debug log of the thermostat's integrations |

SmartPI's debug option is turned on for you. Its full diagnostics are in the attributes of the entity ending in `_smartpi_diagnostics`, one line per publication. To load them as a table with pandas:

```python
import pandas as pd

states = pd.read_json("states.jsonl.gz", lines=True)
rows = states[states.entity_id.str.endswith("_smartpi_diagnostics")]
diagnostics = pd.json_normalize(rows.attributes.tolist()).set_index(rows.elapsed_s / 3600)
print(*diagnostics.columns)  # names depend on the SmartPI version
diagnostics[["live.power.ff_percent", "live.power.pi_percent", "live.power.command_percent"]].plot()
```

To search the log: `zgrep "SmartPI" log.txt.gz`.

Allow about 4 MB per simulated day for SmartPI. SmartPI's debug option moves its timing by about a microsecond, so a run with `--debug` can differ very slightly from one without. The files always describe the run whose scores you see.

List a Versatile Thermostat plugin after the thermostat in `thermostat.entries`. Otherwise SmartPI cannot add its diagnostics entity.

## How the clock works

When nothing is left to do, the event loop jumps to the next timer. `time.time`, `datetime.now`, `time.monotonic` and Home Assistant's timers all follow it. Simulated time stops while a worker thread is busy. Each clock reading also moves time by a microsecond, because some controllers treat a zero time step as a fault. The same scenario gives identical results each time on the same versions.

Timers fire up to 2 ms late, as real ones do, by amounts that depend on `seed` and the repeat. SmartPI is sensitive to this: it can move the valve by several points for a while. Use a comparison with repeats rather than two single runs to judge a small difference.

Integrations that wait on their own threads, the network or another process will not follow the clock.
