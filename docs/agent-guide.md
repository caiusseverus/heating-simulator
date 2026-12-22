# Testing thermostats: guide for agents

Heating Simulator runs real thermostat integrations against a simulated room, much faster than real time. Use it to compare settings or code versions, and to see what an algorithm did and why. Comparisons run in separate processes with their own temporary Home Assistant. They do not control real devices or change the thermostats they copy.

## Calling the actions

All actions are in the `heating_simulator` domain and need an administrator account.

- **ha-mcp:** `ha_call_service(domain="heating_simulator", service="get_options", return_response=True)`. The answer is in `service_response`.
- **Home Assistant's own MCP server:** `call_action(action="heating_simulator.get_options")`.

| Action | Use |
|---|---|
| `get_options` | See buildings, heating types, rooms, thermostats and defaults |
| `start_comparison` | Start a test. Returns `run_id` at once. |
| `get_comparison` | Get progress and scores |
| `get_samples` | Get temperatures, actuator and energy over time |
| `get_debug_values` | Get internal values over time, such as SmartPI's diagnostics |
| `search_debug_log` | Search the integrations' debug log |
| `list_comparisons`, `stop_comparison`, `delete_comparison` | Manage runs |

Where `run_id` is optional, leaving it out means the newest run.

## A typical test

1. Start it. Only `thermostats` is required.

```json
{
  "thermostats": [
    {"use": "smartpi", "name": "Default"},
    {"use": "smartpi", "name": "Deadband 0.1", "changes": {"smart_pi_deadband": 0.1}}
  ],
  "building": "filled_cavity_semi",
  "heating": "boiler_radiator",
  "days": 3, "learning_days": 1, "repeats": 3, "debug": true
}
```

2. Read `warnings` in the answer. A setting it does not recognise may be misspelt, or one the thermostat has never stored. Check that it had an effect.
3. Call `get_comparison` with `{"wait": 20}` until `status` is no longer `running`. It ends as `done`, `failed` or `cancelled`. Only one comparison runs at a time. ha-mcp gives up on much longer waits, but the comparison continues.
4. Compare `scores`. If they differ by more than chance, use the debug values to find out why.

## Choosing thermostats

`use` is one of:

- `smartpi` or `tpi`: Versatile Thermostat with default settings
- `generic`: Home Assistant's generic thermostat
- the entity ID or name of an existing thermostat, to copy its settings. Learned values are not copied.

`changes` applies a setting wherever the thermostat keeps it. To change it in one integration only, nest it: `{"vtherm_smartpi": {"smart_pi_deadband": 0.1}}`.

For a copied thermostat, `get_options` shows the role chosen for each entity: `room`, `outdoor`, `water` (flow temperature), `switch`, `valve`, `trv`, `trv_opening`, `trv_closing` or `remove`. Correct one with `"roles": {"sensor.example": "outdoor"}`.

## Comparing code versions

Put the other version of an integration in any folder below Home Assistant's configuration folder, but not in `custom_components`. You need file access for this; these actions cannot copy files. Then name the folder:

```json
{"thermostats": [
  {"use": "smartpi", "name": "Installed"},
  {"use": "smartpi", "name": "New", "code": {"vtherm_smartpi": "smartpi_dev/custom_components/vtherm_smartpi"}}
]}
```

Every run starts a new process, so changed code is used without restarting Home Assistant. The new code must work with the packages already installed.

If you have a shell and the code, the [command-line runner](https://github.com/caiusseverus/heating-simulator/blob/dev/docs/simrunner.md) does the same without a Home Assistant server.

## Choosing conditions

- `building` and `heating` select a profile. `room` copies a simulated room instead.
- `room_changes` changes simulator settings, for example `{"sensor_noise_std_dev": 0.05, "sensor_quantisation": 0.1}` for a rougher sensor.
- `comfort`, `setback`, `warm_from` and `warm_until` set a daily schedule.
- `targets` replaces the schedule, for step tests: `[{"hour": 6, "temperature": 20}, {"hour": 30, "temperature": 21}]`. The room starts at `setback`.
- `outdoor_mean` and `outdoor_swing` set the weather.

SmartPI learns as it runs. Allow one learning day with radiators and about five with underfloor heating, or the scores mostly show learning.

Check a change in several rooms before calling it an improvement, for example `victorian_terrace` with `boiler_radiator`, `flat` with `heat_pump_radiator`, and `modern_masonry` with `underfloor`.

## Reading scores

Each score has `mean`, `min` and `max` over the repeats.

| Score | Meaning | Better |
|---|---|---|
| `mean_abs_error_c` | Average distance from the target, including warm-up and cool-down | Lower |
| `within_band_percent` | Time within 0.5 °C of the target | Higher |
| `overshoot_c` | Highest temperature above a raised target | Lower |
| `energy_kwh` | Heat delivered. A cooler room also uses less. | Depends |
| `actuator_changes` | Movements of the valve or switch | Lower, for wear |

- If the ranges of two thermostats overlap, do not report a difference.
- One repeat cannot show whether a small difference is real. Use at least three.
- Report which rooms, weather and schedule you tested. Results do not cover others.

## Finding out why

Start the comparison with `debug: true`. Allow about 4 MB of storage per simulated day for each run of SmartPI.

1. Find the time of interest: `get_samples` with `{"thermostat": "Default", "max_rows": 100}`.
2. List the available values: `get_debug_values` with `{"thermostat": "Default"}`. For SmartPI this is a long answer, so do it once.
3. Get the values you need for that period:

```json
{"thermostat": "Default", "from_hour": 30, "to_hour": 33, "max_rows": 60,
 "fields": ["live.temperature.error", "live.power.ff_percent", "live.power.pi_percent", "live.power.command_percent"]}
```

4. For values that change rarely, add `"only_changes": true`: `{"thermostat": "Default", "fields": ["live.control.phase", "live.governance.regime"], "only_changes": true}`.
5. For messages: `search_debug_log` with `{"thermostat": "Default", "pattern": "vtherm_smartpi.*learn", "from_hour": 30, "to_hour": 33}`. Each line has the time, level, module and message, in that order.

If `rows_found` is more than `rows_returned`, rows were left out at even spacing. Shorten the period to see them all. `search_debug_log` returns the first matches instead.

SmartPI's field names depend on its version. If a name has no values, `fields_without_values` lists similar ones. Useful fields:

| Question | With `schema_version` 2 | Older versions |
|---|---|---|
| Which mode was it in? | `live.control.phase`, `live.governance.regime` | `control.phase`, `governance.regime` |
| What made up the output? | `live.power.ff_percent`, `live.power.p_percent`, `live.power.i_percent`, `live.power.command_percent` | `debug.u_ff`, `debug.u_pi`, `debug.on_percent` |
| What was the integral doing? | `live.temperature.integral_error`, `live.temperature.integral_mode` | `debug.integral_error`, `debug.i_mode` |
| What did it learn, and why not? | `live.model.a`, `live.model.b`, `live.model.tau_min`, `live.learning.last_reason` | `model.a`, `model.b`, `debug.tau_min`, `debug.learn_last_reason` |

Hours count from the start of the run, at midnight. `room_true` is the real room temperature; `room_sensor` is what the thermostat saw.

## Limits

- Results are for a modelled room. Confirm an important finding on a real one.
- Window, motion, power, presence and central boiler features are switched off in copies.
- A Versatile Thermostat of type `over_climate` can be copied only if it sets the valve directly (`auto_regulation_valve`, as for a Sonoff TRVZB). It gets a simulated TRV: the `actuator` column is the real valve position, and several TRVs in a room become one. The TRV reads the true room temperature, without the warmth a real one picks up from its radiator.
- A run can use much of a small computer. Prefer fewer, well-chosen runs, and keep `jobs` at its default unless the owner agrees.
- The newest 30 comparisons are kept. Delete only those you started.
