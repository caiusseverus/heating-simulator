# Fix Plan

- [x] Review the reported findings against the current source and confirm the required scope
- [x] Fix config-flow validation for equal external temperature profile hours
- [x] Fix unload ordering so runtime state is only removed after platform unload succeeds
- [x] Fix service schemas or handlers so supported targets match actual behavior
- [x] Wire combined-model configuration fields to the model or remove dead fields
- [x] Rework per-tick sensor value generation to avoid side effects in `native_value`
- [x] Replace silent upstream state parse failures with structured logging
- [x] Fix combined-model convective-fraction wiring
- [x] Reconcile R2C2 default resistance values with the model assumptions
- [x] Recompute R2C2 and combined-model diagnostics from consistent node-balance equations
- [x] Verify the final diff for correctness and document review results

# Notes

- `tasks/lessons.md` is not present in this repository, so there was nothing to review at session start.
- Verification will be source-based unless a lightweight local check is available; this repo does not ship a test suite or runnable Home Assistant harness.

# Review

- Fixed the options-flow runtime failure by validating equal external-temperature profile hours before save, and added a runtime guard in `ExternalTempProfile` so old invalid configs do not divide by zero.
- Fixed unload sequencing so `hass.data` and registered services are only torn down after `async_unload_platforms()` succeeds.
- Removed unsupported `entity_id` and `area_id` service targets from the schemas to match the current device-only handlers.
- Removed dead combined-model config fields from setup and options schemas, while preserving the radiator-only fields where they are actually consumed.
- Cached the degraded room temperature on simulator updates so `TemperatureSensor.native_value` is now a side-effect-free read.
- Replaced silent parse failures for bound HA entities with structured debug logging that includes the source entity and rejected state.
- Wired `radiator_convective_fraction` into combined-model construction and reconciled the shipped R2C2 resistance defaults with the model documentation.
- Recomputed the R2C2 and combined-model air-node diagnostics from consistent signed heat-flow terms instead of mixing whole-building and air-node losses.
- Updated manifest metadata to use the real repository URL and maintainer handle.
- Verification: `python3 -m py_compile __init__.py config_flow.py const.py disturbances.py sensor.py thermal_model.py`

# PWM timing investigation (2026-09-09)

Scope: suggest resolutions only; no integration implementation changes.

- [x] Confirm investigation plan: trace switch, physics stepping, and sensor publication separately.
- [x] Inspect coordinator and entity source (GitNexus index unavailable for this repository).
- [ ] Reproduce pulse-position energy error with the isolated thermal model.
- [ ] Assess resolution options and verification requirements, including radiator behavior.

Recommended design: advance physics to each input event using elapsed monotonic time and the previous input, then apply the new input. Advance remaining time at publication ticks. Separate control notifications from sensor publication. Use bounded numerical integration steps independent of publication cadence where needed. Validate with a fake clock and fixed-power energy accounting, then compare all models against a fine-step reference.

## PWM investigation review

- [x] Reproduced current stepping behavior using SimpleThermalModel with 2 kW, no heat loss or inertia, and 30-second publications: 10-second pulses at 5–15 / 25–35 / 35–45 seconds produce 0 / 60,000 / 0 J instead of 20,000 J each.
- [x] Assessed event-driven stepping, timestamped replay, and faster polling. Recommend event-driven stepping plus separate sensor publication notifications.
- Numerical follow-up: simple-model heater lag currently uses endpoint power times elapsed time, rather than integrated power; radiator delay queues advance at outer-step boundaries. Both matter when checking publication-cadence independence.
- Verification proposal: fake-clock coordinator checks, energy tests under ideal fixed-power conditions, pulse-boundary and delayed-callback coverage, and all-model comparison with a converged numerical reference. Equal final temperatures are not generally expected for shifted pulses with heat loss or radiator dynamics.
- No runtime files changed; no live Home Assistant verification performed.

# PWM timing implementation

Plan confirmed against requested minimal scope: retain thermal equations and publication timer; account for fractional elapsed time at input transitions.

- [x] Add monotonic elapsed-time advancement and lifecycle handling.
- [x] Separate control notifications from scheduled sensor updates; advance before physical input mutations.
- [x] Add deterministic pulse-duration and publication regression tests.
- [x] Run tests, inspect diff, and document results/limitations.

## Implementation review

- Physics now advances using fractional monotonic elapsed time before PWM, linear, and external input changes. Scheduled ticks integrate only the remainder. Startup/shutdown and resets avoid replaying elapsed or offline time.
- Control subscriptions update immediately; sensor subscriptions run on publication ticks and explicit reset. README documents the behavior.
- Regression verification uses the actual coordinator class and pure thermal model without requiring Home Assistant. Ideal 2 kW / 11.4-second pulses yield 22,800 J at all tested positions and 5/10/30-second publication intervals. Tests also cover multiple short pulses, duplicate commands, delayed ticks, linear power, inactive clocks, and reset.
- Python compilation and git diff whitespace checks pass. Independent source review found no blocker.
- Limits: no live Home Assistant validation; thermal equations, heater lag integration, radiator delay approximations, and sensor lag's nominal interval remain unchanged. These retain their existing numerical limitations.
# Radiator compensation exploration (2026-11-13)

Scope: explore and recommend a design; no runtime implementation changes.

Plan confirmed against the request: inspect existing flow-temperature inputs and
timing, compare control laws, then propose configuration, ownership, and validation.

- [x] Review repository guidance, lessons, and current flow-temperature paths.
- [x] Review weather/load control approaches and radiator/timing constraints.
- [x] Recommend a minimal design, staged implementation, and meaningful checks.
- [x] Document conclusions and limits of this exploration.

## Compensation exploration review

- Detailed recommendation: `tasks/radiator_compensation_proposal.md`.
- Recommend a shared pure-Python controller, two-point weather curve, signed
  proportional load trim, explicit flow ownership, and fixed controller sampling.
- Preserve independent valve/PWM control and disabled-mode compatibility.
- Existing 10 timing regression tests pass. Source and independent design review
  completed; no integration implementation or live HA validation performed.

# Valve flow curve proposal review

Plan confirmed against the request to investigate and comment.

- [x] Read repository guidance and locate both radiator flow paths.
- [x] Reproduce steady-state output for both presets and the proposed curve.
- [x] Check the flow-rate claim and evaluate configuration tradeoffs.
- [x] Record findings and verification limits.

## Valve flow curve review

- At 70 °C supply, fixed 20 °C room air, and 0.015 kg/s, the proposed curve gives 0%, 33.5%, 73.2%, and 91.5% of full-open heat output at 7%, 10%, 15%, and 25% command.
- Recommend an opt-in point table for both radiator models, with shared interpolation, validated monotonic points, and normalized endpoints. Keep the existing presets and flow default for reproducibility.
- At full opening the default radiator produces 988 W at 0.015 kg/s with a 15.8 K modelled water-side drop, and 1,351 W at 0.05 kg/s with a 6.5 K drop.
- Verified with the pure-Python radiator model at fixed room temperature. All 10 existing tests pass. No runtime implementation or live Home Assistant testing was requested.

# Custom valve flow table implementation plan

Plan checked against both radiator models and their setup and options schemas.

- [x] Add an optional `valve_curve` text field to setup and reconfiguration for Wet Radiator and R2C2 + Radiator. Show the current value when editing. Explain that a populated field overrides the selected preset and that clearing the field restores the preset. Ensure clearing an options value also overrides any curve saved at initial setup.
- [x] Accept comma-separated `position:flow` pairs in percent, with surrounding whitespace and decimal values allowed. Require at least two points, finite values in 0–100, strictly increasing positions, nondecreasing flow, and endpoints `0:0` and `100:100`. Return a translated field error on invalid input and retain the user's text for correction. Store the validated text in the config entry and normalize it to a tuple of fractional pairs once when constructing the model.
- [x] Pass that tuple through the coordinator to both radiator models. Reuse `_interp1d` in the shared valve-flow function after pipe delay. Multiply the resulting flow fraction by `flow_rate_max_kg_s` through the existing heat-input calculation. Preserve preset behavior for entries without a curve and full-open calibration for tables with the required endpoints.
- [x] Update the field help and configuration docs for the existing maximum-flow setting. It is already editable in setup and Configure for both radiator models, with a range of 0.001–1.0 kg/s and a default of 0.05 kg/s. Keep those values. Document sizing from target heat output divided by water specific heat and design supply–return drop. Show `0:0, 7:0, 10:15, 15:50, 25:80, 100:100` with 0.015 kg/s as a worked example. Treat an optional live flow control as a separate feature for experiments that need flow changes during a run.
- [x] Test parser validation, interpolation, closed and flat segments, full-open flow, pipe delay, and steady-state heat output. Verify setup and options handler submissions and rebuilding either model with a cleared setup-time curve. Confirm preset parity against the pre-change models and run the existing suite.
- [ ] Smoke-test the forms and reload in a running Home Assistant instance.

## Implementation review

Both radiator models already consume the same maximum-flow setting and apply the
same valve mapping before the water-side heat calculation. The proposal needs
one new configuration field. The existing maximum-flow field supplies the scale
in kg/s. Sizing examples should distinguish the design supply–return drop from
the simulator's estimated return-temperature diagnostic. All 18 local tests
pass. Setup and options handling passed a local smoke check using Voluptuous
schemas and Home Assistant's schema suggestion helper.
A running Home Assistant instance was unavailable for the UI and reload smoke test.

# Water temperature modulation follow-up

- [x] Trace manual and entity-driven flow inputs, outdoor inputs, and radiator heat transfer on current dev.
- [x] Check the proposed weather, load, and combined laws against the current models.
- [x] Record design choices, controller interactions, and verification limits.

## Water temperature modulation review

- Both radiator models accept configured flow temperature, a numeric Home Assistant entity, or the live override. Outdoor temperature and wind/rain inputs do not calculate supply temperature. An external automation can already drive the numeric input.
- The existing compensation proposal remains applicable. Use a two-point outdoor curve, proportional room-error trim, and flow limits. Give the automatic controller sole ownership of supply while active and keep valve control independent.
- A model-only demonstration at 5 °C outdoors, 20 °C room target, 0.015 kg/s and full valve opening reached 14.49 °C in R2C2 + Radiator at 45 °C weather-only supply. Combining that same baseline with a gain of 10 °C flow per °C error reached 18.54 °C with 59.63 °C supply. These example settings illustrate the need to size the baseline for heat loss and emitter capacity and the offset proportional control can leave.
- All 18 tests passed. The example applied the proposed equations directly to the models at 10-second intervals. No integration runtime code was changed.

- Confirmed the three proposed automatic modes. Weather uses a built-in radiator curve and adjustable slope coefficient. Load uses a holding baseline and adjustable room-error coefficient. Combined applies the same room-error correction to the weather baseline. Updated the compensation proposal with formulas and example outputs.

# Implement radiator water temperature compensation

Plan checked against the three selected modes and both radiator model entry points.

- [x] Implement and validate pure weather, load, and combined control laws.
- [x] Integrate shared coordinator control, periodic sampling, startup, reset, and manual ownership.
- [x] Add radiator-only options, a live room target, supply diagnostics, and documentation.
- [x] Verify formula, timing, snapshot, and disabled-mode behavior. Record Home Assistant verification limits.

## Implementation review

- Weather, Load and Combined are opt-in for both radiator models. The coordinator samples on a fixed 10-second grid, preserves manual supply separately, and restores the live room target.
- Checks covered both models with closed and open valves, catch-up over multiple sample points, target changes at a boundary, reset, snapshots, and re-enabling the manual input. All 28 tests passed.
- Local options checks exercised the schemas and handlers. A live Home Assistant UI and reload smoke test remains pending.

## December 11 commit review
- [x] Trace valve, compensation and entity configuration paths.
- [x] Run regression tests and verify findings.

### Review results
All 28 unit tests passed. Startup entity publication precedes the initial compensation sample. A falling supply command also exposes inconsistent return temperature and heat transfer in both radiator models. Verified the latter with a 55 °C radiator and 30 °C supply. Live Home Assistant setup was not exercised.

## Fix December 11 review findings
- [x] Align signed water heat transfer and outlet diagnostics in both radiator models.
- [x] Publish the applied supply after startup restoration and compensation.
- [x] Verify both regressions and run the full suite.

### Fix verification
All 30 unit tests passed. The startup sensor smoke check observed an unknown initial value followed by the compensated supply and matching diagnostics. Both radiator models passed water-side energy balance checks with hotter and cooler supply and a closed valve. Python compilation and whitespace checks passed. Verification used local fixtures rather than a live Home Assistant restart.

## Pipe delay and compensation publication report verification

Scope is verification against the checked-out revision. The plan covers both radiator models and the coordinator's scheduled publication path.

- [x] Confirm the revision and trace both reported paths in the current source.
- [x] Reproduce coarse and fine stepping with a 15-second delay in both models.
- [x] Reproduce a coincident compensation sample and sensor publication, then check the following step.
- [x] Run the regression suite and record the verdict and verification limits.

### Verification results

- Both reports reproduce on local `dev` at `4135b4f`. With a 15-second pipe delay, 70 °C supply, 0.03 kg/s maximum flow and a fully open valve, one 60-second model step records zero water-side heat input and leaves both radiators near 18 °C. Six 10-second steps reach 41.35 °C and 41.83 °C. The coordinator reproduces this difference when weather compensation inserts 10-second steps while holding supply at 70 °C in both runs.
- In both models, a publication exactly at the 70-to-30 °C compensation boundary pairs the new supply and roughly 57 °C return with about +2.72 kW of cached water-side heat input. The next positive-duration step records negative heat input. The result also reproduces when the compensation callback runs before the publication callback.
- All 30 existing unit tests passed. Verification used the local fake-clock coordinator harness and pure-Python models. No runtime code changed or live Home Assistant instance was exercised.

## Fix pipe delay and compensation publication

The plan covers both radiator models, persisted model state, and the scheduled sensor path.

- [x] Share a queue of delayed valve transitions across both radiator models. Split the physical step at each due transition and preserve pending commands across restore, including migration from one-second queue snapshots.
- [x] Use the live supply, return, and effective valve position for the published water-side heat input. Keep the last integrated heat input available to existing model callers.
- [x] Cover coarse stepping, fractional commands, restored delays, and coincident compensation and publication. Run the full suite and review the diff.

### Verification results

- Both models now integrate exactly 45 seconds of flow during the 60-second reproduction with a 15-second delay, whether compensation is disabled or adds 10-second steps. Versus `HEAD`, the previous runs integrated 0 and 40 seconds respectively. The Euler solver still gives slightly different temperatures with different step sizes. A sampled zero-delay run gave identical integration results before and after the change.
- The published heat input follows the current supply, return, and effective valve at the compensation boundary in both callback orders. Model snapshots preserve fractional pending delays and restore older one-second queues.
- All 34 unit tests pass, along with Python compilation and `git diff --check`. Verification used a fake-clock coordinator and local sensor fixtures without a live Home Assistant instance.

# Integration bug and model review (2026-12-22)

Scope: review only; no runtime code changed.

- [x] Read all runtime modules, docs and tests; existing 34 tests pass.
- [x] Reproduce suspected faults against the models and in Home Assistant 2026.10.4.
- [x] Persistence: options changes to external/flow/solar/wind values are overwritten by restored state on reload.
- [x] Persistence: ticks shorter than 30 s keep postponing the delayed save, so it never writes.
- [x] Persistence: restore fallback turns 40% into 100%, and applies sensor bias to the true temperature.
- [x] Persistence: simulated time of day resumes from the snapshot, not the wall clock.
- [x] R2C2 calibration: requested 300 min gives a 3,212 min slow time constant.
- [x] Solver: allowed settings can diverge or raise OverflowError.
- [x] Sensor: 0.1 °C delta misses 0.1 °C steps; suppressed reports still refresh timestamps.
- [x] Services: area/entity targets rejected; reset with no fields does nothing.
- [x] R2C2 default c_air (50,000) contradicts the documented 350,000.

## Persistence fix review

- Live input values are reused only while the settings behind them are unchanged.
- Saves are written every 30 s instead of being postponed. Unload waits for the write.
- Without a snapshot, the true temperature and power number restore the model; the degraded sensor and switch do not.
- Simulated time of day follows the wall clock on resume; the day count is kept.
- Verified: 41 local tests, plus 7 throwaway checks in Home Assistant 2026.10.4 covering reload, restore and save timing. Not tried on a live installation.

## Calibration and solver fix review

- R2C2 calibration solves for `r_ext` from the two-node cooling rate. Unreachable targets give a form error with the usable range.
- Sub-steps now follow every node's total conductance, including weather, infiltration and radiator emission. The Simple model uses exponential solutions.
- Verified at fast corners of the allowed ranges with 300 s ticks, against fine-step references, and through setup and options forms in Home Assistant 2026.10.4.
- Entries calibrated before this fix keep their old `r_ext` until calibrated again.

## Remaining bug fixes review

- Suppressed readings are no longer written to Home Assistant; delta comparison tolerates floating-point error.
- Outdoor override is unavailable while the daily profile is enabled.
- Services accept every target type, and reject targets without a simulator. An empty reset returns to the initial temperature.
- Removed the unused `control_mode` setting. The switch and number both remain available.
- New R2C2 rooms default to c_air 350,000. Existing entries keep their stored value. Documented defaults and ranges now match the code.
- Verified: 56 local tests and 20 throwaway checks in Home Assistant 2026.10.4. Not tried on a live installation.
- Not addressed: radiator output reads about 10% low at 75/65/20, pipe delay also applies on closing, and wind and rain scale all loss paths equally.

## Model accuracy review

- Radiator water is split into 10 elements in series. Output follows the inlet-to-outlet profile, and calibration uses the same model.
- Pipe delay is now the flushing of cooled supply water. Closing stops flow at once, lower flow takes longer, and a warm pipe needs less.
- In R2C2 rooms, wind scales infiltration and rain scales fabric loss. Single-K models still combine both.
- Steady output is within about 3% of the exact closed-form solution (previously 8–24% low), and 1.6% below the 75/65/20 rating.
- Verified: 65 local tests and 22 throwaway checks in Home Assistant 2026.10.4. Not tried on a live installation.
- Results from radiator rooms, and from R2C2 rooms using wind or rain, are not directly comparable with earlier runs.

# Faster-than-real-time runner, proof of concept

- [x] Drive any Home Assistant integration from one simulated clock.
- [x] Run Versatile Thermostat 13.0.0 with the SmartPI plugin, and the generic thermostat.
- [x] Check that repeated runs are identical.
- [x] Compare two minutes with real time.
- [x] Compare 75 minutes with real time.
- [x] Compare variants side by side, with repeats and the range of each score.
- [ ] A Home Assistant page.

## Runner review

- The event loop jumps to the next timer, and wall and monotonic time follow it. No integration is patched.
- Worker jobs run one at a time. Their finishing order otherwise changed the entity order, and the results.
- Clock readings advance by a microsecond. With equal readings SmartPI saw a zero time step and marked its thermal twin unusable, which disabled FF3.
- 75 minutes against real time (one SmartPI valve run, 76 samples): room within 0.022 °C. The valve matched until 50 minutes, where the two runs closed it on opposite sides of a sample, then differed by at most 2 points.
- Adding up to 2 ms of random timer delay to the fast run gave the same kind of difference in 8 of 8 runs (room within 0.026 °C, valve up to 8 points apart). SmartPI is sensitive to millisecond timing, so comparisons need several jittered repeats and a reported spread.
- VTsim is not changed. It still needs `wind_factor` and `rain_factor` set in `tests/sim/engine.py` in place of `weather_k_multiplier`.
- Comparisons run each variant in its own process. Repeats vary sensor noise and timer lateness, and share them between variants.
- Timers now always fire up to 2 ms late, in single runs too. Exactly punctual timers behaved less like the real-time run.
- The temporary folder is kept in memory. SmartPI's frequent saves waited for the disk, and took a three-day comparison from 98 s to 171 s. The samples are identical.

# Room profiles and Home Assistant page

- [x] `profiles.py`: building and heating types, derived from published tables rather than typed-in guesses. Pure Python, usable from the runner and the page.
- [x] Validate each combination: steady loss, output at design temperature, three-hour cool-down against measured homes, floor temperature, radiator rating.
- [x] Let scenarios name a profile.
- [x] Runs from Home Assistant: a manager starts the runner as separate low-priority processes. The live event loop only waits.
- [x] Sidebar page, admin only: choose room, thermostats, schedule and repeats; see progress, chart and score table; cancel; keep past results.
- [x] Copy a thermostat's settings from an existing entry, swapping its entities for simulated ones. Never write to the live entry.
- [x] Test in a temporary Home Assistant, including the page in a browser.

## Review

- 85 tests pass across the full suite with Home Assistant 2026.12.3.
- Tested in a temporary Home Assistant through a browser: both setup routes, copying a generic and a SmartPI thermostat, a mistyped setting, stop, delete, shutdown during a run, and phone and dark views. Originals were unchanged.
- Faults found and fixed that way: settings with special text types could not be saved, and stopped runs left folders in memory.
- Not tested on Home Assistant OS or a small computer.
- Profile limits are listed in docs/room-profiles.md.

# Debug output from fast runs

- [x] Record every state the thermostat's entities write, and its debug log, with simulated times.
- [x] Turn on SmartPI's debug option, and start entries in an order that lets it add its diagnostics sensor.
- [x] Option and download on the page, `--debug` on the command line.
- [x] Changed SmartPI settings on the page now reach SmartPI.

## Review

- Recording leaves the samples identical. SmartPI's own debug option shifts its timing by microseconds, which can move an occasional valve step.
- Tested with SmartPI from the command line and in a browser, including a copied thermostat.

# Actions for agents

- [x] Actions to start, follow, stop and delete comparisons, and to read samples, debug values and logs.
- [x] Compare another version of an integration from a folder below the configuration folder.
- [x] Guide for agents, also returned by `get_agent_guide`.
- [x] Test through ha-mcp on the owner's Home Assistant.
- [ ] Repeat the copy of a thermostat there after the fixes below.
- [x] Copy `over_climate` thermostats with valve regulation, onto a simulated TRV (`trv.py`, `climate.py`).
  - Checked with the owner's Living Room and Dining Room settings (two TRVs), with Versatile Thermostat 13 and SmartPI: the valve holds the degree that was sent.
- [x] Try that copy on the owner's server. The TRV worked, and "Main Bedroom Testing" can now be copied by name.
  - Fault found: SmartPI's boiler water sensor was given the room temperature, so SmartPI held the valve open and did not learn. It now gets the simulated flow temperature, and `get_options` lists the entities of plugin settings too.
- [x] Repeat the Living Room comparison on the owner's server with that fix: water at 70 °C, and SmartPI learned.

## Review

- Every example in the guide was run against a temporary Home Assistant with SmartPI, through its REST API.
- On the owner's server, through ha-mcp, SmartPI defaults ran and could be read. It showed these faults, now fixed: plugins unrelated to the algorithm were copied (a dashboard stopped the run), a plugin entry with the same name made a thermostat ambiguous, a "last seen" sensor was taken for the room temperature, the suggested wait was too long, and SmartPI field names differ by version.

# Simulated TRV for rooms in Home Assistant

- [x] Option when adding a room and under Configure, for radiator models. Direct valve and switch commands are refused while it is on.
- [x] Its settings survive a restart. Comparisons leave it out for thermostats that do not use one.
- [x] Set up a room and a SmartPI thermostat over climate from scratch through the forms, in a temporary Home Assistant.

# Fix the findings of the pull request review (2026-12-22)

- [x] Heat score: each model adds up the heat it delivers (`delivered_joules`), instead of the runner multiplying the final power by the tick.
- [x] Only one comparison can start, also when requests arrive together.
- [x] Stopping at any point before the runner starts leaves a finished record that can be deleted, and no files.
- [x] Copied lists keep repeated values; only entities replaced by the same simulated one are merged.
- [x] The page ignores chart data that arrives after another result was opened.
- [x] The last sample is at the requested duration.
- [x] Also fixed: a second stop request interrupted the clean-up, and a request that was still being prepared could not be stopped.

## Review

- 106 tests pass, 10 of them new. The new run, copy and duration tests fail on the previous code. The page fix was checked with a delayed answer in Node, outside the test suite.
- Over two simulated days the old heat score was within 0.01% at the default 10-second interval, 0.1% at 60 seconds and 3.4% at 300 seconds, so earlier comparisons at the default interval stand.

# Fix the findings of the second review (2026-12-22)

- [x] Taking a sample no longer moves the room forward, which changed the run. Samples between two updates are read from a copy of the model.
- [x] A run stays "running" until its files are written, so it cannot be deleted while they are being made.
- [x] Overshoot: the wording now matches the score, which counts any warming past the target from below, also after the target was lowered.

## Review

- 109 tests pass. The new sampling and deletion tests fail on the previous commit.
- Recording every 60 or 300 seconds for a day still differs by up to 0.01 °C, and by 5 of about 335 valve changes with SmartPI. The samples are timers too, so they shift the simulated timer delays of up to 2 ms.

# Fix the findings of the third review (2026-12-22)

- [x] Samples between two updates follow weather, occupancy, outdoor and flow compensation changes: the coordinator runs its normal update on a copy (`model_now`).
- [x] A result that cannot be saved is reported as failed, with the reason, instead of done.

## Review

- 112 tests pass. The reviewer's wind example gives 17.53, 14.86 and 13.74 °C, as expected.

# Copy a real room, electric heaters (2026-12-22)

Goal: turn a real room's history into a simulated room that responds similarly, and refuse when the data is not good enough. The study is kept outside the repository.

- [x] Add heater lag to the `r2c2` model and constant extra heat to all models
- [x] Build the fitter, `room_fit.py`, with tests
- [x] Set its limits using synthetic rooms, then check the real rooms
- [x] Read history and statistics from Home Assistant, `room_history.py`
- [x] Add the "Copy a real room" form and the `fit_room` action
- [x] Closed-loop test, and tests in a temporary Home Assistant
- [x] Update the documents and the proposal

## Review

- Sound records, 64 synthetic rooms with neighbours, sun and people: the one-hour rise is within 5% for the middle 80%, and every room was called good.
- Closed loop, 40 other rooms, share within 20%: on/off thermostat 95% for warm-up and energy. Simple proportional thermostat 78% for warm-up and 95% for energy, so the warm-up target is missed there.
- Versatile Thermostat with TPI and SmartPI gives nearly the same scores in an original room and its copy.
- Missed: 17 to 22 October is rough with a warning, not refused. A wrong heater power is accepted, because temperatures cannot show it.
- Not checked: a real metered heater, and the form in a browser.
