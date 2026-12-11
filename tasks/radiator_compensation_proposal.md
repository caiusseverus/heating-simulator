# Optional radiator flow-temperature compensation

Design notes for radiator supply-temperature compensation.

## Recommendation

Add a pure-Python flow controller shared by `radiator` and `r2c2_radiator`,
owned by `HeatingSimulator`. Retain the existing radiator thermal equations.
Default compensation to disabled so existing configurations retain their behavior.

Keep flow compensation separate from linear/PWM valve control. A fully open
valve permits compensation-only experiments; existing external TRV controllers
can continue manipulating the valve while supply temperature varies.

## Control laws

Define error `e = target_room_temperature - feedback_room_temperature`.

- Disabled: retain existing fixed/bound flow temperature and manual override.
- Weather: `weather_flow = 30 + weather_coefficient * (20 - outdoor_temperature)`, with temperatures in °C. The built-in radiator curve pivots at 20 °C outdoors and 30 °C supply. The adjustable coefficient increases supply more steeply as outdoor temperature falls.
- Load: `raw_flow = load_base_temperature + load_coefficient * e`. The baseline supplies holding heat at zero error. The adjustable coefficient sets how much extra supply temperature a cold room requests and how much a warm room subtracts.
- Combined: `raw_flow = weather_flow + load_coefficient * e`. The weather coefficient sets the baseline; the load coefficient adds signed feedback using the same room error as Load mode. Both coefficients remain independently adjustable. This models weather feedforward plus room feedback with manually tuned coefficients.

In Weather mode, `raw_flow = weather_flow`. Clamp the final raw output to the configured limits in every automatic mode. If output is already at the upper limit, neither coefficient can raise it further. If Load mode struggles close to target, check the baseline as well as the gain because the proportional correction shrinks as the error approaches zero.

At 5 °C outdoors, a weather coefficient of 1.4 gives 51 °C supply. With a 1 °C room error and a load coefficient of 8 °C supply per °C room error, Combined gives 59 °C. Load alone with a 40 °C baseline gives 48 °C. These are examples for verification rather than calibrated defaults.

Validate finite settings, ordered flow limits, and nonnegative coefficients.

Proportional load control can have steady-state error: the baseline may not
supply the heat needed at zero error. Optional PI control could remove that
error later, but requires anti-windup, reset/restore rules, and handling of
closed valves or disabled heat. Do not silently introduce integral behavior.

## Inputs and configuration

Add a radiator-only Compensation options page. Settings: disabled/weather/load/
combined mode; flow limits; weather coefficient in Weather and Combined; load
baseline in Load; load coefficient in Load and Combined; feedback source and
controller interval.
Start with a live, persisted room-target number for load and combined modes.
Optional numeric target binding can follow; climate attribute binding needs an
explicit policy for single versus dual targets and HVAC-off state.

Use the existing resolved model outdoor temperature, including its configured
entity/fixed/profile source. Do not create a second weather input or confuse
temperature compensation with wind/rain heat-loss disturbances.

For a small first implementation use true model air temperature as feedback,
clearly labelled ideal feedback. The current sensor imperfection pipeline lives
in `TemperatureSensor`; using the published sensor instead introduces its actual
lag/reporting behavior and needs deliberate subscription/startup handling. Add
that as an explicit later option rather than inadvertently bypassing imperfections.

## Ownership and timing

Route flow writes through coordinator methods. In compensation modes suppress
external flow-temperature writes and make the existing override unavailable.
Retain its identity and legacy behavior when compensation is disabled. Changing
to manual operation should be explicit, never an automatic consequence of a
slider write. Preserve manual configuration separately from calculated flow.

After startup restoration and bound-input synchronization, recompute derived
flow from restored thermal state and current inputs. Do not treat a restored
automatic output as authoritative. Reset should recompute the output too.
For future bound inputs, define last-valid retention, startup fallback, unavailable
status, and finite-value rejection explicitly; never convert unavailable to zero.

Use a fixed 10-second sampling interval independent of sensor publication. Hold output between controller boundaries. `_advance_to()` must
process elapsed physics and crossed controller boundaries chronologically using
monotonic time, including delayed callbacks. Apply new external inputs only after
advancing to their event timestamp. Define same-timestamp ordering consistently.
Arbitrary valve events must not add extra feedback samples. Outdoor profile values
must be refreshed consistently at controller boundaries.

## Diagnostics and limits

Expose applied flow as a standalone sensor, plus weather base, room error,
load trim, raw flow, mode, feedback source, and limiting/input status as attributes
or diagnostics. Keep the temperature number for manual input only.

Current physics models radiator energy storage, not boiler/pump/cycling behavior.
Reducing supply temperature does not actively cool a hot radiator: inlet heat is
clamped to nonnegative values. Minimum flow is not an off command. Defer warm-
weather shutdown, heat-source lag, boiler modulation limits, efficiency estimates,
and shared multi-room boiler control to separately specified work.

## Implementation and verification sequence

1. Implement pure control laws and configuration validation with exact formula,
   pivot, clamp, negative-error, and independence tests.
2. Add coordinator flow ownership and fixed sampling with fake-clock tests for
   input changes, missed boundaries, unrelated event traffic, startup and reset.
3. Add options, target number, diagnostics, translations, and documentation.
4. Verify disabled-mode equivalence and existing PWM timing regressions. Compare
   both radiator models under outdoor steps, target changes, occupancy and solar
   gains; compare against a finer numerical reference where appropriate.
5. Validate setup/reload, source ownership, entity availability, and restoration
   inside Home Assistant before release.

Exploration verification: reviewed coordinator, flow override, config flow,
sensor pipeline and both radiator implementations; independent design review;
`python3 -m unittest discover -s tests -v` passes all 10 existing tests. No live
Home Assistant validation or compensation implementation was performed.

## Background sources

- Riello FAMILY documents a radiator heating curve with an adjustable KT coefficient:
  https://www.riello.com/international/products/residential-boilers?action=download&id=20187644-4740c11b20e86913940e904d5fd9e398#page=14

- Viessmann describes weather curves and slope/level adjustment:
  https://www.viessmann.com.au/en/knowledge/tips-and-tutorials/set-heating-curve.html
- Vaillant describes load compensation using actual room temperature:
  https://www.vaillant.co.uk/advice/glossary/load-compensation/

The equations and architecture above are proposed simulator behavior, not an
attempt to reproduce a particular manufacturer's control algorithm.
