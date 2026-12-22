# Room profiles

Ready-made rooms for seven British building types and four kinds of heating. They are offered when you add a simulated room, on the Heating Simulator page, and in [scenario files](simrunner.md).

Every profile is the same 4 × 5 m living room, 2.4 m high, beside rooms at the same temperature. The settings are calculated in `profiles.py` from published figures. You can adjust them afterwards under **Configure**.

## Results

The last four columns show how far the room cools in three hours with the heating off (°C, at 15 °C above outdoors), then how long it takes to warm from 17 to 21 °C (hours).

| Building | Heat loss (W/K) | At -3 °C outside (W/m²) | Boiler radiator | Heat pump radiator | Underfloor | Electric |
|---|---|---|---|---|---|---|
| Victorian terrace, solid brick | 44.5 | 53 | 3.44 / 1.4 | 3.13 / 1.1 | 0.59 / 5.0 | 4.52 / 0.7 |
| Victorian, insulated inside | 35.5 | 43 | 2.47 / 1.9 | 2.27 / 1.3 | 0.71 / 5.1 | 3.28 / 1.0 |
| 1930s-60s semi, empty cavity | 45.4 | 55 | 3.45 / 1.0 | 3.23 / 1.0 | 0.66 / 4.8 | 4.64 / 0.7 |
| 1930s-60s semi, filled cavity | 37.1 | 44 | 2.77 / 1.3 | 2.61 / 1.3 | 0.50 / 6.0 | 3.81 / 0.9 |
| Modern masonry | 28.7 | 34 | 2.06 / 1.9 | 1.94 / 2.0 | 0.36 / 8.7 | 2.89 / 1.4 |
| Modern timber frame | 27.8 | 33 | 1.80 / 1.6 | 1.70 / 1.6 | 0.46 / 6.1 | 2.49 / 1.4 |
| Flat | 24.8 | 30 | 1.73 / 3.4 | 1.61 / 2.6 | 0.28 / 9.9 | 2.39 / 1.4 |

## What was checked

`tests/test_profiles.py` repeats these checks.

- Simulated heat loss matches the sum of the room's surfaces and ventilation within 2%.
- Every combination holds 21 °C with -3 °C outside, a typical English design temperature.
- Rooms with a boiler and radiator cool within the range measured in [193 British homes](https://discovery.ucl.ac.uk/10153333/1/energies-15-05304-v2.pdf): 0.53 to 3.52 °C in three hours.
- Radiators are sizes sold in a manufacturer's catalogue, with its tested output, weight and water content.
- Heated floors stay at or below 29 °C.

All 21 water-heated combinations were also run with Versatile Thermostat and SmartPI. Well-insulated rooms with underfloor heating overshot by 1.2 to 1.7 °C on the second day. In an eight-day run the four affected rooms stayed within 0.1 °C of the target after day five. Allow about five learning days for underfloor heating.

## Limits

- The profiles cool faster than most measured homes. The study's average was 1.54 °C (1.7 for houses, 1.43 for flats), against 1.7 to 3.5 °C here. It measured whole homes, not one living room.
- Warm-up time has no comparable set of measurements behind it. It depends on spare heating capacity: 15 W/m² for radiators and electric heaters, 15% for underfloor heating. Those two figures are design choices.
- The heat capacity of air and furniture comes from one [measured building](https://backend.orbit.dtu.dk/ws/files/126769045/modelselection09.pdf).
- Underfloor output comes from one manufacturer's table, read from a search extract and assuming a 20 °C room.
- Sun, occupants and changing wind are off. Add them in the room's settings.

Use the profiles to compare thermostats in plausible rooms. To predict your own room, use the [calibration settings](configuration.md).

## Sources

- Walls, floors, windows, thermal bridges and mass: [RdSAP 10](https://bregroup.com/documents/d/bre-group/rdsap-10-specification-10-06-2025). Older walls use [measured values](https://assets.publishing.service.gov.uk/media/5a804b9eed915d74e33f99a7/In-situ_u-values_final_report.pdf).
- Ventilation and wind: [SAP 10.2](https://files.bregroup.com/SAP/SAP%2010.2%20-%2011-04-2023.pdf)
- Radiators: [Stelrad Compact with Style](https://www.specifiedby.com/stelrad/compact-with-style/Stelrad_Compact-with-Style_Technical_PDS.pdf)
- Underfloor heating: [Timoleon](https://www.specifiedby.com/timoleon/staple-underfloor-heating/Timoleon_Staple_Technical_TX106-DataSheet.pdf) and [Danfoss](https://assets.danfoss.com/documents/100650/AG000086464394en-010201.pdf)
- Outdoor design temperatures: [MCS](https://heatloadcalculator.mcscertified.com/docs/reference-sources/design-conditions)
