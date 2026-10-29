# Preliminary 0% vs. 100% Airbrake Authority

## Purpose

Estimate the maximum theoretical apogee range between fixed 0% deployment and
fixed 100% deployment using the 2027 PDR OpenRocket design.

## Source vehicle

- OpenRocket design: `PDR Final Final (2).ork`
- Saved simulation: `Best (0mph, 7)`
- Motor: AeroTech L1256WS
- OpenRocket version saved in the file: 23.09
- OpenRocket closed-airbrake apogee: 1785.089 m (5856.591 ft) AGL
- Burnout: 3.059 s
- Burnout altitude: 369.412 m
- Burnout vertical velocity: 212.306 m/s
- Burnout mass: 13.412 kg
- Maximum saved Mach: 0.631

The component named `Airbrakes` in the OpenRocket file is a tube coupler with a
mass override. It does not provide a deployed aerodynamic geometry or active
airbrake simulation.

## Method

1. Use the saved full-flight OpenRocket trajectory from ignition through
   burnout.
2. Extract the exact burnout state, OpenRocket coast-phase drag coefficient,
   and reference area.
3. Integrate the coast phase to apogee with RK4.
4. For 0%, add no incremental airbrake drag.
5. For 100%, add the Mach-dependent difference between the inherited DRACO
   45-degree and 0-degree `Cd * area` tables.
6. Use the same vehicle, mass, atmosphere, burnout state, and numerical method
   for both cases.

## Results

| Case | Flap angle | Predicted apogee |
|---|---:|---:|
| OpenRocket saved baseline | Not aerodynamically deployed | 1785.089 m / 5856.591 ft |
| Analysis model, 0% | 0 deg | 1769.397 m / 5805.107 ft |
| Analysis model, 100% | 45 deg | 1192.989 m / 3914.007 ft |

The same-model preliminary authority range is:

```text
576.407 m = 1891.100 ft
```

The analysis model's 0% result is 15.692 m (0.879%) below the saved OpenRocket
apogee, which provides a useful baseline check.

## Interpretation

- The closed vehicle is near the upper end of the 4,000-6,000 ft AGL mission
  range.
- The inherited 100% airbrake model predicts an apogee slightly below 4,000 ft.
- A controller could theoretically target intermediate altitudes by varying
  deployment, but the result must not be used as a final flight envelope yet.

## Limitations requiring closure

- The inherited airbrake drag/area tables are from the prior configuration and
  have not been validated for the 2027 airbrake geometry.
- Those tables stop at Mach 0.54 and are clamped above that value; this vehicle
  reaches Mach 0.631.
- The calculation assumes immediate fixed deployment at burnout and does not
  include measured servo travel time or mechanical hysteresis.
- The OpenRocket file does not natively model the deployed airbrake geometry.
- Wind, dispersions, sensor error, and controller behavior are not part of this
  two-endpoint authority calculation.

The next required mechanical/aerodynamic input is a validated 2027 incremental
drag table as a function of Mach and deployment percentage. Once supplied, the
same analysis can be rerun without changing the OpenRocket boost trajectory.
