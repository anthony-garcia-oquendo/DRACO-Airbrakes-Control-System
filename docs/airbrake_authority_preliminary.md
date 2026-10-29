# Preliminary PDR Area-Percentage Airbrake Model

## Purpose

Estimate the apogee authority of the 2026-2027 leading rack-and-pinion
airbrake design using exposed-area percentage instead of the inherited flap
angle model.

## PDR model inputs

The following values come from the 2026-2027 PDR:

- Leading design: rack-and-pinion linear aerodynamic surface deployment.
- Maximum frontal area of the complete deployed cross-section: 43.019 in2.
- Maximum total exposed surface area: 130.6 cm2.
- Preliminary flat-plate drag coefficient: 1.28.
- Full surface stroke: 38.5 mm.
- Pinion pitch radius: 28 mm.
- Approximate full servo travel: 78.8 degrees (reported as 79 degrees in the
  design summary).
- Preliminary full-deployment time: 0.164 s.

The controller-facing variable is `deployment_percent` from 0 to 100. Servo
angle and PWM ticks belong to the hardware interface and are not aerodynamic
state variables.

The 43.019 in2 value includes the vehicle body. Because OpenRocket already
supplies the closed-body drag, the analysis adds only the 130.6 cm2 exposed
airbrake area and does not count the body area twice.

## Equations

For a commanded exposed-area percentage `p`:

```text
p_limited = clamp(p, 0, 100)
A_exposed = 0.01306 * p_limited / 100               [m2]
CdA_increment = 1.28 * A_exposed                    [m2]
F_airbrake = 0.5 * rho * velocity^2 * CdA_increment [N]
```

The closed-vehicle drag from the saved OpenRocket trajectory is retained, and
`F_airbrake` is added as incremental drag after motor burnout.

## Source vehicle

- OpenRocket design: `PDR Final Final (2).ork`
- Saved simulation: `Best (0mph, 7)`
- Motor: AeroTech L1256WS
- OpenRocket closed-airbrake apogee: 1785.089 m (5856.591 ft) AGL
- Burnout: 3.059 s
- Burnout altitude: 369.412 m
- Burnout vertical velocity: 212.306 m/s
- Burnout mass: 13.412 kg
- Maximum saved Mach: 0.631

The component named `Airbrakes` in the OpenRocket file is a tube coupler with a
mass override. It does not provide deployed aerodynamic geometry or an active
airbrake simulation.

## Method

1. Use the saved full-flight OpenRocket trajectory from ignition through
   burnout.
2. Extract the burnout state, closed-vehicle coast drag curve, and reference
   area.
3. Integrate the coast phase to apogee with RK4.
4. Add incremental drag calculated from the requested PDR exposed-area
   percentage.
5. Hold each requested percentage fixed from burnout to apogee so all cases
   have identical initial conditions.

## Results

| Exposed area | Area | Predicted apogee | Reduction from 0% |
|---:|---:|---:|---:|
| 0% | 0.00 cm2 | 1769.397 m / 5805.107 ft | 0 ft |
| 25% | 32.65 cm2 | 1556.225 m / 5105.724 ft | 699.383 ft |
| 50% | 65.30 cm2 | 1407.449 m / 4617.615 ft | 1187.492 ft |
| 75% | 97.95 cm2 | 1296.629 m / 4254.033 ft | 1551.074 ft |
| 100% | 130.60 cm2 | 1210.303 m / 3970.811 ft | 1834.296 ft |

The same-model preliminary control-authority range is:

```text
559.093 m = 1834.296 ft
```

The 0% result is 15.692 m (0.879%) below the saved OpenRocket apogee, which
provides a useful closed-case baseline check.

## Interpretation

- The closed vehicle is near the upper end of the 4,000-6,000 ft AGL mission
  range.
- The PDR preliminary 100% area model predicts an apogee of approximately
  3971 ft, very close to the lower end of that range.
- Intermediate percentages do not produce evenly spaced apogees. The
  percentage-to-apogee relationship is nonlinear even though exposed area is
  defined linearly.
- A closed-loop controller can command intermediate exposed-area percentages,
  while the hardware interface separately maps those percentages to the
  measured servo/PWM positions.

## Limitations requiring closure

- The PDR value `Cd = 1.28` is a preliminary flat-plate value used for design
  load calculations at Mach 0.6, not a CFD-validated full flight drag map.
- The model assumes drag area scales linearly with exposed-area percentage.
- Airframe interference, compressibility, angle of attack, leakage, and
  surface-to-surface interaction are not included.
- The fixed-percentage cases assume immediate deployment at burnout and omit
  the reported 0.164 s actuator response.
- Exact percent-area-to-PWM calibration points are not specified in the PDR
  and must be measured on the assembled mechanism.
- Wind, dispersions, sensor error, and controller behavior are not part of the
  fixed-percentage authority calculation.

The next aerodynamic input should be a CFD or test-derived `CdA` table indexed
by Mach number and exposed-area percentage. The next hardware input should be
measured PWM ticks for known exposed-area percentages.
