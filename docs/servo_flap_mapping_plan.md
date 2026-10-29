# Servo-to-Airbrake Mapping Validation Plan

## Purpose

Determine the measured relationship between the electrical servo command, the
mechanism stroke, and exposed-area percentage. The controller and aerodynamic
model use 0-100% exposed area; servo angle is only an internal actuator value.

## Definitions

- **PWM command:** pulse width sent to the servo, in microseconds.
- **Servo angle:** measured shaft or horn angle, in degrees.
- **Surface stroke:** measured radial travel of the rack-and-pinion surfaces.
- **Exposed area:** combined projected area of all four surfaces outside the
  vehicle body.
- **Deployment percentage:**

  `100 * exposed_area / 130.6 cm2`

The preliminary PDR model defines 100% as 130.6 cm2 of exposed area and a full
surface stroke of 38.5 mm. The actual relationship between PWM, stroke, and
exposed area must be measured because the final geometry may not be perfectly
linear.

## Required information before testing

1. Servo manufacturer and model.
2. Allowed PWM pulse-width range.
3. Servo supply voltage and current limit.
4. Team-approved stowed and fully deployed mechanical stops.
5. Confirmation that loss of control must command the stowed position.
6. CAD dimensions or an assembled mechanism available for measurement.

## Bench procedure

1. Remove aerodynamic loading and secure the mechanism in a test fixture.
2. Start at the confirmed stowed command.
3. Increase the PWM command in small, controlled increments.
4. At each point, record PWM, measured servo angle, surface stroke, and exposed
   area.
5. Repeat the sweep from deployed to stowed to measure backlash/hysteresis.
6. Perform at least three sweeps in each direction.
7. Stop immediately on binding, excessive current, unexpected motion, or a
   mechanical limit.
8. Calculate deployment percentage from measured exposed area only after the
   two mechanical endpoints are approved.

## Calibration data format

Store the validated result in
`docs/lookup_tables/deployment_pwm_calibration.csv` with these columns:

```text
pwm_ticks,pwm_us,servo_angle_deg,stroke_mm,exposed_area_cm2,deployment_percent,direction,trial
```

The runtime table should be generated from averaged measurements, while raw
measurements remain available for traceability.

## Acceptance checks

- Every commanded point remains inside approved mechanical limits.
- Mapping is monotonic in each direction.
- Opening and closing hysteresis is quantified.
- Repeated exposed area is within the tolerance selected by the mechanical
  team.
- The stowed command is verified after power-up, reset, timeout, and sensor
  fault.

## Current repository observations

- The Phase A HIL and Teensy controller communicate in 0-100% exposed-area
  commands.
- The simulated actuator uses the PDR's preliminary 0.164 s full-deployment
  time.
- The firmware does not drive a physical servo in this milestone.
- The percentage-to-PWM calibration file does not exist yet and requires the
  assembled mechanism.
