# Servo-to-Airbrake Mapping Validation Plan

## Purpose

Determine the measured relationship between the electrical servo command, the
servo shaft position, the airbrake angle, and deployment percentage. The
existing `CAM_SERVO_TABLE` is a useful starting point, but it must not be
treated as validated flight calibration until it is measured on the physical
mechanism.

## Definitions

- **PWM command:** pulse width sent to the servo, in microseconds.
- **Servo angle:** measured shaft or horn angle, in degrees.
- **Airbrake angle:** measured panel angle, where 0 degrees is stowed and the
  team-defined maximum is fully deployed.
- **Deployment percentage:**

  `100 * (airbrake_angle - stowed_angle) / (fully_deployed_angle - stowed_angle)`

Deployment percentage describes angular travel unless the team explicitly
chooses projected area as the definition. Angular percentage and aerodynamic
area percentage are not generally the same for a cam linkage.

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
4. At each point, record PWM, measured servo angle, and measured airbrake
   angle.
5. Repeat the sweep from deployed to stowed to measure backlash/hysteresis.
6. Perform at least three sweeps in each direction.
7. Stop immediately on binding, excessive current, unexpected motion, or a
   mechanical limit.
8. Calculate deployment percentage only after the two mechanical endpoints
   are approved.

## Calibration data format

Store the validated result in `docs/lookup_tables/flap2servo.csv` with these
columns:

```text
pwm_us,servo_angle_deg,flap_angle_deg,deployment_percent,direction,trial
```

The runtime table should be generated from averaged measurements, while raw
measurements remain available for traceability.

## Acceptance checks

- Every commanded point remains inside approved mechanical limits.
- Mapping is monotonic in each direction.
- Opening and closing hysteresis is quantified.
- Repeated flap angle is within the tolerance selected by the mechanical team.
- The stowed command is verified after power-up, reset, timeout, and sensor
  fault.

## Current repository observations

- C++ currently maps 0 to 45 degrees of flap travel to 0 to 21.04 degrees of
  cam/servo command through `CAM_SERVO_TABLE`.
- `ServoControllerI2C::rotate_cam` reverses that command before sending it to
  the raw servo driver.
- Python code expects `docs/lookup_tables/flap2servo.csv`, but the calibration
  file is not present on the current `juan/cpp-code` baseline.
- These values require physical verification before flight use.
