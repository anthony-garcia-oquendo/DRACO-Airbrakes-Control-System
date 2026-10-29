# HIL Validation and Safety Plan

## Current validated milestone

The host computer advances the post-burnout rocket plant at 20 Hz, sends state
data to a Teensy 4.1, receives an airbrake command, applies that command to the
simulated actuator/plant, and records a CSV log.

Phase A uses protocol version 2 and expresses the controller command as 0-100%
of the PDR's 130.6 cm2 maximum exposed area. The firmware and host reject
incompatible protocol versions instead of mixing angle and percentage units.

This validates the digital controller HIL architecture. It does not yet
validate the physical rocket model, sensor chain, servo, or airbrake mechanism.
The closed-vehicle baseline and mass are still the inherited mini-motor values;
the new PDR model currently replaces only the incremental airbrake drag.

## Test layers

### Unit tests

- Atmospheric drag and exposed-area percentage effects.
- Apogee prediction.
- PID output limits and integral protection.
- Actuator slew-rate and hard limits.
- Percentage-to-PWM interpolation after physical calibration.
- Sensor validity and failsafe decision functions.

### Software integration test

- Run the entire synchronized plant/controller loop with `--mock`.
- Require real elapsed time to track simulated time.
- Validate CSV completeness and finite values.
- Validate all controller and actuator limits.

### Hardware controller integration test

- Run host-to-Teensy serial HIL repeatedly.
- Record completed runs, startup failures, mid-run timeouts, response time, and
  missed sequence numbers.
- Compare hardware results with mock-controller results under the same inputs.

### Electromechanical integration test

- Add physical servo and airbrake mechanism only after calibration and safe
  mechanical limits are approved.
- Confirm stow behavior on startup, reset, invalid sensor data, stale data, and
  communication loss.

## Proposed failsafe behavior

The exact safe position must be approved by the mechanical and systems teams.
The current assumption is that 0% exposed area means fully stowed.

Latch a `FAULT` state when any of the following occurs:

- Sensor initialization failure.
- Non-finite or out-of-range measurement.
- Stale measurement or communication timeout.
- Impossible jump in altitude, velocity, or acceleration.
- Excessive disagreement between independent state estimates.
- Invalid actuator command or actuator feedback outside its limits.

When faulted:

1. Command the approved safe/stowed actuator position.
2. Stop active PID updates and clear accumulated PID state.
3. Record fault reason and time.
4. Activate the fault buzzer pattern.
5. Require an explicit reset; do not silently return to active control.

## Buzzer events

- Power-on: one short tone.
- Sensor initialization complete: two short tones.
- System armed: three short tones.
- Fault/failsafe: repeating distinct warning tone.
- Test complete/disarmed: one long tone.

The repository's current `Buzzer` implementation targets Linux PWM. A Teensy
implementation must use a configured pin and the correct active/passive buzzer
driver after the hardware is identified.

## Full-flight real-time model requirements

The current plant starts at motor burnout. Starting at ignition requires:

- Approved target apogee and whether it is AGL or MSL.
- Motor thrust curve and burn time.
- Wet mass, propellant mass, and burnout mass.
- Launch rail assumptions.
- Aerodynamic configuration during boost.
- Launch-site atmospheric inputs.
- Flight phases: on-pad, boost, coast, apogee, and descent.

Boost acceleration must include thrust and changing mass. Setting the initial
altitude to zero without adding propulsion would not represent a launch.

The existing OpenRocket CSV can be used as a reference trajectory and to
validate phase timing. A simple replay alone is not a closed-loop plant because
airbrake commands cannot change prerecorded data.
