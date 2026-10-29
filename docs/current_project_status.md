# DRACO Airbrakes Software and HIL Status

## Purpose of this document

This document is the central guide to the airbrake software work completed on
branch `yahir/hil-validation`. It separates inherited code from new work,
explains the current architecture, records repeatable build/test commands, and
states the limitations that must be resolved before flight use.

## Current milestone

The project has a working digital closed-loop HIL architecture running at
20 Hz:

```text
Host computer: real-time rocket plant
  altitude, velocity, acceleration
                 |
                 | STATE packet every 0.05 s
                 v
Teensy 4.1: apogee predictor + controller
                 |
                 | CMD packet: 0-100% deployment
                 v
Host computer: PDR drag model + next rocket state
                 |
                 +--> CSV flight and timing log
```

The loop has run successfully both in host-only mock mode and with the
controller executing on a physical Teensy 4.1. Phase A migrated the controller
interface from the inherited 0-45 degree convention to 0-100% exposed area.

## What came from the previous team

The following files or ideas existed before this work and remain useful as the
reference implementation:

| Inherited item | Current role |
|---|---|
| `src-cpp/sitl_main.cpp` | Original software-in-the-loop simulation. It remains unchanged. |
| `src-cpp/physics_engine.cpp/.h` | Previous flap-angle drag and RK4 apogee model. |
| `src-cpp/pid_controller.cpp/.h` | Previous 0-45 degree controller and slew limiter. |
| `src-cpp/KalmanFilter.cpp/.h` | Existing state-estimation implementation. |
| Mini-motor burnout state and 220 m target | Transitional HIL scenario used to preserve a known test case. |
| Closed-vehicle drag baseline | Temporarily reused by the Phase A PDR HIL model. |

The inherited code is still compiled by its original unit tests so regressions
can be detected. It is not presented as the final 2026-2027 flight model.

## New work on `yahir/hil-validation`

### Real-time and serial HIL

| New item | Purpose |
|---|---|
| `src-cpp/hil_simulator.cpp` | Standalone 20 Hz real-time host demonstration. |
| `src-cpp/hil_serial_simulator.cpp` | Cross-platform host plant with mock and Teensy serial modes. |
| `src/devices/Teensy/teensy_hil_controller/` | Teensy 4.1 controller firmware. |
| `src-cpp/build_windows_gcc.bat` | Reproducible MSYS2/UCRT64 Windows build. |

### PDR percentage model

| New item | Purpose |
|---|---|
| `src-cpp/pdr_physics_engine.cpp/.h` | Host PDR exposed-area drag and apogee functions. |
| `src-cpp/pdr_controller.cpp/.h` | Host 0-100% controller and deployment-rate limiter. |
| Teensy copies of both modules | Same equations compiled for the microcontroller. |
| `analysis/airbrake_authority.py` | Reads the current OpenRocket file and estimates fixed deployment cases. |

### Verification and documentation

| New item | Purpose |
|---|---|
| `src-cpp/tests/test_pdr_area_controller.cpp` | Unit tests for area, drag, apogee, controller, and rate limits. |
| `src-cpp/tests/test_hil_mock.py` | Full synchronized mock HIL integration test. |
| `src-cpp/tests/run_software_tests.sh` | Builds and runs inherited, host PDR, Teensy PDR, and integration tests. |
| `docs/hil_validation_plan.md` | Test layers, failsafe concept, and full-flight needs. |
| `docs/servo_flap_mapping_plan.md` | Planned percentage-to-PWM physical calibration. |
| `docs/airbrake_authority_preliminary.md` | Current fixed-percentage authority analysis. |

## PDR airbrake model

The aerodynamic command is exposed-area percentage, not flap angle:

```text
deployment_percent = clamp(command, 0, 100)
exposed_area_m2 = 0.01306 * deployment_percent / 100
incremental_CdA = 1.28 * exposed_area_m2
incremental_drag = 0.5 * air_density * velocity^2 * incremental_CdA
```

PDR inputs currently used:

- Maximum exposed area: 130.6 cm2.
- Preliminary flat-plate drag coefficient: 1.28.
- Full surface stroke: 38.5 mm.
- Preliminary full-deployment time: 0.164 s.

The percentage-to-PWM relationship is intentionally not invented. It must be
measured on the assembled rack-and-pinion mechanism.

## Serial protocol version 2

Host to Teensy:

```text
STATE,sequence,time_s,altitude_m,velocity_mps,acceleration_mps2
```

Teensy to host:

```text
CMD,sequence,deployment_percent,calculation_time_us
```

The host sends `INFO` and requires:

```text
READY,TEENSY_HIL,2,20,220.000
```

This version check prevents old angle-domain firmware from being interpreted
as percentage-domain firmware.

## Current OpenRocket authority analysis

The current-year OpenRocket design provides the boost trajectory and burnout
state. The PDR area model is then applied during coast.

| Fixed deployment | Preliminary apogee |
|---:|---:|
| 0% | 5805.1 ft |
| 25% | 5105.7 ft |
| 50% | 4617.6 ft |
| 75% | 4254.0 ft |
| 100% | 3970.8 ft |

The preliminary 0-100% authority range is approximately 1834.3 ft. This is an
engineering estimate, not a validated flight envelope.

## Build and test commands

Run all automated tests from the repository root on macOS:

```text
CXX=/Applications/Xcode.app/Contents/Developer/Toolchains/XcodeDefault.xctoolchain/usr/bin/clang++ \
SDKROOT=/Applications/Xcode.app/Contents/Developer/Platforms/MacOSX.platform/Developer/SDKs/MacOSX.sdk \
src-cpp/tests/run_software_tests.sh
```

Expected final message:

```text
All DRACO software tests passed.
```

Build the host program on Windows from MSYS2 UCRT64:

```text
cd /c/Users/yahir/Downloads/DRACO_HIL_Windows/host_simulator
./build_windows_gcc.bat
```

Run without hardware:

```text
./hil_serial_simulator.exe --mock
```

Run with the Teensy on COM7:

```text
./hil_serial_simulator.exe --port COM7
```

For the firmware:

1. Open `teensy_hil_controller.ino` in Arduino IDE.
2. Select Teensy 4.1 and USB type `Serial`.
3. Press **Verify**.
4. Connect the board and press **Upload**.
5. Close Serial Monitor before the host HIL opens COM7.

## Verification evidence to date

- 15 inherited physics/PID unit tests pass.
- 18 host PDR percentage-model unit tests pass.
- The same 18 tests pass against the Teensy source copies.
- Mock HIL validates 99 synchronized flight samples.
- Mock and standalone simulations track approximately five seconds of
  simulated coast with approximately five seconds of real elapsed time.
- Physical Teensy HIL completed a full run at 20 Hz with approximately
  9-11 ms USB round-trip time before the percentage migration.
- The percentage-domain firmware source passes native syntax and parity tests;
  it still requires Arduino Verify/Upload and a new physical Teensy run.

## Known limitations

1. The Phase A HIL starts at burnout, not ignition.
2. The HIL still uses the inherited mini-motor mass, closed-body drag baseline,
   and 220 m target.
3. The current-year motor thrust curve and changing propellant mass are not yet
   part of the real-time plant.
4. `Cd = 1.28` is a preliminary flat-plate load value, not a CFD-validated map
   across Mach and deployment percentage.
5. The controller gains are preliminary and have not been retuned for the
   current vehicle.
6. The physical percentage-to-PWM mapping has not been measured.
7. The firmware does not yet drive the servo or read the BMP390/IMU during HIL.
8. Sensor failsafes, watchdog behavior, and the Teensy buzzer are not yet
   implemented.
9. Wind, dispersion, sensor noise, and Monte Carlo validation are not part of
   the final HIL model yet.
10. The latest percentage-domain firmware has not yet completed the repeated
    hardware reliability test on Windows.

## Recommended next sequence

1. Verify and upload protocol-version-2 firmware on the Windows Teensy setup.
2. Rebuild the Windows host and run `--mock`.
3. Run the physical Teensy HIL ten times and preserve every CSV/error log.
4. Confirm the final exposed-area geometry with the mechanical team.
5. Add the full 2026-2027 vehicle from ignition through apogee.
6. Retune the percentage-domain controller.
7. Add sensor validation, failsafe, watchdog, and buzzer logic.
8. Calibrate PWM versus measured exposed area using the physical mechanism.

## Git status at this milestone

- Parent branch: `juan/cpp-code`.
- Working branch: `yahir/hil-validation`.
- HIL validation foundation: `1c8278e`.
- Preliminary authority endpoints: `2ffcc34`.
- PDR percentage analysis: `e5bb03f`.
- Phase A percentage migration: `da9fb64`.
- These commits are local; no push or pull request has been made yet.
