# Teensy HIL Controller

This sketch runs the DRACO airbrake apogee predictor and PI controller on a
Teensy 4.1. The flight plant remains on the host computer. No servo is driven
by this first HIL milestone.

## Architecture

```text
Host flight simulator
        | STATE packet every 50 ms
        v
Teensy 4.1 predictor + controller
        | CMD packet
        v
Host applies the exposed-area percentage and advances the flight physics
```

## Protocol

Host to Teensy:

```text
STATE,sequence,time_s,altitude_m,velocity_mps,acceleration_mps2
```

Example:

```text
STATE,42,2.100,200.500,45.200,-10.300
```

Teensy to host:

```text
CMD,sequence,deployment_percent,calculation_time_us
```

Example:

```text
CMD,42,75.000,1840
```

The Teensy also accepts:

```text
PING
INFO
RESET
```

It responds with `PONG`, the protocol/version `READY` line, or
`STATUS,RESET_OK`. A communication gap longer than 250 ms resets the controller
state and produces `STATUS,TIMEOUT`.

## Current configuration

- Controller period: 0.05 s (20 Hz)
- Target apogee: 220 m (mini-motor simulation)
- Controller output: 0-100% exposed airbrake area
- Maximum exposed area: 130.6 cm2 from the 2026-2027 PDR
- Preliminary flat-plate drag coefficient: 1.28
- Preliminary full-deployment time: 0.164 s
- USB mode: Serial
- Actuator: not connected or commanded in this milestone

The closed-vehicle baseline still comes from the inherited mini-motor model.
The target, vehicle mass, baseline drag, and controller gains must be replaced
or retuned when the full 2026-2027 launch model is integrated.

## Arduino IDE setup

1. Add `https://www.pjrc.com/teensy/package_teensy_index.json` to the Arduino
   IDE Additional Boards Manager URLs.
2. Install the Teensy board package.
3. Select `Teensy 4.1` and USB type `Serial`.
4. Open `teensy_hil_controller.ino`.
5. Use Verify to compile without hardware, or Upload when a data-capable USB
   cable and the Teensy are connected.

## Manual serial checks

After upload, the board announces:

```text
READY,TEENSY_HIL,2,20,220.000
```

Send `PING` followed by a newline and expect `PONG`. Send `INFO` and require
`READY,TEENSY_HIL,2,20,220.000`. Then send a `STATE` packet and confirm the
returned `CMD` has the same sequence number.

## Host simulator

The companion program is `src-cpp/hil_serial_simulator.cpp`. It leaves the
original SITL and Makefile unchanged.

Build it from `src-cpp`:

```text
g++ -std=c++17 -Wall -Wextra -Wpedantic -O2 -I. \
    hil_serial_simulator.cpp pdr_physics_engine.cpp pdr_controller.cpp \
    -o hil_serial_simulator
```

Run the complete 20 Hz simulation without a Teensy:

```text
./hil_serial_simulator --mock
```

After uploading the firmware and connecting a data-capable USB cable, find the
Teensy port with `ls /dev/cu.usbmodem*`, then run:

```text
./hil_serial_simulator --port /dev/cu.usbmodemXXXX
```

On Windows, open MSYS2 UCRT64 in `src-cpp` and run:

```text
./build_windows_gcc.bat
./hil_serial_simulator.exe --mock
./hil_serial_simulator.exe --port COM7
```

Replace `COM7` with the port reported by Arduino IDE. Arduino Serial Monitor
must be closed before the host simulator opens the port.

The hardware mode performs a `PING`/`PONG` handshake, requires percentage
protocol version 2, resets the controller, sends one `STATE` packet per 50 ms
simulation step, and requires a matching `CMD` response within 250 ms. It
stops with an error instead of continuing with a stale airbrake command if
communication is lost.

Both modes write `hil_serial_flight_log.csv`. The log includes controller
calculation time and complete USB round-trip time.

Automated unit, mock integration, and repeated hardware-test instructions are
in `src-cpp/tests/README.md`.
