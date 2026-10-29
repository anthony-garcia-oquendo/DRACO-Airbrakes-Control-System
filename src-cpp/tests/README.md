# DRACO Software and HIL Tests

## Automated software tests

From `src-cpp`, run:

```text
bash tests/run_software_tests.sh
```

The script compiles and runs:

1. Unit tests against the inherited host physics and PID sources.
2. Unit tests for the new PDR exposed-area percentage model.
3. The same PDR tests against the Teensy copies of those sources.
4. A synchronized 20 Hz mock HIL integration test.

The integration test uses a temporary directory, validates the generated CSV,
checks 0-100% commands and the corresponding 0-130.6 cm2 exposed area, and
requires real elapsed time to track simulated time.

Set `CXX` to choose a compiler when required:

```text
CXX=g++ bash tests/run_software_tests.sh
```

## Hardware reliability test

Close Arduino Serial Monitor before starting. From MSYS2 UCRT64 in `src-cpp`,
run:

```text
bash tests/run_hardware_reliability.sh ./hil_serial_simulator.exe COM7 10
```

Replace `COM7` with the Teensy port. The script performs ten complete HIL runs,
preserves console output and CSV evidence for every run, and writes a summary
with the number of successes and failures.

An occasional timeout is a failed test result and should be investigated; it
must not be hidden by silently increasing the timeout.
