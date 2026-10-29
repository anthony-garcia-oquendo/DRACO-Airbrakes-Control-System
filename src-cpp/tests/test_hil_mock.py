#!/usr/bin/env python3

import csv
import math
import pathlib
import subprocess
import sys
import tempfile
import time


EXPECTED_COLUMNS = {
    "Time(s)",
    "Alt(m)",
    "Vel(m/s)",
    "Accel(m/s2)",
    "Unbraked_Pred(m)",
    "Controller_Command(deg)",
    "Actual_Flap(deg)",
    "Actual_Servo(deg)",
    "Controller_Time(us)",
    "Round_Trip_Time(us)",
}


def fail(message: str) -> None:
    raise AssertionError(message)


def as_finite(row: dict[str, str], column: str) -> float:
    value = float(row[column])
    if not math.isfinite(value):
        fail(f"{column} contains a non-finite value")
    return value


def main() -> int:
    if len(sys.argv) != 2:
        print(f"Usage: {sys.argv[0]} /path/to/hil_serial_simulator", file=sys.stderr)
        return 2

    executable = pathlib.Path(sys.argv[1]).resolve()
    if not executable.is_file():
        print(f"Simulator not found: {executable}", file=sys.stderr)
        return 2

    with tempfile.TemporaryDirectory(prefix="draco-hil-test-") as temporary_directory:
        start = time.monotonic()
        result = subprocess.run(
            [str(executable), "--mock"],
            cwd=temporary_directory,
            text=True,
            capture_output=True,
            timeout=15,
            check=False,
        )
        wall_time = time.monotonic() - start

        if result.returncode != 0:
            print(result.stdout)
            print(result.stderr, file=sys.stderr)
            fail(f"mock HIL exited with status {result.returncode}")

        if "Controller mode: MOCK" not in result.stdout:
            fail("simulator did not report MOCK controller mode")
        if "FINAL APOGEE" not in result.stdout:
            fail("simulator did not reach and report apogee")
        if not 4.0 <= wall_time <= 7.0:
            fail(f"simulation was not synchronized to real time: {wall_time:.3f} s")

        log_path = pathlib.Path(temporary_directory) / "hil_serial_flight_log.csv"
        if not log_path.is_file():
            fail("mock HIL did not create hil_serial_flight_log.csv")

        with log_path.open(newline="", encoding="utf-8") as log_file:
            reader = csv.DictReader(log_file)
            if reader.fieldnames is None or set(reader.fieldnames) != EXPECTED_COLUMNS:
                fail(f"unexpected CSV columns: {reader.fieldnames}")
            rows = list(reader)

        if len(rows) < 90:
            fail(f"expected at least 90 flight samples, received {len(rows)}")

        previous_time = -1.0
        for index, row in enumerate(rows):
            simulation_time = as_finite(row, "Time(s)")
            command = as_finite(row, "Controller_Command(deg)")
            flap = as_finite(row, "Actual_Flap(deg)")
            servo = as_finite(row, "Actual_Servo(deg)")
            as_finite(row, "Alt(m)")
            as_finite(row, "Vel(m/s)")
            as_finite(row, "Accel(m/s2)")
            as_finite(row, "Unbraked_Pred(m)")
            as_finite(row, "Controller_Time(us)")
            as_finite(row, "Round_Trip_Time(us)")

            if simulation_time <= previous_time and index != 0:
                fail("simulation time is not strictly increasing")
            if not 0.0 <= command <= 45.0:
                fail(f"controller command outside [0, 45]: {command}")
            if not 0.0 <= flap <= 45.0:
                fail(f"actual flap angle outside [0, 45]: {flap}")
            if not 0.0 <= servo <= 21.04:
                fail(f"actual servo angle outside [0, 21.04]: {servo}")
            previous_time = simulation_time

        print(f"[PASS] mock HIL completed in {wall_time:.3f} s")
        print(f"[PASS] validated {len(rows)} synchronized flight samples")
        print("[PASS] commands and simulated actuator stayed within limits")
        return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (AssertionError, ValueError, KeyError, subprocess.TimeoutExpired) as error:
        print(f"[FAIL] {error}", file=sys.stderr)
        raise SystemExit(1)
