#!/usr/bin/env python3

"""Estimate fixed exposed-area airbrake apogees from an OpenRocket file.

The OpenRocket trajectory supplies this year's boost/burnout state and the
vehicle's closed-airbrake drag curve.  Incremental airbrake drag uses the
2026-2027 PDR rack-and-pinion model, whose control variable is exposed-area
percentage instead of flap angle.
"""

from __future__ import annotations

import argparse
import bisect
import csv
import hashlib
import io
import math
import statistics
import xml.etree.ElementTree as ET
import zipfile
from dataclasses import dataclass
from pathlib import Path


GRAVITY_MPS2 = 9.80665
AIR_GAS_CONSTANT = 287.058
AIR_HEAT_CAPACITY_RATIO = 1.4
SEA_LEVEL_TEMPERATURE_K = 288.15
SEA_LEVEL_PRESSURE_PA = 101325.0
TEMPERATURE_LAPSE_RATE = 0.0065

# 2026-2027 PDR, Table 5.8 (rack-and-pinion leading design).
PDR_MAX_EXPOSED_AREA_M2 = 130.6e-4
PDR_FLAT_PLATE_CD = 1.28
PDR_FULL_STROKE_M = 38.5e-3


@dataclass
class FlightReference:
    source_sha256: str
    rocket_name: str
    simulation_name: str
    motor: str
    openrocket_apogee_m: float
    burnout_time_s: float
    burnout_altitude_m: float
    burnout_velocity_mps: float
    burnout_mass_kg: float
    reference_area_m2: float
    mach_points: list[float]
    cd_points: list[float]


@dataclass
class AuthorityCase:
    deployment_percent: float
    exposed_area_m2: float
    incremental_cd_area_m2: float
    apogee_time_s: float
    apogee_m: float


def read_ork_xml(path: Path) -> bytes:
    if zipfile.is_zipfile(path):
        with zipfile.ZipFile(path) as archive:
            return archive.read("rocket.ork")
    return path.read_bytes()


def finite_float(value: str) -> float:
    parsed = float(value)
    return parsed if math.isfinite(parsed) else math.nan


def load_reference(path: Path) -> FlightReference:
    xml_bytes = read_ork_xml(path)
    root = ET.fromstring(xml_bytes)
    rocket = root.find("rocket")
    if rocket is None:
        raise ValueError("OpenRocket file does not contain a rocket")

    simulations = root.find("simulations")
    if simulations is None:
        raise ValueError("OpenRocket file does not contain simulations")

    simulation = next(
        (item for item in simulations.findall("simulation")
         if item.attrib.get("status") == "uptodate"),
        simulations.find("simulation"),
    )
    if simulation is None:
        raise ValueError("OpenRocket file has no simulation")

    flight_data = simulation.find("flightdata")
    branch = None if flight_data is None else flight_data.find("databranch")
    if flight_data is None or branch is None:
        raise ValueError("Selected simulation does not contain saved flight data")

    columns = [name.strip() for name in branch.attrib["types"].split(",")]
    column_index = {name: index for index, name in enumerate(columns)}
    required = {
        "Time",
        "Altitude",
        "Vertical velocity",
        "Mass",
        "Mach number",
        "Drag coefficient",
        "Reference area",
    }
    missing = required - set(column_index)
    if missing:
        raise ValueError(f"Missing OpenRocket flight columns: {sorted(missing)}")

    events = {
        event.attrib["type"]: float(event.attrib["time"])
        for event in branch.findall("event")
    }
    if "burnout" not in events or "apogee" not in events:
        raise ValueError("Saved flight data must contain burnout and apogee events")

    rows: list[list[float]] = []
    for data_point in branch.findall("datapoint"):
        rows.append([finite_float(value) for value in data_point.text.split(",")])

    time_index = column_index["Time"]
    burnout_time = events["burnout"]
    apogee_time = events["apogee"]
    burnout_row = min(rows, key=lambda row: abs(row[time_index] - burnout_time))

    coast_rows = [
        row for row in rows
        if burnout_time <= row[time_index] <= apogee_time
        and math.isfinite(row[column_index["Mach number"]])
        and math.isfinite(row[column_index["Drag coefficient"]])
    ]
    if len(coast_rows) < 2:
        raise ValueError("Not enough coast data to construct a drag curve")

    cd_by_mach: dict[float, list[float]] = {}
    for row in coast_rows:
        mach = row[column_index["Mach number"]]
        cd = row[column_index["Drag coefficient"]]
        cd_by_mach.setdefault(mach, []).append(cd)

    mach_points = sorted(cd_by_mach)
    cd_points = [statistics.fmean(cd_by_mach[mach]) for mach in mach_points]
    reference_area = statistics.median(
        row[column_index["Reference area"]] for row in coast_rows
    )

    motor_element = rocket.find(".//motor")
    motor = "unknown"
    if motor_element is not None:
        manufacturer = motor_element.findtext("manufacturer", "").strip()
        designation = motor_element.findtext("designation", "").strip()
        motor = " ".join(part for part in (manufacturer, designation) if part)

    return FlightReference(
        source_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
        rocket_name=rocket.findtext("name", "unnamed").strip(),
        simulation_name=simulation.findtext("name", "unnamed").strip(),
        motor=motor,
        openrocket_apogee_m=float(flight_data.attrib["maxaltitude"]),
        burnout_time_s=burnout_time,
        burnout_altitude_m=burnout_row[column_index["Altitude"]],
        burnout_velocity_mps=burnout_row[column_index["Vertical velocity"]],
        burnout_mass_kg=burnout_row[column_index["Mass"]],
        reference_area_m2=reference_area,
        mach_points=mach_points,
        cd_points=cd_points,
    )


def interpolate(x: float, x_points: list[float], y_points: list[float]) -> float:
    if x <= x_points[0]:
        return y_points[0]
    if x >= x_points[-1]:
        return y_points[-1]

    upper = bisect.bisect_right(x_points, x)
    lower = upper - 1
    span = x_points[upper] - x_points[lower]
    weight = (x - x_points[lower]) / span
    return y_points[lower] * (1.0 - weight) + y_points[upper] * weight


def pdr_exposed_area(deployment_percent: float) -> float:
    """Return exposed airbrake area using the PDR percentage convention."""
    limited_percent = max(0.0, min(100.0, deployment_percent))
    return PDR_MAX_EXPOSED_AREA_M2 * limited_percent / 100.0


def atmosphere(altitude_m: float) -> tuple[float, float]:
    temperature = SEA_LEVEL_TEMPERATURE_K - TEMPERATURE_LAPSE_RATE * altitude_m
    pressure = SEA_LEVEL_PRESSURE_PA * (
        temperature / SEA_LEVEL_TEMPERATURE_K
    ) ** (GRAVITY_MPS2 / (AIR_GAS_CONSTANT * TEMPERATURE_LAPSE_RATE))
    density = pressure / (AIR_GAS_CONSTANT * temperature)
    speed_of_sound = math.sqrt(
        AIR_HEAT_CAPACITY_RATIO * AIR_GAS_CONSTANT * temperature
    )
    return density, speed_of_sound


def simulate_fixed_deployment(
    reference: FlightReference,
    deployment_percent: float,
    time_step_s: float = 0.002,
) -> AuthorityCase:
    exposed_area_m2 = pdr_exposed_area(deployment_percent)
    incremental_cd_area_m2 = PDR_FLAT_PLATE_CD * exposed_area_m2
    altitude = reference.burnout_altitude_m
    velocity = reference.burnout_velocity_mps
    time_s = reference.burnout_time_s

    def acceleration(current_altitude: float, current_velocity: float) -> float:
        density, speed_of_sound = atmosphere(current_altitude)
        mach = abs(current_velocity) / speed_of_sound
        vehicle_cd_area = (
            interpolate(mach, reference.mach_points, reference.cd_points)
            * reference.reference_area_m2
        )
        total_cd_area = vehicle_cd_area + incremental_cd_area_m2
        drag = 0.5 * density * current_velocity * abs(current_velocity) * total_cd_area
        return -GRAVITY_MPS2 - drag / reference.burnout_mass_kg

    while velocity > 0.0 and time_s < 60.0:
        # Fourth-order Runge-Kutta integration of altitude and velocity.
        k1_h = velocity
        k1_v = acceleration(altitude, velocity)
        k2_h = velocity + 0.5 * k1_v * time_step_s
        k2_v = acceleration(
            altitude + 0.5 * k1_h * time_step_s,
            velocity + 0.5 * k1_v * time_step_s,
        )
        k3_h = velocity + 0.5 * k2_v * time_step_s
        k3_v = acceleration(
            altitude + 0.5 * k2_h * time_step_s,
            velocity + 0.5 * k2_v * time_step_s,
        )
        k4_h = velocity + k3_v * time_step_s
        k4_v = acceleration(
            altitude + k3_h * time_step_s,
            velocity + k3_v * time_step_s,
        )

        altitude += time_step_s * (k1_h + 2.0 * k2_h + 2.0 * k3_h + k4_h) / 6.0
        velocity += time_step_s * (k1_v + 2.0 * k2_v + 2.0 * k3_v + k4_v) / 6.0
        time_s += time_step_s

    return AuthorityCase(
        deployment_percent=deployment_percent,
        exposed_area_m2=exposed_area_m2,
        incremental_cd_area_m2=incremental_cd_area_m2,
        apogee_time_s=time_s,
        apogee_m=altitude,
    )


def write_results(
    output_path: Path,
    reference: FlightReference,
    cases: list[AuthorityCase],
) -> None:
    closed_apogee = cases[0].apogee_m
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with output_path.open("w", newline="", encoding="utf-8") as output_file:
        writer = csv.writer(output_file, lineterminator="\n")
        writer.writerow(["source_sha256", reference.source_sha256])
        writer.writerow(["rocket", reference.rocket_name])
        writer.writerow(["simulation", reference.simulation_name])
        writer.writerow(["motor", reference.motor])
        writer.writerow(["openrocket_closed_reference_m", reference.openrocket_apogee_m])
        writer.writerow(["airbrake_model", "2026-2027 PDR exposed-area percentage"])
        writer.writerow(["maximum_exposed_area_cm2", PDR_MAX_EXPOSED_AREA_M2 * 1e4])
        writer.writerow(["flat_plate_cd", PDR_FLAT_PLATE_CD])
        writer.writerow(["full_surface_stroke_mm", PDR_FULL_STROKE_M * 1e3])
        writer.writerow([])
        writer.writerow([
            "deployment_percent",
            "exposed_area_cm2",
            "incremental_cd_area_m2",
            "apogee_time_s",
            "apogee_m",
            "apogee_ft",
            "reduction_from_model_closed_m",
            "reduction_from_model_closed_ft",
        ])
        for case in cases:
            reduction = closed_apogee - case.apogee_m
            writer.writerow([
                f"{case.deployment_percent:.1f}",
                f"{case.exposed_area_m2 * 1e4:.3f}",
                f"{case.incremental_cd_area_m2:.7f}",
                f"{case.apogee_time_s:.3f}",
                f"{case.apogee_m:.3f}",
                f"{case.apogee_m * 3.28084:.3f}",
                f"{reduction:.3f}",
                f"{reduction * 3.28084:.3f}",
            ])


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("ork_file", type=Path)
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("airbrake_authority_results.csv"),
    )
    args = parser.parse_args()

    reference = load_reference(args.ork_file)
    cases = [
        simulate_fixed_deployment(reference, percent)
        for percent in (0.0, 25.0, 50.0, 75.0, 100.0)
    ]
    write_results(args.output, reference, cases)

    closed, opened = cases[0], cases[-1]
    range_m = closed.apogee_m - opened.apogee_m
    validation_error = closed.apogee_m - reference.openrocket_apogee_m

    print(f"Rocket: {reference.rocket_name}")
    print(f"Simulation: {reference.simulation_name}")
    print(f"Motor: {reference.motor}")
    print(
        "Burnout: "
        f"t={reference.burnout_time_s:.3f} s, "
        f"alt={reference.burnout_altitude_m:.3f} m, "
        f"vel={reference.burnout_velocity_mps:.3f} m/s, "
        f"mass={reference.burnout_mass_kg:.3f} kg"
    )
    print(
        "OpenRocket closed reference: "
        f"{reference.openrocket_apogee_m:.3f} m "
        f"({reference.openrocket_apogee_m * 3.28084:.3f} ft)"
    )
    print(
        f"Model 0%: {closed.apogee_m:.3f} m "
        f"({closed.apogee_m * 3.28084:.3f} ft)"
    )
    print(
        f"Model 100%: {opened.apogee_m:.3f} m "
        f"({opened.apogee_m * 3.28084:.3f} ft)"
    )
    print(f"Preliminary authority range: {range_m:.3f} m ({range_m * 3.28084:.3f} ft)")
    print(
        "Closed-case validation error: "
        f"{validation_error:.3f} m "
        f"({100.0 * validation_error / reference.openrocket_apogee_m:.3f}%)"
    )
    print(f"CSV: {args.output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
