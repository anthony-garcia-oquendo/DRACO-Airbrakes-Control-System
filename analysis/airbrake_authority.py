#!/usr/bin/env python3

"""Estimate fixed 0% and 100% airbrake apogees from an OpenRocket file.

The OpenRocket trajectory supplies this year's boost/burnout state and the
vehicle's closed-airbrake drag curve.  The incremental airbrake drag comes from
the inherited DRACO flap-angle/Mach and area tables.  This is a preliminary
control-authority analysis until those inherited tables are validated for the
current mechanism and vehicle.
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

FLAP_AXIS_DEG = [0.0, 7.5, 15.0, 22.5, 30.0, 37.5, 45.0]
MACH_AXIS = [0.0, 0.18, 0.36, 0.54]
CD_TABLE = [
    [0.0, 0.329, 0.311, 0.319],
    [0.0, 0.337, 0.318, 0.425],
    [0.0, 0.394, 0.372, 0.395],
    [0.0, 0.477, 0.455, 0.491],
    [0.0, 0.559, 0.569, 0.599],
    [0.0, 0.535, 0.530, 0.572],
    [0.0, 0.565, 0.562, 0.625],
]
AREA_TABLE_M2 = [
    0.02150, 0.02197, 0.02249, 0.02301, 0.02352,
    0.02403, 0.02455, 0.02506, 0.02557, 0.02608,
    0.02658, 0.02708, 0.02759, 0.02808, 0.02858,
    0.02908, 0.02957, 0.03006, 0.03055, 0.03103,
    0.03151, 0.03198, 0.03246, 0.03292, 0.03339,
    0.03385, 0.03430, 0.03475, 0.03521, 0.03565,
    0.03608, 0.03652, 0.03695, 0.03737, 0.03779,
    0.03820, 0.03861, 0.03901, 0.03941, 0.03980,
    0.04018, 0.04056, 0.04093, 0.04130, 0.04166,
    0.04201,
]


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
    flap_angle_deg: float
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


def inherited_cd(flap_angle_deg: float, mach: float) -> float:
    flap = max(0.0, min(45.0, flap_angle_deg))
    limited_mach = max(0.0, min(0.54, mach))

    flap_index = 0
    while flap_index < 5 and flap > FLAP_AXIS_DEG[flap_index + 1]:
        flap_index += 1

    mach_index = 0
    while mach_index < 2 and limited_mach > MACH_AXIS[mach_index + 1]:
        mach_index += 1

    flap_weight = (
        (flap - FLAP_AXIS_DEG[flap_index]) /
        (FLAP_AXIS_DEG[flap_index + 1] - FLAP_AXIS_DEG[flap_index])
    )
    mach_weight = (
        (limited_mach - MACH_AXIS[mach_index]) /
        (MACH_AXIS[mach_index + 1] - MACH_AXIS[mach_index])
    )

    c00 = CD_TABLE[flap_index][mach_index]
    c10 = CD_TABLE[flap_index + 1][mach_index]
    c01 = CD_TABLE[flap_index][mach_index + 1]
    c11 = CD_TABLE[flap_index + 1][mach_index + 1]
    return (
        c00 * (1.0 - flap_weight) * (1.0 - mach_weight)
        + c10 * flap_weight * (1.0 - mach_weight)
        + c01 * (1.0 - flap_weight) * mach_weight
        + c11 * flap_weight * mach_weight
    )


def inherited_area(flap_angle_deg: float) -> float:
    flap = max(0.0, min(45.0, flap_angle_deg))
    index = int(flap)
    if index >= 45:
        return AREA_TABLE_M2[45]
    weight = flap - index
    return (
        AREA_TABLE_M2[index] * (1.0 - weight)
        + AREA_TABLE_M2[index + 1] * weight
    )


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
    flap_angle = 45.0 * deployment_percent / 100.0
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
        inherited_closed_cd_area = inherited_cd(0.0, mach) * inherited_area(0.0)
        inherited_deployed_cd_area = (
            inherited_cd(flap_angle, mach) * inherited_area(flap_angle)
        )
        incremental_cd_area = max(
            0.0,
            inherited_deployed_cd_area - inherited_closed_cd_area,
        )
        total_cd_area = vehicle_cd_area + incremental_cd_area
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
        flap_angle_deg=flap_angle,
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
        writer.writerow([])
        writer.writerow([
            "deployment_percent",
            "flap_angle_deg",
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
                f"{case.flap_angle_deg:.3f}",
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
        simulate_fixed_deployment(reference, 0.0),
        simulate_fixed_deployment(reference, 100.0),
    ]
    write_results(args.output, reference, cases)

    closed, opened = cases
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
