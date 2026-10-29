#!/usr/bin/env bash

set -euo pipefail

script_directory="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source_directory="$(cd "${script_directory}/.." && pwd)"
build_directory="${source_directory}/build-tests"
compiler="${CXX:-g++}"

mkdir -p "${build_directory}"

common_flags=(
    -std=c++17
    -Wall
    -Wextra
    -Wpedantic
    -O2
    -I"${source_directory}"
)

echo "Building inherited physics/PID unit tests..."
"${compiler}" "${common_flags[@]}" \
    "${script_directory}/test_physics_pid.cpp" \
    "${source_directory}/physics_engine.cpp" \
    "${source_directory}/pid_controller.cpp" \
    -o "${build_directory}/test_physics_pid"

echo "Running inherited physics/PID unit tests..."
"${build_directory}/test_physics_pid"

echo "Building PDR area-percentage host unit tests..."
"${compiler}" "${common_flags[@]}" \
    "${script_directory}/test_pdr_area_controller.cpp" \
    "${source_directory}/pdr_physics_engine.cpp" \
    "${source_directory}/pdr_controller.cpp" \
    -o "${build_directory}/test_pdr_area_controller"

echo "Running PDR area-percentage host unit tests..."
"${build_directory}/test_pdr_area_controller"

echo "Building the same PDR tests against the Teensy sources..."
"${compiler}" \
    -std=c++17 \
    -Wall \
    -Wextra \
    -Wpedantic \
    -O2 \
    -I"${source_directory}/../src/devices/Teensy/teensy_hil_controller" \
    "${script_directory}/test_pdr_area_controller.cpp" \
    "${source_directory}/../src/devices/Teensy/teensy_hil_controller/pdr_physics_engine.cpp" \
    "${source_directory}/../src/devices/Teensy/teensy_hil_controller/pdr_controller.cpp" \
    -o "${build_directory}/test_teensy_pdr_area_controller"

echo "Running Teensy PDR area-percentage unit tests..."
"${build_directory}/test_teensy_pdr_area_controller"

echo "Building mock HIL integration test..."
"${compiler}" "${common_flags[@]}" \
    "${source_directory}/hil_serial_simulator.cpp" \
    "${source_directory}/pdr_physics_engine.cpp" \
    "${source_directory}/pdr_controller.cpp" \
    -o "${build_directory}/hil_serial_simulator_test"

echo "Running synchronized mock HIL integration test..."
python3 "${script_directory}/test_hil_mock.py" \
    "${build_directory}/hil_serial_simulator_test"

echo "All DRACO software tests passed."
