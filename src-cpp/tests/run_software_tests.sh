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

echo "Building the same unit tests against the Teensy controller sources..."
"${compiler}" \
    -std=c++17 \
    -Wall \
    -Wextra \
    -Wpedantic \
    -O2 \
    -I"${source_directory}/../src/devices/Teensy/teensy_hil_controller" \
    "${script_directory}/test_physics_pid.cpp" \
    "${source_directory}/../src/devices/Teensy/teensy_hil_controller/physics_engine.cpp" \
    "${source_directory}/../src/devices/Teensy/teensy_hil_controller/pid_controller.cpp" \
    -o "${build_directory}/test_teensy_physics_pid"

echo "Running Teensy physics/PID unit tests..."
"${build_directory}/test_teensy_physics_pid"

echo "Building mock HIL integration test..."
"${compiler}" "${common_flags[@]}" \
    "${source_directory}/hil_serial_simulator.cpp" \
    "${source_directory}/physics_engine.cpp" \
    "${source_directory}/pid_controller.cpp" \
    -o "${build_directory}/hil_serial_simulator_test"

echo "Running synchronized mock HIL integration test..."
python3 "${script_directory}/test_hil_mock.py" \
    "${build_directory}/hil_serial_simulator_test"

echo "All DRACO software tests passed."
