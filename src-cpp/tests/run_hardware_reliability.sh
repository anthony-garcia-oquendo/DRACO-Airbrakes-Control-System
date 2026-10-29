#!/usr/bin/env bash

set -u

if [[ $# -lt 2 || $# -gt 3 ]]; then
    echo "Usage: $0 /path/to/hil_serial_simulator PORT [runs]" >&2
    echo "Example: $0 ../hil_serial_simulator.exe COM7 10" >&2
    exit 2
fi

executable="$1"
port="$2"
runs="${3:-10}"

if [[ ! -f "${executable}" ]]; then
    echo "Simulator not found: ${executable}" >&2
    exit 2
fi

if ! [[ "${runs}" =~ ^[1-9][0-9]*$ ]]; then
    echo "runs must be a positive integer" >&2
    exit 2
fi

timestamp="$(date +%Y%m%d_%H%M%S)"
results_directory="hil_hardware_results_${timestamp}"
mkdir -p "${results_directory}"

successes=0
failures=0

echo "Running ${runs} hardware HIL test(s) on ${port}..."
echo "Keep Arduino Serial Monitor closed and do not move the USB cable."

for ((run = 1; run <= runs; ++run)); do
    run_name="$(printf 'run_%02d' "${run}")"
    run_directory="${results_directory}/${run_name}"
    mkdir -p "${run_directory}"

    echo
    echo "[RUN ${run}/${runs}]"

    if (
        cd "${run_directory}"
        "$(cd "$(dirname "${executable}")" && pwd)/$(basename "${executable}")" \
            --port "${port}" > console.txt 2>&1
    ); then
        echo "[PASS] ${run_name}"
        successes=$((successes + 1))
    else
        echo "[FAIL] ${run_name}"
        failures=$((failures + 1))
    fi

    if [[ -f "${run_directory}/console.txt" ]]; then
        tail -n 5 "${run_directory}/console.txt"
    fi

    sleep 2
done

{
    echo "port=${port}"
    echo "runs=${runs}"
    echo "successes=${successes}"
    echo "failures=${failures}"
} > "${results_directory}/summary.txt"

echo
echo "Results: ${successes}/${runs} successful, ${failures}/${runs} failed"
echo "Evidence saved in: ${results_directory}"

if [[ ${failures} -ne 0 ]]; then
    exit 1
fi
