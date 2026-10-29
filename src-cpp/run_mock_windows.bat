@echo off
setlocal

if not exist hil_serial_simulator.exe (
    echo ERROR: hil_serial_simulator.exe does not exist. Run build_windows_gcc.bat first.
    exit /b 1
)

hil_serial_simulator.exe --mock
