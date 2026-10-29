@echo off
setlocal

if "%~1"=="" (
    echo Usage: run_hardware_windows.bat COM7
    echo Replace COM7 with the Teensy port shown by Arduino IDE or Device Manager.
    exit /b 1
)

if not exist hil_serial_simulator.exe (
    echo ERROR: hil_serial_simulator.exe does not exist. Run build_windows_gcc.bat first.
    exit /b 1
)

hil_serial_simulator.exe --port %~1
