@echo off
setlocal

where g++ >nul 2>&1
if errorlevel 1 (
    echo ERROR: g++ was not found on PATH.
    echo Open MSYS2 UCRT64 or install a Windows C++ compiler.
    exit /b 1
)

g++ -std=c++17 -Wall -Wextra -Wpedantic -O2 -I. ^
    hil_serial_simulator.cpp pdr_physics_engine.cpp pdr_controller.cpp ^
    -static -static-libgcc -static-libstdc++ ^
    -o hil_serial_simulator.exe
if errorlevel 1 exit /b 1

echo.
echo Build complete: hil_serial_simulator.exe
