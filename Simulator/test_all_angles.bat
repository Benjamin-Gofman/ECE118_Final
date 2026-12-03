@echo off
setlocal
cd /d "%~dp0"
title ECE118 - All Angles Test
rem Keep the normal console colors so bridge.py can color only state names.
color 07
echo ==========================================================
echo      ECE118 ROBOT - ALL ANGLES TEST (COLOR EDITION)
echo ==========================================================
echo.
where gcc >nul 2>nul
if errorlevel 1 (
    color 0C
    echo ERROR: MinGW-w64 gcc is not in PATH.
    pause
    exit /b 1
)
echo [BUILD] Building instrumented sim_robot.dll for gcov coverage...
where gcov >nul 2>nul
if errorlevel 1 (
    echo [ERROR] gcov not found. Install it with the same MinGW GCC distribution.
    pause
    exit /b 1
)
rem Remove outdated counters/angle reports so results describe this run only.
if exist coverage_angles rmdir /s /q coverage_angles
rem Delete obsolete report from an older version, if present.
if exist coverage_report.txt del /q coverage_report.txt
call clean_all.bat
set "ECE118_COVERAGE=1"
gcc -std=c11 -DECE118_SIM_DRIVE -Wall -Wextra -Werror -O0 --coverage -DECE118_COVERAGE -shared -static -static-libgcc ^
    -ISimulatorSupport -I"..\ECE118_Final.X" ^
    -o sim_robot.dll ^
    SimHost.c ^
    "..\ECE118_Final.X\Navigation.c" ^
    "..\ECE118_Final.X\TapeSensor.c" ^
    "..\ECE118_Final.X\Opponent.c" ^
    "..\ECE118_Final.X\Tower.c" ^
    "..\ECE118_Final.X\BeaconDetector.c"
if errorlevel 1 (
    color 0C
    echo [ERROR] DLL build failed.
    pause
    exit /b 1
)
echo [OK] sim_robot.dll built.
rem For diagnosing missing DLL dependencies, print linked DLL names if objdump exists.
where objdump >nul 2>nul
if not errorlevel 1 (
    echo [INFO] Runtime DLL dependencies:
    objdump -p sim_robot.dll | findstr /C:"DLL Name:"
)
echo [INFO] Keep the CoppeliaSim scene STOPPED before starting.
echo.
rem Forward an optional [start end] range to Python (end is exclusive).
python test_all_angles.py %*
set "SWEEP_EXIT=%ERRORLEVEL%"
echo.
echo [COVERAGE] Updating coverage_angles/summary.csv for completed angles...
python coverage_report.py --summary-only
if errorlevel 1 echo [WARNING] Coverage analysis failed.

call clean_all.bat
if not "%SWEEP_EXIT%"=="0" (
    color 0C
    echo [ERROR] Angle sweep failed; coverage may be partial.
    pause
    exit /b %SWEEP_EXIT%
)
echo.
echo [DONE] Angle sweep completed. Results shown in the console.
pause
endlocal
