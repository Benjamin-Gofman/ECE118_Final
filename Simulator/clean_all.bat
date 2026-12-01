@echo off
rem Clean simulator generated files and folders.
rem Continue even if some files are locked or cannot be removed.

setlocal
pushd "%~dp0" || exit /b 1

rem Remove temporary coverage files.
for %%E in (gcov gcno gcda) do (
    for %%F in (*.%%E) do (
        if exist "%%~fF" (
            del /f /q "%%~fF" >nul 2>nul
            if exist "%%~fF" echo [CLEAN] Could not remove: %%~nxF
        )
    )
)

rem Remove coverage reports directory.
if exist "coverage_angles\" (
    rmdir /s /q "coverage_angles" >nul 2>nul
    if exist "coverage_angles\" echo [CLEAN] Could not remove: coverage_angles
)

rem Remove Python cache directory.
if exist "__pycache__\" (
    rmdir /s /q "__pycache__" >nul 2>nul
    if exist "__pycache__\" echo [CLEAN] Could not remove: __pycache__
)

rem Remove simulator DLL.
if exist "sim_robot.dll" (
    del /f /q "sim_robot.dll" >nul 2>nul
    if exist "sim_robot.dll" echo [CLEAN] Could not remove: sim_robot.dll
)

popd
endlocal
exit /b 0