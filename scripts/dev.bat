@echo off
REM ============================================================
REM  Local STEP path planning (double-click to run)
REM
REM  Syncs dependencies, then runs the planning pipeline
REM  on one STEP file. The STEP file can be passed as an
REM  argument, or entered interactively when prompted.
REM
REM  Usage:
REM     dev.bat                          prompt for the STEP file
REM     dev.bat data\input\cad\Part.STEP     run with the given file
REM ============================================================
setlocal DisableDelayedExpansion
set "EXIT_CODE=0"
set "STEP_FILE=%~1"
cd /d "%~dp0\.."

if not defined STEP_FILE goto prompt_step
goto have_step

:prompt_step
echo.
echo ============================================================
echo   Path Planner - STEP path planning
echo ============================================================
echo.
set /p "STEP_FILE=Enter the STEP file path: "
if not defined STEP_FILE goto no_step

:have_step
set "STEP_FILE=%STEP_FILE:"=%"
if not defined STEP_FILE goto no_step
if not exist "%STEP_FILE%" goto missing_step
echo.
echo Selected STEP file: "%STEP_FILE%"
echo [1/2] Preparing the Python environment...
uv sync
if errorlevel 1 goto failed

echo [2/2] Starting path planning for "%STEP_FILE%" ...
uv run python -u main.py --step "%STEP_FILE%"
if errorlevel 1 goto failed

echo.
echo ============================================
echo   PATH PLANNING COMPLETED
echo ============================================
goto finish

:no_step
echo.
echo Error: no STEP file provided.
set "EXIT_CODE=2"
goto finish

:missing_step
echo File not found: "%STEP_FILE%"
set "EXIT_CODE=2"
goto finish

:failed
set "EXIT_CODE=%ERRORLEVEL%"
echo.
echo ============================================
echo   PATH PLANNING FAILED (exit code %EXIT_CODE%)
echo ============================================

:finish
echo.
pause
exit /b %EXIT_CODE%
