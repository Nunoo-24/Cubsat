@echo off
setlocal
set "SIM_PYTHON_OPTION="
title Cube ADCS - Simulator
pushd "%~dp0.." || goto :location_error

rem Prefer the project environment; otherwise use an installed Python 3.10+.
".venv\Scripts\python.exe" -B -c "import sys; sys.exit(sys.version_info < (3, 10))" >nul 2>&1
if not errorlevel 1 goto :venv
py -3 -B -c "import sys; sys.exit(sys.version_info < (3, 10))" >nul 2>&1
if not errorlevel 1 goto :py
python -B -c "import sys; sys.exit(sys.version_info < (3, 10))" >nul 2>&1
if not errorlevel 1 goto :python

echo Python 3.10 or later was not found.
echo Install Python from https://www.python.org/downloads/ and try again.
set "SIM_EXIT=1"
goto :finish

:venv
set "SIM_PYTHON=.venv\Scripts\python.exe"
goto :run
:py
set "SIM_PYTHON=py"
set "SIM_PYTHON_OPTION=-3"
goto :run
:python
set "SIM_PYTHON=python"

:run
echo Starting the three-wheel simulator...
echo Browser: http://127.0.0.1:8002/
echo Keep this window open. Press Ctrl+C to stop the simulator.
echo.
"%SIM_PYTHON%" %SIM_PYTHON_OPTION% -B -m Simulator --profile webcam3d --gui --port 5002 --gui-port 8002 %*
set "SIM_EXIT=%errorlevel%"
if "%SIM_EXIT%"=="0" goto :finish
echo.
echo The simulator stopped with an error. See the message above.
echo If a port is already in use, close the previous simulator window.

:finish
popd
if not "%SIM_EXIT%"=="0" pause
exit /b %SIM_EXIT%

:location_error
echo Cannot open the project folder. Keep this launcher inside interfaces.
pause
exit /b 1
