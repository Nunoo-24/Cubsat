@echo off
setlocal
set "GS_PYTHON_OPTION="
title Cube ADCS - Ground Station
pushd "%~dp0.." || goto :location_error

rem Prefer the project environment; otherwise use an installed Python 3.10+.
".venv\Scripts\python.exe" -B -c "import sys, tkinter; sys.exit(sys.version_info < (3, 10))" >nul 2>&1
if not errorlevel 1 goto :venv
py -3 -B -c "import sys, tkinter; sys.exit(sys.version_info < (3, 10))" >nul 2>&1
if not errorlevel 1 goto :py
python -B -c "import sys, tkinter; sys.exit(sys.version_info < (3, 10))" >nul 2>&1
if not errorlevel 1 goto :python

echo Python 3.10 or later with Tkinter was not found.
echo Install Python from https://www.python.org/downloads/ (keep "tcl/tk" selected) and try again.
set "GS_EXIT=1"
goto :finish

:venv
set "GS_PYTHON=.venv\Scripts\python.exe"
goto :run
:py
set "GS_PYTHON=py"
set "GS_PYTHON_OPTION=-3"
goto :run
:python
set "GS_PYTHON=python"

:run
echo Starting the Ground Station (TCP port 5002 pre-filled; start Simulator.cmd first)...
"%GS_PYTHON%" %GS_PYTHON_OPTION% -B -m Ground_Station.ground_station --port 5002 %*
set "GS_EXIT=%errorlevel%"

:finish
popd
if not "%GS_EXIT%"=="0" pause
exit /b %GS_EXIT%

:location_error
echo Cannot open the project folder. Keep this launcher inside interfaces.
pause
exit /b 1
