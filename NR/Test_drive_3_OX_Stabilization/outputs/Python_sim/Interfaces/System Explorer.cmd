@echo off
setlocal
if not exist "%~dp0..\Docs\system_explorer\index.html" goto :missing
start "" "%~dp0..\Docs\system_explorer\index.html"
exit /b %errorlevel%

:missing
echo System Explorer was not found. Keep this launcher inside interfaces.
pause
exit /b 1
