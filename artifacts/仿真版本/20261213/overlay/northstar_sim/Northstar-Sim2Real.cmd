@echo off
setlocal
powershell.exe -NoProfile -File "%~dp0Start-Northstar.ps1" -NoBrowser -Sim2Real
if errorlevel 1 (
  echo See README.md for environment instructions.
  pause
  exit /b 1
)
start "" "http://127.0.0.1:8775/"
