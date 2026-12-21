@echo off
setlocal
set "PYTHONUTF8=1"
if not defined ARBATOS_ROOT for %%I in ("%~dp0..\..\..") do set "ARBATOS_ROOT=%%~fI"
set "NORTHSTAR_PY=%ARBATOS_ROOT%\local\cache\wbr-reference-20261003\.venv\Scripts\python.exe"
if not exist "%NORTHSTAR_PY%" set "NORTHSTAR_PY=python"
"%NORTHSTAR_PY%" -B "%~dp0northstar_drive.py" --open --chassis-only %*
if errorlevel 1 pause
