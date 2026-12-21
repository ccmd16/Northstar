@echo off
setlocal
if not defined ARBATOS_ROOT for %%I in ("%~dp0..\..\..") do set "ARBATOS_ROOT=%%~fI"
set "SIM_PYTHON=%ARBATOS_ROOT%\local\cache\wbr-reference-20261003\.venv\Scripts\python.exe"
if not exist "%SIM_PYTHON%" set "SIM_PYTHON=python"
"%SIM_PYTHON%" "%~dp0preview.py"
if errorlevel 1 pause

