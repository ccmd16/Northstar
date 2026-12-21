@echo off
setlocal
chcp 65001 >nul
cd /d "%~dp0"
"%~dp0runtime\python.exe" -I -B -X utf8 -u "%~dp0NS.py" passive
set "code=%errorlevel%"
echo ExitCode=%code%
pause
exit /b %code%
