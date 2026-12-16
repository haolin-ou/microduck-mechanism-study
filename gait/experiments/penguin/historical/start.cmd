@echo off
setlocal
cd /d "%~dp0"
if not exist ".cache\tmp" mkdir ".cache\tmp"
set "TEMP=%~dp0.cache\tmp"
set "TMP=%TEMP%"
set "PYTHONDONTWRITEBYTECODE=1"
if not exist ".venv\Scripts\python.exe" (
  echo Python environment missing. Run setup.cmd first.
  pause
  exit /b 1
)
".venv\Scripts\python.exe" -B -u "%~dp0duck_sim.py" %*
if errorlevel 1 (
  echo Microduck could not start. See artifacts\last-error.txt
  pause
  exit /b 1
)
