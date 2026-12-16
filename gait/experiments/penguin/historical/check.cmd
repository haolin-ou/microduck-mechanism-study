@echo off
setlocal
cd /d "%~dp0"
set "TEMP=%~dp0.cache\tmp"
set "TMP=%TEMP%"
".venv\Scripts\python.exe" -B -m unittest discover -s tests -v
if errorlevel 1 goto failed
".venv\Scripts\python.exe" -B duck_sim.py --check
if errorlevel 1 goto failed
pause
exit /b 0
:failed
echo Verification failed. See the output above.
pause
exit /b 1
