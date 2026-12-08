@echo off
setlocal
if "%~1"=="" (
  python "%~dp0model_editor\editor_en.py" --preview
) else (
  python "%~dp0model_editor\editor_en.py" %*
)
if errorlevel 1 pause
