@echo off
setlocal
cd /d "%~dp0"
python -I -X utf8 "%~dp0wsl_scripts\car.py" %*
if errorlevel 1 (
  echo Startup failed. See logs in the project directory.
  if "%~1"=="" pause
  exit /b 1
)
