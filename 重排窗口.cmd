@echo off
setlocal
call "%~dp0car.cmd" check python3 -I /project/wsl_scripts/window_layout.py
if errorlevel 1 pause
