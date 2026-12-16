@echo off
cd /d "%~dp0"
python arduino_bridge.py
if errorlevel 1 pause
