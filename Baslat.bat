@echo off
cd /d "%~dp0"
python simulation/run.py
if errorlevel 1 pause
