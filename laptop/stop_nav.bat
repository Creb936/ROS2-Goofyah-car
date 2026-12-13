@echo off
rem Stop SLAM + Nav2 + RViz for the robot on this PC
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0stop_nav.ps1"
pause
