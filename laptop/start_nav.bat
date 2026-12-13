@echo off
rem Double-click: start SLAM + Nav2 + RViz for the robot (see start_nav.ps1)
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0start_nav.ps1" %*
pause
