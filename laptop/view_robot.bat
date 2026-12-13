@echo off
rem Double-click: RViz only, SLAM + Nav2 running on the Pi (see view_robot.ps1)
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0view_robot.ps1" %*
pause
