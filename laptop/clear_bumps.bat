@echo off
rem Double-click: clear the obstacles marked by collisions (see clear_bumps.ps1)
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0clear_bumps.ps1" %*
pause
