@echo off
rem Double-click: view the new Pi's camera in RViz2 (see view_camera.ps1)
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0view_camera.ps1" %*
pause
