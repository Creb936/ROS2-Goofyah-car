@echo off
rem Double-click: navigation on the newest saved map (see start_navmap.ps1)
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0start_navmap.ps1" %*
pause
