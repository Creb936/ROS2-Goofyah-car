@echo off
rem Double-click: hand-raise -> Nav2 goals, SLAM + Nav2 running on the Pi (see follow_hand.ps1)
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0follow_hand.ps1" %*
pause
