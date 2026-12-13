@echo off
rem Double-click: stereo camera images in an OpenCV window (see view_cameras.ps1)
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0view_cameras.ps1" %*
