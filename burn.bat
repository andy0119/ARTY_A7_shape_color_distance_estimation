@echo off
rem Double-click: program the board, then check, calibrate and measure step by step
rem burn.bat check = without programming     burn.bat flash = write the on-board Flash
title Arty A7
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0scripts\burn.ps1" %*
echo.
pause
