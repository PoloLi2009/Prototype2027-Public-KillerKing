@echo off
setlocal
title Killer King - RunLogs
powershell.exe -NoLogo -NoProfile -ExecutionPolicy RemoteSigned -File "%~dp0pull-logs.ps1" -Connect 192.168.43.1:5555 -Watch
if errorlevel 1 (
    echo Check the Control Hub Wi-Fi and ADB connection, then try again.
    pause
)
