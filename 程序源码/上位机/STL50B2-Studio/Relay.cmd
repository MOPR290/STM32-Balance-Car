@echo off
powershell.exe -NoProfile -File "%~dp0B-Relay.ps1"
if errorlevel 1 pause
