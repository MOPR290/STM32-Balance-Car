@echo off
setlocal
echo Start the separate B-Relay.ps1 on the Windows computer connected to board B.
echo LC handshake enabled. Motion is locked until explicitly armed.
wsl.exe --cd "%~dp0." --exec sh ./run.sh --bridge 9126 --allow-motion --open
if errorlevel 1 pause
