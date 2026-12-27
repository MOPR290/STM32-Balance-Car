@echo off
setlocal
echo Start the separate B-Relay.ps1 on the Windows computer connected to board B (scans only).
echo LC commands go from this PC straight to the car over Bluetooth LE (HC-04BLE).
echo Motion is locked until explicitly armed.
cd /d "%~dp0"
python -B app.py --bridge 9126 --allow-motion --no-pin --bt --open
if errorlevel 1 pause
