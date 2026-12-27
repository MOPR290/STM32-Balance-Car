@echo off
wsl.exe --cd "%~dp0." --exec sh ./run.sh --demo --virtual-board --open
if errorlevel 1 pause
