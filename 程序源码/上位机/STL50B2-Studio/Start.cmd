@echo off
setlocal
wsl.exe --cd "%~dp0." --exec sh ./run.sh --open %*
if errorlevel 1 pause
