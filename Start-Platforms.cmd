@echo off
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0platforms.ps1" Start %*
if errorlevel 1 (
  pause
  exit /b 1
)
exit /b 0
