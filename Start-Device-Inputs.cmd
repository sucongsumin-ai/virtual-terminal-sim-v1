@echo off
setlocal
cd /d "%~dp0"
if not exist "runtime\devices\inputs.json" (
  echo Configure runtime\devices\inputs.json first. See collector\lab_inputs.example.json
  pause
  exit /b 1
)
".venv\Scripts\python.exe" -m collector.lab_inputs
if errorlevel 1 pause
