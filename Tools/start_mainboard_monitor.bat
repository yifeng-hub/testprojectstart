@echo off
cd /d "%~dp0"
if exist "..\Artifacts\S2_Mainboard_Monitor_Disabled.exe" (
    start "" "..\Artifacts\S2_Mainboard_Monitor_Disabled.exe"
    exit /b
)
if exist "..\Artifacts\S2_Mainboard_Monitor_Still.exe" (
    start "" "..\Artifacts\S2_Mainboard_Monitor_Still.exe"
    exit /b
)
if exist "..\Artifacts\S2_Mainboard_Monitor_Enable.exe" (
    start "" "..\Artifacts\S2_Mainboard_Monitor_Enable.exe"
    exit /b
)
if exist "..\Artifacts\S2_Mainboard_Monitor_Auto.exe" (
    start "" "..\Artifacts\S2_Mainboard_Monitor_Auto.exe"
    exit /b
)
if exist "..\Artifacts\S2_Mainboard_Monitor_CN.exe" (
    start "" "..\Artifacts\S2_Mainboard_Monitor_CN.exe"
    exit /b
)
if exist "..\Artifacts\S2_Mainboard_Monitor.exe" (
    start "" "..\Artifacts\S2_Mainboard_Monitor.exe"
    exit /b
)
if not exist ".venv\Scripts\python.exe" python -m venv .venv
if errorlevel 1 goto failed
.venv\Scripts\python.exe -m pip install -r requirements-mainboard.txt
if errorlevel 1 goto failed
.venv\Scripts\python.exe mainboard_monitor.py
if errorlevel 1 pause
exit /b
:failed
echo Dependency installation failed. Check Python and the network connection.
pause
