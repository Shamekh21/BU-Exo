@echo off
REM BU-Exo: opens CoppeliaSim with the full-size machine walking by itself. No Python, no website.
REM The scene shows the motion only (no weight, no torque). Weight, gravity and the sensor fault: OPEN_WITH_WEBSITE.bat
title BU-Exo in CoppeliaSim
set "SCENE=%~dp0BU-Exo_Walk.ttt"
set "EXE="
for %%D in ("%ProgramFiles%\CoppeliaRobotics\CoppeliaSimEdu" "%ProgramFiles%\CoppeliaRobotics\CoppeliaSimPlayer" "%ProgramFiles%\CoppeliaRobotics\CoppeliaSimPro" "%ProgramFiles(x86)%\CoppeliaRobotics\CoppeliaSimEdu") do if not defined EXE if exist "%%~D\coppeliaSim.exe" set "EXE=%%~D\coppeliaSim.exe"
if not defined EXE (echo [ERROR] CoppeliaSim was not found in Program Files. Install CoppeliaSim Edu, then run this again. & pause & exit /b 1)
if not exist "%SCENE%" (echo [ERROR] The scene was not found: "%SCENE%" & pause & exit /b 1)
start "" "%EXE%" "%SCENE%"
