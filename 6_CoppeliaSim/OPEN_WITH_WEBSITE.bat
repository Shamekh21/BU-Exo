@echo off
REM BU-Exo: CoppeliaSim and the website together. The machine walks with weight and gravity,
REM and "Unplug a sensor" makes it stop by itself. Needs CoppeliaSim Edu and Python.
REM Keep this black window open while you use it. Close it when you finish.
title BU-Exo CoppeliaSim link (keep this window open)
cd /d "%~dp0"
set "S=%~dp0..\4_Website\OPEN_COPPELIASIM_PAGE.html"
if not exist "%S%" (echo [ERROR] The folder 4_Website was not found. Unzip the whole folder first. & pause & exit /b 1)
set "PY="
for %%V in (3.13 3.12 3.11 3.14) do if not defined PY ( py -%%V --version >nul 2>nul && set "PY=py -%%V" )
if not defined PY ( python --version >nul 2>nul && set "PY=python" )
if not defined PY (echo [ERROR] Python was not found. Install Python 3.12 from python.org, then run this again. & pause & exit /b 1)
%PY% -c "import aiohttp, coppeliasim_zmqremoteapi_client" 2>nul
if errorlevel 1 (
  echo First time only: installing two small packages. This needs the internet.
  %PY% -m pip install --user aiohttp coppeliasim-zmqremoteapi-client
)
%PY% -c "import aiohttp, coppeliasim_zmqremoteapi_client" 2>nul
if errorlevel 1 (echo [ERROR] The packages could not be installed. Connect to the internet and run this again. & pause & exit /b 1)
reg query "HKLM\SOFTWARE\Microsoft\Windows\CurrentVersion\App Paths\chrome.exe" >nul 2>nul && (start "" chrome "%S%") || (start "" msedge "%S%")
%PY% "bridge\server.py"
echo.
echo The link has stopped. If you see "address already in use", another black window of it is still open: use that one.
pause
