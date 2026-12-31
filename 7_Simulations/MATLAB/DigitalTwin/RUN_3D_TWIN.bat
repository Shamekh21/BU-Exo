@echo off
REM BU-Exo Digital Twin - live 3D window (OpenSim model + exoskeleton)
REM Needs Python 3.11, 3.12 or 3.13 (python.org, tick "Add python.exe to PATH").
REM Installs opensim + pyvista the first time (needs internet once).
cd /d "%~dp0"
set "PY="
python --version >nul 2>nul && set "PY=python"
if not defined PY ( py -3 --version >nul 2>nul && set "PY=py -3" )
if not defined PY (
  echo [ERROR] Python was not found. Install Python 3.12 from python.org
  echo and tick "Add python.exe to PATH" during setup, then run this file again.
  pause
  exit /b 1
)
%PY% --version
%PY% -c "import opensim, pyvista" 2>nul
if errorlevel 1 (
  echo Installing opensim and pyvista ^(first time only, a few minutes^)...
  %PY% -m pip install opensim pyvista numpy
)
%PY% -c "import opensim, pyvista" 2>nul
if errorlevel 1 (
  echo [ERROR] opensim could not be installed for this Python version.
  echo Use Python 3.11, 3.12 or 3.13 ^(64-bit^).
  pause
  exit /b 1
)
%PY% ExoTwin3D.py
pause
