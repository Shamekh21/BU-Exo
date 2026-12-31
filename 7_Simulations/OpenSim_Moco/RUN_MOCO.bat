@echo off
REM BU-Exo V3 - OpenSim Moco: muscles with and without an ideal hip + knee exoskeleton (about 5 minutes).
REM Results are already in OpenSim_Moco\results. Run this only to make them again on your laptop.
cd /d "%~dp0"
REM pick Python 3.13, 3.12 or 3.11 first (OpenSim has no package for 3.14 yet), then any python
set "PY="
for %%V in (3.13 3.12 3.11) do if not defined PY ( py -%%V --version >nul 2>nul && set "PY=py -%%V" )
if not defined PY ( python --version >nul 2>nul && set "PY=python" )
if not defined PY ( echo [ERROR] Python not found. Install Python 3.12 from python.org, then: py -3.12 -m pip install opensim matplotlib & pause & exit /b 1 )
%PY% moco_exo_assist.py --mesh 0.02
%PY% make_moco_figure.py
echo Results: %~dp0results
pause
