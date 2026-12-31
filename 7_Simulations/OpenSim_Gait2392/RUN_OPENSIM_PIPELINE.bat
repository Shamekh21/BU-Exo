@echo off
REM ==================================================================
REM  MAM 433 - Runs the full OpenSim pipeline on subject01 (Gait2392)
REM  Scale  ->  Inverse Kinematics  ->  Inverse Dynamics (full stride)
REM  Double-click this file. Results are written next to it.
REM  It finds OpenSim by itself in the usual install folders.
REM  If yours is somewhere else, write its bin folder in MYBIN below.
REM ==================================================================
cd /d "%~dp0"

REM ---- (optional) your own OpenSim bin folder, e.g. D:\Programs\OpenSim 4.6\bin
set "MYBIN="

set "OSBIN="
for %%D in ("%MYBIN%" "C:\OpenSim 4.6\bin" "C:\OpenSim 4.5\bin" "D:\OpenSim 4.6\bin" "D:\OpenSim\bin" "E:\OpenSim\bin" "E:\OpenSim 4.6\bin" "C:\OpenSim\bin" "%ProgramFiles%\OpenSim 4.6\bin" "%LOCALAPPDATA%\OpenSim 4.6\bin") do (
  if not defined OSBIN if exist "%%~D\opensim-cmd.exe" set "OSBIN=%%~D"
)
if not defined OSBIN (
  for /f "delims=" %%P in ('where opensim-cmd 2^>nul') do if not defined OSBIN set "OSBIN=%%~dpP"
)
if not defined OSBIN (
  echo [ERROR] opensim-cmd.exe was not found.
  echo Open this file with Notepad and write your OpenSim bin folder in MYBIN,
  echo for example:  set "MYBIN=D:\Programs\OpenSim 4.6\bin"
  echo Or open the subject01_Setup files one by one in the OpenSim program.
  pause
  exit /b 1
)
set "OSCMD=%OSBIN%\opensim-cmd.exe"

REM OpenSim needs its own bin folder on PATH to find its DLLs
set "PATH=%OSBIN%;%PATH%"

echo Using: %OSCMD%
echo Working folder: %CD%
echo.

echo ===== 1/4  Scale model to subject01 =====
"%OSCMD%" run-tool subject01_Setup_Scale.xml
if not exist subject01_simbody.osim (
  echo [WARN] Scale did not produce subject01_simbody.osim - using the ready scaled model.
  copy /Y Reference_Results\subject01_simbody.osim subject01_simbody.osim >nul
)

echo.
echo ===== 2/4  Inverse Kinematics =====
"%OSCMD%" run-tool subject01_Setup_IK.xml

echo.
echo ===== 3/4  Inverse Dynamics (tutorial range 0.4-1.6 s) =====
"%OSCMD%" run-tool subject01_Setup_InverseDynamics.xml

echo.
echo ===== 4/4  Inverse Dynamics (one full right stride 0.55-1.9 s) =====
"%OSCMD%" run-tool subject01_Setup_ID_FullStride.xml

echo.
if exist ResultsID_FullStride\ID_full_stride.sto (
  echo DONE. Now open MATLAB and run ..\MATLAB\RUN_ALL.m - it will use YOUR results.
) else (
  echo Something failed. Check the messages above, or open the subject01_Setup files one by one in the OpenSim program.
)
pause
