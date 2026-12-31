@echo off
REM BU-Exo: opens the control page on "Real machine". Plug the USB cable of the machine first.
REM The control code 2.0 is already on the Arduino. To put it there again: Upload\1_UPLOAD_CODE.bat
set "S=%~dp0..\4_Website\OPEN_REAL_MACHINE_PAGE.html"
if not exist "%S%" (echo [ERROR] The folder 4_Website was not found. Unzip the whole folder first. & pause & exit /b 1)
reg query "HKLM\SOFTWARE\Microsoft\Windows\CurrentVersion\App Paths\chrome.exe" >nul 2>nul && (start "" chrome "%S%") || (start "" msedge "%S%")
