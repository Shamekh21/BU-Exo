@echo off
REM BU-Exo: opens the website (Chrome, or Edge if Chrome is not installed).
set "S=%~dp0index.html"
if not exist "%S%" (echo [ERROR] index.html was not found. Unzip the whole folder first. & pause & exit /b 1)
reg query "HKLM\SOFTWARE\Microsoft\Windows\CurrentVersion\App Paths\chrome.exe" >nul 2>nul && (start "" chrome "%S%") || (start "" msedge "%S%")
