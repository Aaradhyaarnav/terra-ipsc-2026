@echo off
rem ===== Installs Terra Link: starts now, and starts by itself at every Windows login =====
set "HERE=%~dp0"
rem stop an old copy first, so this file also works as "restart"
powershell.exe -NoProfile -Command "Get-CimInstance Win32_Process -Filter \"Name='powershell.exe'\" | Where-Object { $_.CommandLine -like '*Terra_Link.ps1*' } | ForEach-Object { Stop-Process -Id $_.ProcessId -Force }"
set "VBS=%APPDATA%\Microsoft\Windows\Start Menu\Programs\Startup\Terra_Link.vbs"
> "%VBS%" echo Set s = CreateObject("WScript.Shell")
>> "%VBS%" echo s.Run "powershell.exe -NoProfile -ExecutionPolicy Bypass -WindowStyle Hidden -File ""%HERE%Terra_Link.ps1""", 0, False
start "" wscript.exe "%VBS%"
echo.
echo  Terra Link is installed and running in the background.
echo  It will also start by itself every time Windows starts.
echo  Robot logs will be saved in:  %HERE%..\logs
echo.
pause
