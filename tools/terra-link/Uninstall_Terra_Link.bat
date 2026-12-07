@echo off
del "%APPDATA%\Microsoft\Windows\Start Menu\Programs\Startup\Terra_Link.vbs" 2>nul
powershell.exe -NoProfile -Command "Get-CimInstance Win32_Process -Filter \"Name='powershell.exe'\" | Where-Object { $_.CommandLine -like '*Terra_Link.ps1*' } | ForEach-Object { Stop-Process -Id $_.ProcessId -Force }"
echo.
echo  Terra Link stopped and removed from startup.
echo.
pause
