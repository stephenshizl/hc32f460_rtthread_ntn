@echo off
cd /d "%~dp0"
python flash_station.py "flash-bl1.hex" --sha256 121c9a28404c987dd5cb6976e9ad876bf1615fbbc4b4d4d69d15909b87ab26e2 > "download-BL1.log" 2>&1
set "result=%errorlevel%"
type "download-BL1.log"
exit /b %result%
