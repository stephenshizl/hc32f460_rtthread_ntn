@echo off
cd /d "%~dp0"
python flash_station.py "flash-bl2.hex" --sha256 f51428509a87a862433da304de1d94e2ed5a975a87d6f9d958b9ababfd775852 > "download-BL2.log" 2>&1
set "result=%errorlevel%"
type "download-BL2.log"
exit /b %result%
