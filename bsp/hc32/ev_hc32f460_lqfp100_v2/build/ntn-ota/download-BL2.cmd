@echo off
cd /d "%~dp0"
python flash_station.py "flash-bl2.hex" --sha256 3ca925c7ea48d226afd6b483a35b7b9a6846d56831b2a601797283cbb9cad531 > "download-BL2.log" 2>&1
set "result=%errorlevel%"
type "download-BL2.log"
exit /b %result%
