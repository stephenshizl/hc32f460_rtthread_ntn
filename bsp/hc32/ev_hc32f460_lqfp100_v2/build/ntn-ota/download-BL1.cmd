@echo off
cd /d "%~dp0"
python flash_station.py "flash-bl1.hex" --sha256 9f0bb41ac66fdf451aed6d2db722658b492db03420a6330c640962932d761de8 > "download-BL1.log" 2>&1
set "result=%errorlevel%"
type "download-BL1.log"
exit /b %result%
