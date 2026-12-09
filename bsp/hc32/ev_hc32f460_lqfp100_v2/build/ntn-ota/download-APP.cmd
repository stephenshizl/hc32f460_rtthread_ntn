@echo off
cd /d "%~dp0"
python flash_station.py "flash-primary.hex" --sha256 2e5fb3995fc5cb22398aa2c34ab4cdbd67d56415e88f651fb502df51fc7bee83 > "download-APP.log" 2>&1
set "result=%errorlevel%"
type "download-APP.log"
exit /b %result%
