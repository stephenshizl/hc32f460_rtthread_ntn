@echo off
cd /d "%~dp0"
python flash_station.py "flash-primary.hex" --sha256 1fd680e43f319eb7f4511871d450ff8c24bf6cedd66076146c7d4a5c78f3e256 > "download-APP.log" 2>&1
set "result=%errorlevel%"
type "download-APP.log"
exit /b %result%
