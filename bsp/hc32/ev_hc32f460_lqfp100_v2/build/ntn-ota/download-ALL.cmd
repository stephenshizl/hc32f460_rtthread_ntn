@echo off
cd /d "%~dp0"
python flash_station.py "ntn-ota-l0.hex" --sha256 c812e863cc4c53e8c88b282e48de188e98367af9e4565921fa50196dce8d8959 > "download-ALL.log" 2>&1
set "result=%errorlevel%"
type "download-ALL.log"
exit /b %result%
