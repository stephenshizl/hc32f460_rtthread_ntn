@echo off
cd /d "%~dp0"
python flash_station.py "ntn-ota-l0.hex" --sha256 562358d56c83707d590b14fd76fc728217c82b5537ec1ea2d6f234d725eb4a35 > "download-ALL.log" 2>&1
set "result=%errorlevel%"
type "download-ALL.log"
exit /b %result%
