@echo off
cd /d "%~dp0"
python flash_station.py "ntn-ota-l0.hex" --sha256 d88d3207596777fd446467f1864abfe6da05eab45cd12457d0285feef3181be0 > "download-ALL.log" 2>&1
set "result=%errorlevel%"
type "download-ALL.log"
exit /b %result%
