@echo off
cd /d "%~dp0"
python flash_station.py "ntn-ota-l0.hex" --sha256 7b42a4b3a39fed07f4b47de5d101991a5432dacac2ed6242a4a6cb9346d73e71 > "download-ALL.log" 2>&1
set "result=%errorlevel%"
type "download-ALL.log"
exit /b %result%
