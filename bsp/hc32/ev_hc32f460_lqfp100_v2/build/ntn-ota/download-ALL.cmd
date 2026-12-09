@echo off
cd /d "%~dp0"
python flash_station.py "ntn-ota-l0.hex" --sha256 50aac158009769882f86607ebee1d88a57f4c4ff8fac0679eb8e6c27924d5f4c > "download-ALL.log" 2>&1
set "result=%errorlevel%"
type "download-ALL.log"
exit /b %result%
