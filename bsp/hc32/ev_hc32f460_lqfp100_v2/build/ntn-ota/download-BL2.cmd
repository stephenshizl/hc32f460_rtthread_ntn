@echo off
cd /d "%~dp0"
python flash_station.py "flash-bl2.hex" --sha256 119eca10c37eec6394f60be31f2f6d6d1d33ef5b8028d54a486b22fa1621ca0b > "download-BL2.log" 2>&1
set "result=%errorlevel%"
type "download-BL2.log"
exit /b %result%
