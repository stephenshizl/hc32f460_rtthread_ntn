@echo off
cd /d "%~dp0"
python flash_station.py "flash-bl2.hex" --sha256 8e0e10fc92b24ac01a01a9960570db6d334d556946a3abc6406c662251477e62 > "download-BL2.log" 2>&1
set "result=%errorlevel%"
type "download-BL2.log"
exit /b %result%
