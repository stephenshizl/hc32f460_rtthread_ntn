@echo off
cd /d "%~dp0"
python flash_station.py "flash-bl2.hex" --sha256 81283c351ed00bf4728a45db174eabea8d0abcf62ef3da7f3cc3c867e7ba4d22 > "download-BL2.log" 2>&1
set "result=%errorlevel%"
type "download-BL2.log"
exit /b %result%
