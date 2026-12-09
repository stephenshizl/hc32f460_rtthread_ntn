@echo off
cd /d "%~dp0"
python flash_station.py "flash-primary.hex" --sha256 d9d38bcbdf9a641ca7929c7abdc8eb09e7598c21f4815ba176a0c78dd391b9eb > "download-APP.log" 2>&1
set "result=%errorlevel%"
type "download-APP.log"
exit /b %result%
