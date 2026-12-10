@echo off
cd /d "%~dp0"
python flash_station.py "flash-primary.hex" --sha256 10eec2e7e61961bdc37687ff453440a18ffbac6be151ad36592bb7957f0c835c > "download-APP.log" 2>&1
set "result=%errorlevel%"
type "download-APP.log"
exit /b %result%
