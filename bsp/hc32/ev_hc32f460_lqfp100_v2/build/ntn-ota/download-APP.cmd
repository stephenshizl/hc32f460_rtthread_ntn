@echo off
cd /d "%~dp0"
python flash_station.py "flash-primary.hex" --sha256 92512667aad760caa131f4fbb2af9aa0d39ba79d15322314483996fc8ef2bc7a > "download-APP.log" 2>&1
set "result=%errorlevel%"
type "download-APP.log"
exit /b %result%
