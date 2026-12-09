@echo off
cd /d "%~dp0"
python flash_station.py "flash-bl1.hex" --sha256 ba0eebcbd9ab8946461dffbdd4b84023266cbd9fed38667d7ca5d3075e56c8ed > "download-BL1.log" 2>&1
set "result=%errorlevel%"
type "download-BL1.log"
exit /b %result%
