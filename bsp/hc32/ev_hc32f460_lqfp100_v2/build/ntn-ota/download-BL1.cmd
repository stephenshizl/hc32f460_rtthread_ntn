@echo off
cd /d "%~dp0"
python flash_station.py "flash-bl1.hex" --sha256 2d9ebcf6474d0013ee7965580154eb10bd8d1050a55219a55fe5dbe07361450c > "download-BL1.log" 2>&1
set "result=%errorlevel%"
type "download-BL1.log"
exit /b %result%
