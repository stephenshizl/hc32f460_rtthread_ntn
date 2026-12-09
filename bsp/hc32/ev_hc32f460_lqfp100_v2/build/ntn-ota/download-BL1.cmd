@echo off
cd /d "%~dp0"
python flash_station.py "flash-bl1.hex" --sha256 45e9d57910144978c2c5c4b7508138bdbae4389dc092ad4c4998d25f80edc0e7 > "download-BL1.log" 2>&1
set "result=%errorlevel%"
type "download-BL1.log"
exit /b %result%
