@echo off
chcp 65001 >nul
cd /d "%~dp0"
set "CAR_PYTHON=python"
if exist ".venv\Scripts\python.exe" set "CAR_PYTHON=.venv\Scripts\python.exe"
"%CAR_PYTHON%" -X utf8 server.py %*
pause
