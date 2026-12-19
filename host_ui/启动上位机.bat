@echo off
chcp 65001 >nul
cd /d "%~dp0"
set "PY=D:\Espressif\tools\python\v6.1.1\venv\Scripts\python.exe"
if exist "%PY%" (
    "%PY%" foc_host_server.py
) else (
    python foc_host_server.py
)
pause
