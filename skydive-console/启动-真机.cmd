@echo off
chcp 65001 >nul
cd /d "%~dp0"
title EC66 Console - SSH
python server.py --backend ec66 --port 8000
pause
