@echo off
cd /d "%~dp0"
title EC66 Console
python server.py --backend mock --port 8000 %*
pause
