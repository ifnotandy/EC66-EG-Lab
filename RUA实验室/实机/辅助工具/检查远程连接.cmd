@echo off
ssh -o BatchMode=yes ubuntu20-remote "whoami && hostname && date"
if errorlevel 1 (echo Check Tailscale login, device sharing and SSH access.) else (echo Remote SSH OK.)
pause
