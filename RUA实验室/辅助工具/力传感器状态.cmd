@echo off
set "station=ubuntu20"
choice /C LR /M "L = Lab LAN, R = Remote Tailscale"
if errorlevel 2 set "station=ubuntu20-remote"
ssh -o BatchMode=yes -o ConnectTimeout=8 %station% "python3 ~/rua_offline_1216/ec66_eg/force_status.py"
pause
