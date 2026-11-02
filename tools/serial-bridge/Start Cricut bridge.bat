@echo off
rem Starts the Cricut serial bridge (see bridge.ps1). Disconnect Vitro Studio first.
rem Close this window to stop it. The script restarts itself when asked to (^RELOAD).
title Cricut bridge - close this window to stop
:again
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0bridge.ps1" %*
if %errorlevel%==3 goto again
pause
