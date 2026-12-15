@echo off
cd /d "%~dp0..\..\.."
set "CASE=%~1"
if not defined CASE set CASE=blocked
apps\learn\.venv-cuda\Scripts\python.exe apps\sim\python\closed_loop.py run --jobs 1 --plan apps/sim/viewer/traffic.json --view gui --view-model apps/learn/runs/v3-stage3-v3/r1_s3/best.pt --case "%CASE%" --out apps/sim/out/observations/%RANDOM%-%RANDOM%
if errorlevel 1 pause
