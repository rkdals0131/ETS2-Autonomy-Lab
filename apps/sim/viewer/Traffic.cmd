@echo off
cd /d "%~dp0..\..\.."
set "CASE=%~1"
if not defined CASE set CASE=blocked
apps\learn\.venv-cuda\Scripts\python.exe apps\sim\python\closed_loop.py run --jobs 1 --plan apps/sim/viewer/traffic.json --view gui --case "%CASE%" --out apps/sim/out/interactive/%RANDOM%-%RANDOM%
if errorlevel 1 pause
