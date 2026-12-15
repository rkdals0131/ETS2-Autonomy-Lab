@echo off
cd /d "%~dp0.."
set "PATH=%CD%\.pixi\envs\default\Library\bin;%PATH%"
.pixi\envs\default\python.exe tools\catalog\workbench.py
if errorlevel 1 pause
