@echo off
setlocal EnableExtensions DisableDelayedExpansion
pushd "%~dp0..\..\.." || exit /b 1
set "MODEL="
set "SCENE="
set "STAMP="
:parse
if "%~1"=="" goto run
if /i "%~1"=="--case" (
    if "%~2"=="" goto usage
    set "SCENE=%~2"
    shift
    shift
    goto parse
)
if /i "%~1"=="--view-model" (
    if "%~2"=="" goto usage
    shift
)
if defined MODEL goto usage
if /i "%~1"=="e2" set "MODEL=apps/learn/runs/v3-stage4-b/v3/r0_s4/best.pt"
if /i "%~1"=="v3" set "MODEL=apps/learn/runs/v3-stage5/v3/r0_s5/best.pt"
if /i "%~x1"==".pt" set "MODEL=%~1"
if not defined MODEL goto usage
if not exist "%MODEL%" (
    echo Model not found: "%MODEL%"
    goto usage
)
shift
goto parse

:run
for /f %%T in ('powershell.exe -NoProfile -Command "Get-Date -Format yyyyMMdd-HHmmss-fff"') do set "STAMP=%%T"
if not defined STAMP goto usage
set "OUT=apps/sim/out/observations/%STAMP%"
set "PY=%CD%\apps\learn\.venv-cuda\Scripts\python.exe"
set "OMP_NUM_THREADS=1"
set "OPENBLAS_NUM_THREADS=1"
set "MODEL_ARG="
set "CASE_ARG="
if defined MODEL set MODEL_ARG=--view-model "%MODEL%"
if defined SCENE set CASE_ARG=--case "%SCENE%"
echo %OUT%
pixi run "%PY%" -E apps/sim/python/closed_loop.py run --jobs 1 --plan apps/sim/viewer/stage5_demo.json --view gui --view-speed 2 --out "%OUT%" %MODEL_ARG% %CASE_ARG%
set "RESULT=%ERRORLEVEL%"
popd
exit /b %RESULT%

:usage
echo Demo.cmd [e2^|v3^|model.pt] [--case open^|blocked^|follow^|stop^|city]
popd
exit /b 2
