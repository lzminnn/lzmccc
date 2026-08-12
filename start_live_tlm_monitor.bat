@echo off
setlocal

rem One-click launcher for the read-only STM32 TLM monitor.
rem Usage: double-click this file, or run: start_live_tlm_monitor.bat COM7

set "MONITOR_PORT=%~1"
if "%MONITOR_PORT%"=="" set "MONITOR_PORT=COM7"

set "PROJECT_ROOT=%~dp0"
set "MATLAB_EXE=E:\Program Files\MATLAB\R2024b\bin\matlab.exe"

if not exist "%MATLAB_EXE%" (
    echo MATLAB was not found at:
    echo %MATLAB_EXE%
    echo Edit MATLAB_EXE in this file if MATLAB is installed elsewhere.
    pause
    exit /b 1
)

if not exist "%PROJECT_ROOT%tools\live_tlm_monitor.m" (
    echo Monitor script was not found at:
    echo %PROJECT_ROOT%tools\live_tlm_monitor.m
    pause
    exit /b 1
)

echo Starting read-only TLM monitor on %MONITOR_PORT%...
echo The MATLAB monitor never sends serial commands.
echo Startup errors are written under Output\live_tlm_*_startup_error.txt.

"%MATLAB_EXE%" -nosplash -logfile "%PROJECT_ROOT%Output\live_tlm_launcher.log" -r "addpath('%PROJECT_ROOT%tools'); live_tlm_monitor('%MONITOR_PORT%');"

endlocal
