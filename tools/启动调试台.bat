@echo off
rem ============================================================
rem  Bus Servo Tuner launcher   ->   tools\servo_tuner.py
rem
rem    double-click  : auto-pick a USB serial port and connect
rem    COM7          : force that port
rem    none          : open the GUI, do NOT auto-connect
rem    auto          : same as double-click
rem    selftest      : run the parser self-test (no hardware)
rem    list          : list serial ports and exit
rem
rem  !! DO NOT reintroduce "%*" or "%VAR:~0,1%" into the argument
rem     dispatch below.  With an EMPTY argument those two on one
rem     line make cmd.exe pair the percent signs wrongly, mangle
rem     the line and abort the whole batch with
rem        "The syntax of the command is incorrect."
rem     (reproduced 2026-10-16: exit code 255, window flashed
rem      and vanished because the script died before the pause).
rem     Non-empty arguments happened to work, which is exactly why
rem     double-click broke while command-line tests passed.
rem
rem  Contents are ASCII-only on purpose: a .bat holding non-ASCII
rem  text breaks on a console whose code page differs from the
rem  file's encoding.  (The Chinese *filename* is fine.)
rem ============================================================
setlocal
set "SCRIPT=%~dp0servo_tuner.py"
set "ARG1=%~1"

if not exist "%SCRIPT%" (
  echo [ERROR] not found: "%SCRIPT%"
  pause
  exit /b 1
)

set "PY="
where python >nul 2>nul && set "PY=python"
if not defined PY ( where py >nul 2>nul && set "PY=py -3" )
if not defined PY (
  echo [ERROR] Python not found in PATH.
  pause
  exit /b 1
)

set "OPTS="
if /i "%ARG1%"=="none"      goto :run
if /i "%ARG1%"=="auto"      set "OPTS=--auto"     & goto :run
if /i "%ARG1%"=="selftest"  set "OPTS=--selftest" & goto :run
if /i "%ARG1%"=="list"      set "OPTS=--list"     & goto :run
if "%ARG1%"==""             set "OPTS=--auto"     & goto :run
set "OPTS=--port %ARG1%"

:run
echo Launching servo tuner ...  (%PY%)
%PY% "%SCRIPT%" %OPTS%

if errorlevel 1 (
  echo.
  echo [ERROR] the tuner exited with an error -- see the messages above.
  echo         common causes: the serial port is already held by another
  echo         window, idf.py monitor / a serial assistant is still open,
  echo         or the board is sitting in download mode.
  pause
)
endlocal
