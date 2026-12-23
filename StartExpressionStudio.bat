@echo off
rem ============================================================
rem  Expression Studio launcher  ( runs tools\expression_studio.py )
rem
rem    double-click  : open the frame-by-frame preview GUI
rem    FILE argument : open that project file directly
rem
rem  ASCII-only on purpose: non-ASCII text in a .bat breaks on a
rem  console whose code page differs from the file encoding.
rem
rem  Keep angle brackets, pipes and redirect signs OUT of rem
rem  lines.  cmd.exe still parses them after rem, and a stray one
rem  silently creates or truncates the file it points at.
rem ============================================================
setlocal
cd /d "%~dp0"

set "SCRIPT=tools\expression_studio.py"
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
  echo         Install Python 3.9+ and tick "Add python.exe to PATH".
  pause
  exit /b 1
)

%PY% -c "import tkinter, PIL, numpy" >nul 2>nul
if errorlevel 1 (
  echo [!] Missing dependencies. Run:
  echo     %PY% -m pip install pillow numpy
  pause
  exit /b 1
)

echo Launching expression studio ...  (%PY%)
if "%~1"=="" (
  %PY% "%SCRIPT%"
) else (
  %PY% "%SCRIPT%" "%~1"
)

set "RC=%ERRORLEVEL%"
if not "%RC%"=="0" (
  echo.
  echo [ERROR] expression studio exited with code %RC% -- see messages above.
  pause
)
endlocal & exit /b %RC%
