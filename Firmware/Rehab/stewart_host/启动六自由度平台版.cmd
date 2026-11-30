@echo off
setlocal
cd /d "%~dp0"
where python >nul 2>&1
if errorlevel 1 goto py_launcher
python -B "%~dp0launch.py" %*
goto done
:py_launcher
py -3 -B "%~dp0launch.py" %*
:done
if errorlevel 1 pause
