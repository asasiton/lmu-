@echo off
cd /d "%~dp0"
title LMU Xbox Haptics v3.3
where pyw >nul 2>nul
if %errorlevel%==0 (
    start "" pyw -3 "%~dp0LMUXboxHaptics.py"
    exit /b
)
where pythonw >nul 2>nul
if %errorlevel%==0 (
    start "" pythonw "%~dp0LMUXboxHaptics.py"
    exit /b
)
where py >nul 2>nul
if %errorlevel%==0 (
    py -3 "%~dp0LMUXboxHaptics.py"
    if errorlevel 1 pause
    exit /b
)
where python >nul 2>nul
if %errorlevel%==0 (
    python "%~dp0LMUXboxHaptics.py"
    if errorlevel 1 pause
    exit /b
)
echo Python 3 not found. Please install Python 3.
pause
