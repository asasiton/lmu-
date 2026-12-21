@echo off
cd /d "%~dp0"
title Build LMUXboxHaptics.exe (v3.3)
echo [1/3] Checking Python...
set PY_CMD=
where py >nul 2>nul && set PY_CMD=py -3
if "%PY_CMD%"=="" where python >nul 2>nul && set PY_CMD=python
if "%PY_CMD%"=="" (
    echo Python 3 not found. Please install Python 3 first.
    pause
    exit /b 1
)
echo [2/3] Checking PyInstaller...
%PY_CMD% -m PyInstaller --version >nul 2>nul
if errorlevel 1 (
    %PY_CMD% -m pip install --upgrade pyinstaller
    if errorlevel 1 (
        echo Failed to install PyInstaller.
        pause
        exit /b 1
    )
)
echo [3/3] Building single-file LMUXboxHaptics.exe (v3.3 noupx)...
%PY_CMD% -m PyInstaller --noconfirm LMUXboxHaptics.spec
if errorlevel 1 (
    echo Build failed.
    pause
    exit /b 1
)
echo.
echo Done! Your EXE is located at: %~dp0dist\LMUXboxHaptics.exe
explorer "%~dp0dist"
pause
