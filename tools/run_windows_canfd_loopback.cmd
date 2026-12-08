@echo off
setlocal
if not defined AGV_CANFD_LOOPBACK_CACHE set "AGV_CANFD_LOOPBACK_CACHE=%LOCALAPPDATA%\AGV-CANFD"
set "AGV_CANFD_LOOPBACK_DIR=%AGV_CANFD_LOOPBACK_CACHE%\windows-loopback-v1"

if not exist "%AGV_CANFD_LOOPBACK_DIR%\run-loopback.cmd" (
    powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0install_windows_canfd_loopback.ps1"
    if errorlevel 1 (
        if "%~1"=="" pause
        exit /b 1
    )
)

call "%AGV_CANFD_LOOPBACK_DIR%\run-loopback.cmd" %*
exit /b %ERRORLEVEL%
