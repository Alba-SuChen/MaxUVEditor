@echo off
setlocal
set "SCRIPT_DIR=%~dp0"
if exist "%SCRIPT_DIR%MaxUVEditor_Installer.ps1" (
    set "PS1=%SCRIPT_DIR%MaxUVEditor_Installer.ps1"
) else if exist "%SCRIPT_DIR%installer\MaxUVEditor_Installer.ps1" (
    set "PS1=%SCRIPT_DIR%installer\MaxUVEditor_Installer.ps1"
) else (
    echo [MaxUVEditor] Installer script not found.
    pause
    exit /b 1
)
powershell.exe -NoProfile -ExecutionPolicy Bypass -WindowStyle Hidden -File "%PS1%" %*
exit /b %ERRORLEVEL%
