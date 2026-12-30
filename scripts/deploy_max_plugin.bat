@echo off
rem Deploy the built .gup into the 3ds Max 2020 plug-ins folder and run a quick sanity check.
rem Usage: scripts\deploy_max_plugin.bat
setlocal

set "ROOT=%~dp0.."
for %%I in ("%ROOT%") do set "ROOT=%%~fI"

set "SRC=%ROOT%\build\bin\maxplugin\Release\MaxUVEditor.gup"
set "ICON_SRC=%ROOT%\assets\icons\MaxUVEditor_icon.png"
set "ICO_SRC=%ROOT%\assets\icons\MaxUVEditor_icon.ico"
set "DST=D:\Program Files\Autodesk\3ds Max 2020\plugins"

if not exist "%SRC%" (
    echo [MaxUVEditor] built plug-in not found: %SRC%
    echo               run scripts\build.bat first.
    exit /b 1
)
if not exist "%DST%" (
    echo [MaxUVEditor] 3ds Max plug-ins folder not found: %DST%
    exit /b 1
)

tasklist /FI "IMAGENAME eq 3dsmax.exe" 2>nul | find /I "3dsmax.exe" >nul
if not errorlevel 1 (
    echo [MaxUVEditor] 3dsmax.exe is running - forcing close before deploy...
    taskkill /F /IM 3dsmax.exe >nul 2>&1
    timeout /t 2 /nobreak >nul
)

if exist "%DST%\MaxUVDock.gup" del /F /Q "%DST%\MaxUVDock.gup" >nul 2>&1
if exist "%DST%\MaxUVDock_icon.png" del /F /Q "%DST%\MaxUVDock_icon.png" >nul 2>&1

copy /Y "%SRC%" "%DST%\MaxUVEditor.gup" >nul
if errorlevel 1 (
    echo [MaxUVEditor] copy failed - close 3ds Max if it is running and retry.
    exit /b 1
)
if exist "%ICON_SRC%" (
    copy /Y "%ICON_SRC%" "%DST%\MaxUVEditor_icon.png" >nul
)
if exist "%ICO_SRC%" (
    copy /Y "%ICO_SRC%" "%DST%\MaxUVEditor_icon.ico" >nul
)
echo [MaxUVEditor] deployed to "%DST%\MaxUVEditor.gup"
exit /b 0
