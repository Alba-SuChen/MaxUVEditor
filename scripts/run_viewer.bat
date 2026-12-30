@echo off
rem Launch the standalone MaxUVDock preview host with the correct Qt DLL search path.
rem Usage: scripts\run_viewer.bat [--demo grid^|cube^|sphere] [--size 1180x780]
setlocal
set "ROOT=%~dp0.."
for %%I in ("%ROOT%") do set "ROOT=%%~fI"
set "PATH=C:\Qt\Qt5.11.2\5.11.2\msvc2017_64\bin;%PATH%"
start "" "%ROOT%\build\bin\Release\MaxUVDockViewer.exe" %*
