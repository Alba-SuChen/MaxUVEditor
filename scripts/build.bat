@echo off
rem MaxUVEditor build script (Windows / Visual Studio generator)
rem Usage: scripts\build.bat [extra cmake -D args...]
rem Outputs (Release):
rem   build\bin\Release\MaxUVDockViewer.exe        standalone preview host (acceptance host)
rem   build\bin\Release\muv_tests.exe              unit tests
rem   build\bin\maxplugin\Release\MaxUVEditor.gup    3ds Max 2020 plug-in
rem
rem NOTE: the project path contains non-ASCII characters; the Ninja generator + rc.exe
rem       fails on such paths, therefore the Visual Studio generator (MSBuild) is used.
setlocal

set "ROOT=%~dp0.."
for %%I in ("%ROOT%") do set "ROOT=%%~fI"

set "CMAKE=E:\Program Files\Microsoft Visual Studio\18\Community\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe"
set "QT_DIR=C:\Qt\Qt5.11.2\5.11.2\msvc2017_64"
set "MAX_SDK=D:\Program Files\Autodesk\3ds Max 2020 SDK\maxsdk"
set "BUILD_DIR=%ROOT%\build"

if not exist "%CMAKE%" (
    echo [MaxUVEditor] cmake.exe not found: %CMAKE%
    exit /b 1
)
if not exist "%MAX_SDK%\include\max.h" (
    echo [MaxUVEditor] 3ds Max SDK not found: %MAX_SDK%
    exit /b 1
)
if not exist "%QT_DIR%\bin\moc.exe" (
    echo [MaxUVEditor] Qt5 not found: %QT_DIR%
    exit /b 1
)

rem 3ds Max 2020: MSVC v141 (14.16) toolset + Qt 5.11.2
"%CMAKE%" -S "%ROOT%" -B "%BUILD_DIR%" -G "Visual Studio 18 2026" -A x64 -T v141 ^
    -DCMAKE_PREFIX_PATH="%QT_DIR%" ^
    -DCMAKE_POLICY_VERSION_MINIMUM=3.5 ^
    -DMUVD_QT_DIR="%QT_DIR%" ^
    -DMUVD_MAX_SDK_DIR="%MAX_SDK%" ^
    %*
if errorlevel 1 exit /b 1

"%CMAKE%" --build "%BUILD_DIR%" --config Release --parallel
if errorlevel 1 exit /b 1

echo [MaxUVEditor] build finished.
exit /b 0
