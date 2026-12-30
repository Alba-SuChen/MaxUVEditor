@echo off
chcp 65001 >nul
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0package_release.ps1" %*
if errorlevel 1 (
    echo.
    echo [错误] 打包失败，请检查上方输出。
    pause
    exit /b 1
)
echo.
echo [完成] 纯净分发包已生成在 dist 目录。
pause
