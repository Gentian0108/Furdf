@echo off
where py >nul 2>nul
if %ERRORLEVEL% EQU 0 (
    py -3 "%~dp0furdf-cli" %*
) else (
    python "%~dp0furdf-cli" %*
)
exit /b %ERRORLEVEL%
