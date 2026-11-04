@echo off
rem FormFit for Windows: double-click to start. The FormFit page opens in the browser; keep this window open while you
rem use it, and close it to stop FormFit.
cd /d "%~dp0"
set "PATH=%USERPROFILE%\.local\bin;%USERPROFILE%\.cargo\bin;%PATH%"
where uv >nul 2>nul && goto run
echo FormFit needs uv, which fetches Python and the libraries it uses. Installing uv...
powershell -NoProfile -ExecutionPolicy ByPass -Command "irm https://astral.sh/uv/install.ps1 | iex"
where uv >nul 2>nul && goto run
echo.
echo uv could not be installed. Follow "Install" in README.md, then start FormFit again.
pause
exit /b 1
:run
echo Starting FormFit. The first start downloads Python and the libraries, about 70 MB.
uv run cad/app.py
if errorlevel 1 pause
