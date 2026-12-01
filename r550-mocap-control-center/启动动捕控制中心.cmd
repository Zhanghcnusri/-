@echo off
chcp 65001 >nul
setlocal
cd /d "%~dp0"
set "CENTER_PY=%LocalAppData%\Programs\Python\Python311\python.exe"
if exist "%CENTER_PY%" (
  "%CENTER_PY%" -u "%~dp0control_center.py"
) else (
  python -u "%~dp0control_center.py"
)
if errorlevel 1 (
  echo 启动失败，请把上面的错误发给助手。
  pause
)
