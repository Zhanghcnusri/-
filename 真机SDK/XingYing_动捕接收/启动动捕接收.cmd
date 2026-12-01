@echo off
chcp 65001 >nul
setlocal
cd /d "%~dp0"
set "MOCAP_PY=%LocalAppData%\Programs\Python\Python311\python.exe"
if exist "%MOCAP_PY%" (
  "%MOCAP_PY%" -u "%~dp0receiver.py" %*
) else (
  python -u "%~dp0receiver.py" %*
)
if errorlevel 1 (
  echo.
  echo 接收器启动失败，请把上面的错误发给助手。
)
pause
