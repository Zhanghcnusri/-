@echo off
chcp 65001 >nul
cd /d "%~dp0"
if exist "%LocalAppData%\Programs\Python\Python311\python.exe" (
  "%LocalAppData%\Programs\Python\Python311\python.exe" "%~dp0launch_panel.py"
) else (
  py -3 "%~dp0launch_panel.py"
)
if errorlevel 1 (
  echo 启动未完成。请检查 Python 和 paramiko 是否可用。
  pause
)
