@echo off
setlocal
set "CENTER_PY=%LocalAppData%\Programs\Python\Python311\python.exe"
if exist "%CENTER_PY%" (
  "%CENTER_PY%" -u "%~dp0control_center.py" --b1
) else (
  python -u "%~dp0control_center.py" --b1
)
if errorlevel 1 pause
