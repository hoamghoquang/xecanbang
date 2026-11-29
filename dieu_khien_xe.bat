@echo off
chcp 65001 >nul
title Dieu khien Xe Can Bang (HC-05)

set "PORT=AUTO"
set /p "INPUT_PORT=Nhap cong COM (bam Enter de tu dong tim HC-05): "
if not "%INPUT_PORT%"=="" set "PORT=%INPUT_PORT%"

echo.
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0dieu_khien_xe.ps1" -PortName "%PORT%" -BaudRate 9600

echo.
pause
