@echo off
title Live Expressions ST-Link - xecanbang
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0xem_bien_stlink.ps1" %*
if errorlevel 1 pause
