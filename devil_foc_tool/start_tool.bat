@echo off
chcp 65001 >nul
cd /d %~dp0
if not exist ".conda\python.exe" (
    echo 首次运行，正在创建环境...
    powershell -ExecutionPolicy Bypass -File .\setup_env.ps1
)
.conda\python.exe main.py
if errorlevel 1 pause
