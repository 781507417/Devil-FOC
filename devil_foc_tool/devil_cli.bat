@echo off
chcp 65001 >nul
set PYTHONIOENCODING=utf-8
cd /d %~dp0
if not exist ".conda\python.exe" (
    echo 首次运行，正在创建环境...
    powershell -ExecutionPolicy Bypass -File .\setup_env.ps1
)
.conda\python.exe devil_cli.py %*
