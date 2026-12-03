# 在工程目录内创建项目级 conda 环境并安装依赖
# 用法: powershell -ExecutionPolicy Bypass -File .\setup_env.ps1
$ErrorActionPreference = 'Stop'
$projectDir = $PSScriptRoot
$envDir = Join-Path $projectDir '.conda'
$python = Join-Path $envDir 'python.exe'

if (-not (Get-Command conda -ErrorAction SilentlyContinue)) {
    throw '未找到 conda，请先安装 Anaconda/Miniconda'
}

if (-not (Test-Path $python)) {
    Write-Host "创建项目环境: $envDir"
    conda create -y -p $envDir python=3.11
    if ($LASTEXITCODE -ne 0) { throw 'conda create 失败' }
} else {
    Write-Host "环境已存在: $envDir"
}

Write-Host '安装依赖 (conda-forge)...'
conda install -y -p $envDir -c conda-forge pyqt pyqtgraph pyserial numpy
if ($LASTEXITCODE -ne 0) {
    Write-Host 'conda 安装失败，尝试 pip...'
    & $python -m pip install -r (Join-Path $projectDir 'requirements.txt')
    if ($LASTEXITCODE -ne 0) { throw '依赖安装失败' }
}

Write-Host '检查依赖...'
& $python -c "import PyQt5.QtCore, pyqtgraph, serial, numpy; print('依赖 OK')"
if ($LASTEXITCODE -ne 0) { throw '依赖导入失败' }

Write-Host '运行协议自检...'
& $python (Join-Path $projectDir 'test_protocol.py')
if ($LASTEXITCODE -ne 0) { throw '协议自检失败' }

Write-Host ''
Write-Host '环境就绪。启动方式: 双击 start_tool.bat 或运行 .\.conda\python.exe main.py'
