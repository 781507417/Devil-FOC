param([string]$Compiler = 'gcc')
$ErrorActionPreference = 'Stop'
$projectDir = Split-Path -Parent $PSScriptRoot
$buildDir = Join-Path $PSScriptRoot '.build'
New-Item -ItemType Directory -Path $buildDir -Force | Out-Null
$executable = Join-Path $buildDir 'test_config_store.exe'
& $Compiler '-std=c99' '-O2' '-Wall' '-Wextra' '-Werror' `
    '-I' (Join-Path $projectDir 'App/Inc') `
    (Join-Path $projectDir 'App/Src/motor_config_store.c') `
    (Join-Path $PSScriptRoot 'test_config_store.c') '-o' $executable
if ($LASTEXITCODE -ne 0) { throw 'Config store test compilation failed.' }
& $executable
if ($LASTEXITCODE -ne 0) { throw 'Config store tests failed.' }
$flashExecutable = Join-Path $buildDir 'test_flash.exe'
& $Compiler '-std=c99' '-O2' '-Wall' '-Wextra' '-Werror' `
    '-I' (Join-Path $PSScriptRoot 'flash_mocks') `
    '-I' (Join-Path $projectDir 'Board/Inc') `
    '-I' (Join-Path $projectDir 'App/Inc') `
    (Join-Path $projectDir 'Board/Src/motor_flash.c') `
    (Join-Path $PSScriptRoot 'test_flash.c') '-o' $flashExecutable
if ($LASTEXITCODE -ne 0) { throw 'Flash backend test compilation failed.' }
& $flashExecutable
if ($LASTEXITCODE -ne 0) { throw 'Flash backend tests failed.' }
