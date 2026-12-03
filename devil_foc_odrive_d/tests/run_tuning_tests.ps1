param([string]$Compiler = 'gcc')
$ErrorActionPreference = 'Stop'
$projectDir = Split-Path -Parent $PSScriptRoot
$buildDir = Join-Path $PSScriptRoot '.build'
New-Item -ItemType Directory -Path $buildDir -Force | Out-Null
$exe = Join-Path $buildDir 'test_tuning.exe'
& $Compiler '-std=c99' '-Wall' '-Wextra' '-Werror' '-pedantic' `
    '-I' (Join-Path $projectDir 'Board/Inc') `
    (Join-Path $projectDir 'Board/Src/motor_tuning.c') `
    (Join-Path $PSScriptRoot 'test_tuning.c') '-lm' '-o' $exe
if ($LASTEXITCODE -ne 0) { throw 'Tuning test compilation failed.' }
& $exe
if ($LASTEXITCODE -ne 0) { throw 'Tuning tests failed.' }
