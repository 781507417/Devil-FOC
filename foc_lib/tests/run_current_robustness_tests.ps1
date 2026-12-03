param([string]$Compiler = 'gcc')

$ErrorActionPreference = 'Stop'
$libraryRoot = Split-Path -Parent $PSScriptRoot
$buildDirectory = Join-Path $libraryRoot '.build'
New-Item -ItemType Directory -Path $buildDirectory -Force | Out-Null
$testBinary = Join-Path $buildDirectory 'test_current_robustness.exe'
& $Compiler '-std=c99' '-O2' '-Wall' '-Wextra' '-Werror' '-pedantic' `
    '-I' (Join-Path $libraryRoot 'include') `
    (Join-Path $libraryRoot 'src/foc.c') `
    (Join-Path $libraryRoot 'src/foc_ctrl.c') `
    (Join-Path $libraryRoot 'src/foc_observer.c') `
    (Join-Path $libraryRoot 'src/foc_sensorless.c') `
    (Join-Path $PSScriptRoot 'test_current_robustness.c') '-lm' '-o' $testBinary
if ($LASTEXITCODE -ne 0) { throw "Current robustness compilation failed: $LASTEXITCODE" }
& $testBinary '--matrix' (Join-Path $buildDirectory 'current_robustness_matrix.csv') |
    Tee-Object -FilePath (Join-Path $buildDirectory 'current_robustness.log')
if ($LASTEXITCODE -ne 0) { throw "Current robustness tests failed: $LASTEXITCODE" }
& $testBinary '--matrix-measured-smc' (Join-Path $buildDirectory 'current_robustness_measured_smc_matrix.csv') |
    Tee-Object -FilePath (Join-Path $buildDirectory 'current_robustness_measured_smc.log')
if ($LASTEXITCODE -ne 0) { throw "Measured-profile current robustness tests failed: $LASTEXITCODE" }
