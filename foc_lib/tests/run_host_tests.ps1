param([string]$Compiler = 'gcc')

$ErrorActionPreference = 'Stop'
$libraryRoot = Split-Path -Parent $PSScriptRoot
$buildDirectory = Join-Path $libraryRoot '.build'
New-Item -ItemType Directory -Path $buildDirectory -Force | Out-Null
$testBinary = Join-Path $buildDirectory 'test_foc.exe'
& $Compiler '-std=c99' '-O2' '-Wall' '-Wextra' '-Werror' '-pedantic' `
    '-I' (Join-Path $libraryRoot 'include') `
    (Join-Path $libraryRoot 'src/foc.c') `
    (Join-Path $libraryRoot 'src/foc_ctrl.c') `
    (Join-Path $libraryRoot 'src/foc_observer.c') `
    (Join-Path $libraryRoot 'src/foc_sensorless.c') `
    (Join-Path $PSScriptRoot 'test_foc.c') '-lm' '-o' $testBinary
if ($LASTEXITCODE -ne 0) { throw "FOC host test compilation failed: $LASTEXITCODE" }
& $testBinary
if ($LASTEXITCODE -ne 0) { throw "FOC host tests failed: $LASTEXITCODE" }
$impedanceBinary = Join-Path $buildDirectory 'test_impedance.exe'
& $Compiler '-std=c99' '-O2' '-Wall' '-Wextra' '-Werror' '-pedantic' `
    '-I' (Join-Path $libraryRoot 'include') `
    (Join-Path $libraryRoot 'src/foc.c') (Join-Path $libraryRoot 'src/foc_ctrl.c') `
    (Join-Path $libraryRoot 'src/foc_observer.c') (Join-Path $libraryRoot 'src/foc_sensorless.c') `
    (Join-Path $PSScriptRoot 'test_impedance.c') '-lm' '-o' $impedanceBinary
if ($LASTEXITCODE -ne 0) { throw "Impedance compilation failed: $LASTEXITCODE" }
& $impedanceBinary
if ($LASTEXITCODE -ne 0) { throw "Impedance tests failed: $LASTEXITCODE" }
$currentImpedanceBinary = Join-Path $buildDirectory 'test_current_impedance.exe'
& $Compiler '-std=c99' '-O2' '-Wall' '-Wextra' '-Werror' '-pedantic' `
    '-I' (Join-Path $libraryRoot 'include') `
    (Join-Path $libraryRoot 'src/foc.c') (Join-Path $libraryRoot 'src/foc_ctrl.c') `
    (Join-Path $libraryRoot 'src/foc_observer.c') (Join-Path $libraryRoot 'src/foc_sensorless.c') `
    (Join-Path $PSScriptRoot 'test_current_impedance.c') '-lm' '-o' $currentImpedanceBinary
if ($LASTEXITCODE -ne 0) { throw "Current impedance compilation failed: $LASTEXITCODE" }
& $currentImpedanceBinary
if ($LASTEXITCODE -ne 0) { throw "Current impedance tests failed: $LASTEXITCODE" }
$sensorlessBinary = Join-Path $buildDirectory 'test_sensorless.exe'
& $Compiler '-std=c99' '-O2' '-Wall' '-Wextra' '-Werror' '-pedantic' `
    '-I' (Join-Path $libraryRoot 'include') `
    (Join-Path $libraryRoot 'src/foc.c') (Join-Path $libraryRoot 'src/foc_ctrl.c') `
    (Join-Path $libraryRoot 'src/foc_observer.c') (Join-Path $libraryRoot 'src/foc_sensorless.c') `
    (Join-Path $PSScriptRoot 'test_sensorless.c') '-lm' '-o' $sensorlessBinary
if ($LASTEXITCODE -ne 0) { throw "Sensorless compilation failed: $LASTEXITCODE" }
& $sensorlessBinary
if ($LASTEXITCODE -ne 0) { throw "Sensorless tests failed: $LASTEXITCODE" }
$plantBinary = Join-Path $buildDirectory 'test_sensorless_plant.exe'
& $Compiler '-std=c99' '-O2' '-Wall' '-Wextra' '-Werror' '-pedantic' `
    '-I' (Join-Path $libraryRoot 'include') `
    (Join-Path $libraryRoot 'src/foc.c') (Join-Path $libraryRoot 'src/foc_ctrl.c') `
    (Join-Path $libraryRoot 'src/foc_observer.c') (Join-Path $libraryRoot 'src/foc_sensorless.c') `
    (Join-Path $PSScriptRoot 'test_sensorless_plant.c') '-lm' '-o' $plantBinary
if ($LASTEXITCODE -ne 0) { throw "PMSM plant compilation failed: $LASTEXITCODE" }
& $plantBinary | Tee-Object -FilePath (Join-Path $buildDirectory 'sensorless_metrics.txt')
if ($LASTEXITCODE -ne 0) { throw "PMSM plant tests failed: $LASTEXITCODE" }

# The recorded-PID comparison bank is entirely native/offline. Keep the
# Ki=0 saturation regression and conservative-default checks in routine CI.
& (Join-Path $PSScriptRoot 'run_current_robustness_tests.ps1') -Compiler $Compiler
