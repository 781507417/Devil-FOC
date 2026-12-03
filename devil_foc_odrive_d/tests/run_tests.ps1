param([string]$Compiler = 'gcc')

$ErrorActionPreference = 'Stop'
$projectDir = Split-Path -Parent $PSScriptRoot
$workspaceDir = Split-Path -Parent $projectDir
$buildDir = Join-Path $PSScriptRoot '.build'
New-Item -ItemType Directory -Path $buildDir -Force | Out-Null

$commonArguments = @(
    '-std=c99', '-Wall', '-Wextra', '-Werror',
    '-I', (Join-Path $PSScriptRoot 'mocks'),
    '-I', (Join-Path $projectDir 'Board/Inc'),
    '-I', (Join-Path $projectDir 'App/Inc'),
    '-I', (Join-Path $workspaceDir 'foc_lib/include')
)

$deviceExecutable = Join-Path $buildDir 'test_devices.exe'
& $Compiler @commonArguments (Join-Path $projectDir 'Board/Src/motor_devices.c') `
    (Join-Path $PSScriptRoot 'test_devices.c') '-o' $deviceExecutable
if ($LASTEXITCODE -ne 0) { throw 'Device test compilation failed.' }
& $deviceExecutable
if ($LASTEXITCODE -ne 0) { throw 'Device tests failed.' }

$dualDeviceExecutable = Join-Path $buildDir 'test_devices_dual.exe'
& $Compiler @commonArguments '-DBOARD_MOTOR_COUNT=2' `
    (Join-Path $projectDir 'Board/Src/motor_devices.c') `
    (Join-Path $PSScriptRoot 'test_devices.c') '-o' $dualDeviceExecutable
if ($LASTEXITCODE -ne 0) { throw 'Dual device test compilation failed.' }
& $dualDeviceExecutable
if ($LASTEXITCODE -ne 0) { throw 'Dual device tests failed.' }

$appExecutable = Join-Path $buildDir 'test_app.exe'
& $Compiler @commonArguments (Join-Path $projectDir 'App/Src/motor_app.c') `
    (Join-Path $projectDir 'App/Src/motor_protocol.c') `
    (Join-Path $projectDir 'App/Src/motor_transport.c') `
    (Join-Path $projectDir 'App/Src/motor_feedback_codec.c') `
    (Join-Path $PSScriptRoot 'test_app.c') '-o' $appExecutable
if ($LASTEXITCODE -ne 0) { throw 'Application test compilation failed.' }
& $appExecutable
if ($LASTEXITCODE -ne 0) { throw 'Application tests failed.' }

# Compile the actual CubeMX CDC interface with only its USB stack mocked.
$cdcExecutable = Join-Path $buildDir 'test_cdc_if.exe'
& $Compiler '-std=c99' '-Wall' '-Wextra' '-Werror' `
    '-I' (Join-Path $PSScriptRoot 'cdc_mocks') `
    '-I' (Join-Path $projectDir 'USB_DEVICE/App') `
    '-I' (Join-Path $projectDir 'App/Inc') `
    (Join-Path $projectDir 'USB_DEVICE/App/usbd_cdc_if.c') `
    (Join-Path $PSScriptRoot 'test_cdc_if.c') '-o' $cdcExecutable
if ($LASTEXITCODE -ne 0) { throw 'CDC interface test compilation failed.' }
& $cdcExecutable
if ($LASTEXITCODE -ne 0) { throw 'CDC interface tests failed.' }

# The same actual board source is exercised for both axis counts.
& (Join-Path $PSScriptRoot 'run_board_tests.ps1') -Compiler $Compiler
