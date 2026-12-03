param([string]$Compiler = 'gcc')
$ErrorActionPreference = 'Stop'
$projectDir = Split-Path -Parent $PSScriptRoot
$workspaceDir = Split-Path -Parent $projectDir
$buildDir = Join-Path $PSScriptRoot '.build'
New-Item -ItemType Directory -Path $buildDir -Force | Out-Null
$common = @('-std=c99','-Wall','-Wextra','-Werror',
    '-I',(Join-Path $PSScriptRoot 'mocks'),
    '-I',(Join-Path $projectDir 'Board/Inc'),
    '-I',(Join-Path $projectDir 'App/Inc'),
    '-I',(Join-Path $workspaceDir 'foc_lib/include'))
$codecExe = Join-Path $buildDir 'test_feedback_codec.exe'
& $Compiler @common (Join-Path $projectDir 'App/Src/motor_feedback_codec.c') `
    (Join-Path $PSScriptRoot 'test_feedback_codec.c') '-o' $codecExe
if ($LASTEXITCODE -ne 0) { throw 'Feedback codec test compilation failed.' }
& $codecExe
if ($LASTEXITCODE -ne 0) { throw 'Feedback codec tests failed.' }
$adapterExe = Join-Path $buildDir 'test_feedback_adapter.exe'
& $Compiler @common (Join-Path $projectDir 'App/Src/motor_feedback_codec.c') `
    (Join-Path $projectDir 'Board/Src/motor_feedback_adapter.c') `
    (Join-Path $PSScriptRoot 'test_feedback_adapter.c') '-o' $adapterExe
if ($LASTEXITCODE -ne 0) { throw 'Feedback adapter test compilation failed.' }
& $adapterExe
if ($LASTEXITCODE -ne 0) { throw 'Feedback adapter tests failed.' }
foreach ($axisCount in @(1,2)) {
    $appExe = Join-Path $buildDir "test_feedback_app_$axisCount.exe"
    & $Compiler @common "-DBOARD_MOTOR_COUNT=$axisCount" `
        (Join-Path $projectDir 'App/Src/motor_app.c') `
        (Join-Path $projectDir 'App/Src/motor_protocol.c') `
    (Join-Path $projectDir 'App/Src/motor_transport.c') `
        (Join-Path $PSScriptRoot 'test_app.c') '-o' $appExe
    if ($LASTEXITCODE -ne 0) { throw "Feedback app compilation failed ($axisCount axes)." }
    & $appExe
    if ($LASTEXITCODE -ne 0) { throw "Feedback app tests failed ($axisCount axes)." }
}
