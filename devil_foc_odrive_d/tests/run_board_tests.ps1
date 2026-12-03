param([string]$Compiler='gcc')
$ErrorActionPreference='Stop'
$projectDir=Split-Path -Parent $PSScriptRoot
$workspaceDir=Split-Path -Parent $projectDir
$buildDir=Join-Path $PSScriptRoot '.build'
New-Item -ItemType Directory -Path $buildDir -Force | Out-Null
foreach ($axisCount in @(1,2)) {
 foreach ($controlHz in @(10000,20000)) {
 $executable=Join-Path $buildDir "test_board_${axisCount}_${controlHz}.exe"
 & $Compiler '-std=c99' '-Wall' '-Wextra' '-Werror' "-DBOARD_MOTOR_COUNT=$axisCount" "-DBOARD_CONTROL_HZ=$controlHz" `
  '-I' (Join-Path $PSScriptRoot 'mocks') '-I' (Join-Path $PSScriptRoot 'board_mocks') `
  '-I' (Join-Path $projectDir 'Board/Inc') '-I' (Join-Path $projectDir 'App/Inc') `
  '-I' (Join-Path $workspaceDir 'foc_lib/include') `
  (Join-Path $PSScriptRoot 'test_board.c') (Join-Path $projectDir 'Board/Src/motor_tuning.c') `
  (Join-Path $projectDir 'Board/Src/motor_pwm_feedback.c') `
  (Join-Path $projectDir 'Board/Src/motor_feedback_adapter.c') `
  (Join-Path $projectDir 'App/Src/motor_config_store.c') (Join-Path $projectDir 'App/Src/motor_feedback_codec.c') `
  (Join-Path $workspaceDir 'foc_lib/src/foc.c') (Join-Path $workspaceDir 'foc_lib/src/foc_ctrl.c') `
  (Join-Path $workspaceDir 'foc_lib/src/foc_observer.c') (Join-Path $workspaceDir 'foc_lib/src/foc_sensorless.c') `
  '-lm' '-o' $executable
 if ($LASTEXITCODE -ne 0) { throw "Board compilation failed ($axisCount axes, $controlHz Hz)." }
 Write-Output "Board regression: $axisCount axes, $controlHz Hz"
 & $executable
 if ($LASTEXITCODE -ne 0) { throw "Board tests failed ($axisCount axes, $controlHz Hz)." }
 }
}
