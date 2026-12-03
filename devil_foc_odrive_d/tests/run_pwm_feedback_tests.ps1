param([string]$Compiler='gcc')
$ErrorActionPreference='Stop'
$projectRoot=Split-Path -Parent $PSScriptRoot
$executable=Join-Path $PSScriptRoot '.build/test_pwm_feedback.exe'
New-Item -ItemType Directory -Path (Split-Path -Parent $executable) -Force | Out-Null
& $Compiler '-std=c99' '-Wall' '-Wextra' '-Werror' '-I' (Join-Path $projectRoot 'Board/Inc') (Join-Path $projectRoot 'Board/Src/motor_pwm_feedback.c') (Join-Path $PSScriptRoot 'test_pwm_feedback.c') '-lm' '-o' $executable
if ($LASTEXITCODE -ne 0) { throw 'PWM feedback test compilation failed.' }
& $executable
if ($LASTEXITCODE -ne 0) { throw 'PWM feedback tests failed.' }
