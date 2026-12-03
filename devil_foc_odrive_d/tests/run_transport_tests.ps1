param([string]$Compiler = 'gcc')
$ErrorActionPreference = 'Stop'
$fw = Split-Path -Parent $PSScriptRoot
$build = Join-Path $PSScriptRoot '.build'
New-Item -ItemType Directory -Path $build -Force | Out-Null
$queueExe = Join-Path $build 'test_transport.exe'
& $Compiler -std=c99 -Wall -Wextra -Werror '-I' (Join-Path $PSScriptRoot 'mocks') '-I' (Join-Path $fw 'App/Inc') (Join-Path $fw 'App/Src/motor_transport.c') (Join-Path $PSScriptRoot 'test_transport.c') '-o' $queueExe
if ($LASTEXITCODE -ne 0) { throw 'Transport test compilation failed.' }
& $queueExe
if ($LASTEXITCODE -ne 0) { throw 'Transport tests failed.' }
$vendorExe = Join-Path $build 'test_winusb_class.exe'
& $Compiler -std=c99 -Wall -Wextra -Werror '-I' (Join-Path $PSScriptRoot 'vendor_mocks') '-I' (Join-Path $fw 'USB_DEVICE/App') '-I' (Join-Path $fw 'App/Inc') '-I' (Join-Path $fw 'Middlewares/ST/STM32_USB_Device_Library/Core/Inc') (Join-Path $fw 'USB_DEVICE/App/usbd_motor_winusb.c') (Join-Path $PSScriptRoot 'test_winusb_class.c') '-o' $vendorExe
if ($LASTEXITCODE -ne 0) { throw 'WinUSB class test compilation failed.' }
& $vendorExe
if ($LASTEXITCODE -ne 0) { throw 'WinUSB class tests failed.' }

foreach ($vendor in @(0,1)) {
$routerExe = Join-Path $build ('test_winusb_router_{0}.exe' -f $vendor)
& $Compiler -std=c99 -Wall -Wextra -Werror -ffunction-sections -fdata-sections '-Wl,--gc-sections' ('-DMOTOR_USB_WINUSB={0}' -f $vendor) '-I' (Join-Path $PSScriptRoot 'vendor_mocks') '-I' (Join-Path $fw 'USB_DEVICE/App') '-I' (Join-Path $fw 'App/Inc') '-I' (Join-Path $fw 'Middlewares/ST/STM32_USB_Device_Library/Core/Inc') (Join-Path $fw 'Middlewares/ST/STM32_USB_Device_Library/Core/Src/usbd_ctlreq.c') (Join-Path $fw 'USB_DEVICE/App/usbd_motor_winusb.c') (Join-Path $PSScriptRoot 'test_winusb_router.c') '-o' $routerExe
if ($LASTEXITCODE -ne 0) { throw 'WinUSB core routing test compilation failed.' }
& $routerExe
if ($LASTEXITCODE -ne 0) { throw 'WinUSB core routing tests failed.' }
}
