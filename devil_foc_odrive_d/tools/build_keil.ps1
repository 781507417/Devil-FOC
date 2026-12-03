param(
    [string]$Keil = 'D:\Keil_v5\UV4\UV4.exe',
    [ValidateSet('CDC', 'WinUSB')][string]$Transport = 'CDC',
    [ValidateSet(1, 2)][int]$MotorCount = 1,
    [ValidateSet(0, 10000, 20000)][int]$ControlHz = 0
)
$ErrorActionPreference = 'Stop'
$projectRoot = [IO.Path]::GetFullPath((Join-Path $PSScriptRoot '..'))
$sourceProject = Join-Path $projectRoot 'MDK-ARM\devil_foc_odrive.uvprojx'
$sourceDirectory = Split-Path -Parent $sourceProject
$buildDirectory = Join-Path $projectRoot 'build'
$targetName = if ($Transport -eq 'WinUSB') { 'devil_foc_odrive_winusb' } else { 'devil_foc_odrive' }
if ($ControlHz -eq 0) { $ControlHz = if ($MotorCount -eq 2) { 10000 } else { 20000 } }
$variant = '{0}_m{1}_{2}hz' -f $targetName, $MotorCount, $ControlHz
$variantDirectory = Join-Path $buildDirectory $variant
# Keep the generated project path short; source/output paths stay absolute.
$stagingDirectory = Join-Path ([IO.Path]::GetTempPath()) ('dfoc-' + [Guid]::NewGuid().ToString('N').Substring(0, 12))
$projectFile = Join-Path $stagingDirectory 'foc.uvprojx'
$logFile = Join-Path $variantDirectory 'keil_build.log'
if (-not (Test-Path -LiteralPath $Keil)) { throw "Keil not found: $Keil" }
New-Item -ItemType Directory -Path $buildDirectory -Force | Out-Null
# Keep the file, hold its exclusive handle only while building. Unlike a
# sentinel file, a process crash releases this lock without manual cleanup.
$lockPath = Join-Path $buildDirectory 'keil_build.lock'
try {
    $buildLock = [IO.File]::Open($lockPath, [IO.FileMode]::OpenOrCreate,
                               [IO.FileAccess]::ReadWrite, [IO.FileShare]::None)
} catch {
    throw "Cannot acquire build lock; another script may be building this project: $lockPath. $($_.Exception.Message)"
}
try {
    # Generate an isolated build project with structured XML. The maintained
    # uVision project and other variants' object files are never rewritten.
    New-Item -ItemType Directory -Path $variantDirectory -Force | Out-Null
    New-Item -ItemType Directory -Path $stagingDirectory -Force | Out-Null
    [xml]$project = Get-Content -LiteralPath $sourceProject -Raw
    foreach ($node in @($project.Project.Targets.Target)) {
        if ($node.TargetName -ne $targetName) { [void]$node.ParentNode.RemoveChild($node) }
    }
    $target = $project.Project.Targets.Target
    if (-not $target -or $target.TargetName -ne $targetName) { throw "Missing target $targetName" }
    foreach ($node in $project.SelectNodes('//FilePath')) {
        $node.InnerText = [IO.Path]::GetFullPath((Join-Path $sourceDirectory $node.InnerText))
    }
    foreach ($node in $project.SelectNodes('//IncludePath')) {
        if (-not [string]::IsNullOrWhiteSpace($node.InnerText)) {
            $paths = foreach ($path in $node.InnerText.Split(';')) {
                if (-not [string]::IsNullOrWhiteSpace($path)) {
                    [IO.Path]::GetFullPath((Join-Path $sourceDirectory $path))
                }
            }
            $node.InnerText = $paths -join ';'
        }
    }
    $common = $target.TargetOption.TargetCommonOption
    $common.OutputDirectory = $variantDirectory + '\'
    $common.ListingPath = $variantDirectory + '\'
    $common.OutputName = $variant
    $controls = $target.TargetOption.TargetArmAds.Cads.VariousControls
    $defines = @($controls.Define.Split(',') | Where-Object { $_ -notmatch '^BOARD_(MOTOR_COUNT|CONTROL_HZ)=' })
    $controls.Define = ($defines + "BOARD_MOTOR_COUNT=$MotorCount" + "BOARD_CONTROL_HZ=$ControlHz") -join ','
    $xmlSettings = [Xml.XmlWriterSettings]::new()
    # uVision 5 rejects UTF-8 BOM in the generated project before compiling.
    $xmlSettings.Encoding = [Text.UTF8Encoding]::new($false)
    $xmlSettings.Indent = $true
    $xmlWriter = [Xml.XmlWriter]::Create($projectFile, $xmlSettings)
    try { $project.Save($xmlWriter) } finally { $xmlWriter.Dispose() }
    Write-Output "Building $variant; no device connection or programming."
    # Do not run a manual Keil GUI build of the same target concurrently.
    # Truncate only the known log file; keep project/object files intact.
    [IO.File]::WriteAllText($logFile, '')
    $buildArguments = '-r "{0}" -t "{2}" -o "{1}"' -f $projectFile, $logFile, $targetName
    $buildProcess = Start-Process -FilePath $Keil -ArgumentList $buildArguments -WindowStyle Hidden -PassThru
    $buildTimer = [Diagnostics.Stopwatch]::StartNew()
    while (-not $buildProcess.WaitForExit(1000)) {
        if ($buildTimer.Elapsed.TotalSeconds -gt 180) {
            $buildProcess.Kill()
            $buildProcess.WaitForExit()
            throw "Keil build timed out after 180 seconds (possible project dialog). Log: $logFile"
        }
    }
    if (-not (Test-Path -LiteralPath $logFile)) { throw 'Keil did not produce a build log.' }
    $buildLog = Get-Content -LiteralPath $logFile -Raw
    Write-Output $buildLog
    if ($buildProcess.ExitCode -ne 0 -or $buildLog -notmatch '0 Error\(s\), 0 Warning\(s\)') {
        throw "Keil build failed or reported warnings. Exit code: $($buildProcess.ExitCode). Log: $logFile"
    }
    # Refuse a successful compiler result if its image overlaps parameter
    # sectors 10/11. Inspect actual load addresses, not just reported code size.
    $hexFile = Join-Path $variantDirectory ($variant + '.hex')
    $scatterFile = Join-Path $variantDirectory ($variant + '.sct')
    $scatter = Get-Content -LiteralPath $scatterFile -Raw
    if ($scatter -notmatch 'LR_IROM1\s+0x08000000\s+0x000[Cc]0000') {
        throw 'Linker did not reserve Flash sectors 10/11 (application size must be 0xC0000).'
    }
    [uint64]$upperAddress = 0
    [uint64]$lastLoadAddress = 0
    foreach ($line in Get-Content -LiteralPath $hexFile) {
        if (-not $line.StartsWith(':') -or $line.Length -lt 11) { throw 'Malformed Intel HEX.' }
        $count = [Convert]::ToUInt32($line.Substring(1, 2), 16)
        $address = [Convert]::ToUInt32($line.Substring(3, 4), 16)
        $kind = [Convert]::ToUInt32($line.Substring(7, 2), 16)
        if ($kind -eq 4) { $upperAddress = [uint64][Convert]::ToUInt32($line.Substring(9, 4), 16) * 65536 }
        elseif ($kind -eq 2) { $upperAddress = [uint64][Convert]::ToUInt32($line.Substring(9, 4), 16) * 16 }
        elseif ($kind -eq 0 -and $count -gt 0) {
            [uint64]$startAddress = $upperAddress + $address
            [uint64]$endAddress = $startAddress + $count
            if ($startAddress -lt 0x08000000 -or $endAddress -gt 0x080C0000) {
                throw ('HEX load range overlaps reserved Flash or lies outside application: 0x{0:X8}..0x{1:X8}' -f $startAddress, ($endAddress-1))
            }
            if ($endAddress -gt $lastLoadAddress) { $lastLoadAddress = $endAddress }
        }
    }
    if ($lastLoadAddress -eq 0) { throw 'HEX contains no application load data.' }
    Write-Output ('Verified Flash reservation: image ends at 0x{0:X8}; parameters start at 0x080C0000.' -f ($lastLoadAddress-1))
    Write-Output "Verified clean rebuild: $projectFile"
    Write-Output "HEX: $hexFile"
} finally {
    $buildLock.Dispose()
}
