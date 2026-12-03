param(
    [string]$Python = 'python',
    [string]$OutputDirectory = (Join-Path $PSScriptRoot 'build/windows')
)

$ErrorActionPreference = 'Stop'
$root = $PSScriptRoot
$output = [IO.Path]::GetFullPath($OutputDirectory)
$dist = Join-Path $output 'dist'
$work = Join-Path $output 'work'
& $Python -m PyInstaller --noconfirm --distpath $dist --workpath $work (Join-Path $root 'devil_foc.spec')
if ($LASTEXITCODE -ne 0) { throw 'PyInstaller failed.' }

$bundle = Join-Path $dist 'DevilFOC'
$gui = Join-Path $bundle 'DevilFOC.exe'
$cli = Join-Path $bundle 'devil_cli.exe'
$guiStart = [Diagnostics.ProcessStartInfo]::new($gui, '--self-test')
$guiStart.UseShellExecute = $false
$guiStart.CreateNoWindow = $true
$guiStart.Environment['QT_QPA_PLATFORM'] = 'offscreen'
$guiTest = [Diagnostics.Process]::Start($guiStart)
if (-not $guiTest.WaitForExit(30000)) {
    $guiTest.Kill()
    $guiTest.WaitForExit()
    throw 'GUI self-test timed out.'
}
if ($guiTest.ExitCode -ne 0) { throw 'GUI self-test failed.' }
& $cli --demo info
if ($LASTEXITCODE -ne 0) { throw 'Packaged CLI demo failed.' }

foreach ($name in @('README.md', 'PROTOCOL.md', 'protocol_spec.py', 'TWIN_USB_GUIDE.md', 'SCOPE_RECORDING_GUIDE.md', 'LIVE_DEBUG_GUIDE.md', 'LIVE_DEBUG_VERIFICATION_20261122.md', 'LOOP_MODES_DEBUG_20261122.md')) {
    Copy-Item -LiteralPath (Join-Path $root $name) -Destination $bundle -Force
}
Copy-Item -LiteralPath (Join-Path $root 'profiles') -Destination $bundle -Recurse -Force
$zip = Join-Path $output 'DevilFOC-Windows-x64.zip'
Compress-Archive -LiteralPath $bundle -DestinationPath $zip -Force
Get-FileHash -LiteralPath $zip -Algorithm SHA256
