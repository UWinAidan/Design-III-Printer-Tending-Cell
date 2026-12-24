param([switch]$Software, [double]$Speed = 2, [switch]$SpaceMouse)
$ErrorActionPreference = 'Stop'
$codePath = Split-Path -Parent $PSScriptRoot
$scriptPath = Join-Path $codePath 'ros2_ws\scripts\run_full_demo.sh'
if ($scriptPath -notmatch '^([A-Za-z]):\\') {
    throw 'Place this checkout on a local Windows drive before launching WSL.'
}
$drive = $Matches[1].ToLowerInvariant()
$linuxScript = '/mnt/' + $drive + $scriptPath.Substring(2).Replace('\', '/')
$demoArgs = @()
if ($Software) { $demoArgs += 'software' }
$demoArgs += @('--speed', $Speed.ToString([Globalization.CultureInfo]::InvariantCulture))
$stopInput = $null
$statePath = $null
try {
    if ($SpaceMouse) {
        try {
            $statePath = Join-Path ([IO.Path]::GetTempPath()) ('gazebo-spacemouse-' + [guid]::NewGuid() + '.bin')
            if ($statePath -notmatch '^([A-Za-z]):\\') {
                throw 'SpaceMouse requires a local Windows temp directory.'
            }
            $stateInWsl = '/mnt/' + $Matches[1].ToLowerInvariant() + $statePath.Substring(2).Replace('\', '/')
            Add-Type -Path (Join-Path $PSScriptRoot 'SpaceMouseInput.cs') -ReferencedAssemblies 'System.dll','System.Windows.Forms.dll'
            $stopInput = [SpaceMouseInput]::Start($statePath)
            $demoArgs += @('--spacemouse-state', $stateInWsl)
        } catch {
            Write-Warning ("SpaceMouse startup failed. The demo will still open. " + $_.Exception.Message)
        }
    }
    $wslArgs = @('-d', 'Ubuntu-24.04', '--', 'bash', $linuxScript) + $demoArgs
    & wsl.exe @wslArgs
    if ($LASTEXITCODE -ne 0) {
        throw "Gazebo demo exited with code $LASTEXITCODE. Read the first error above."
    }
} finally {
    if ($null -ne $stopInput) { $stopInput.Invoke() }
    if ($null -ne $statePath) { Remove-Item -LiteralPath $statePath -ErrorAction SilentlyContinue }
}
