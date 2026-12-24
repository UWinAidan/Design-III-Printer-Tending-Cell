param(
    [ValidateSet('normal','stuck','missing','hot','printer-fault','estop','unseated')]
    [string]$Scenario = 'normal'
)
$ErrorActionPreference = 'Stop'
$workspacePath = (Resolve-Path -LiteralPath (Join-Path $PSScriptRoot '..')).Path
$linuxPath = (& wsl.exe -d Ubuntu-24.04 -- wslpath -a $workspacePath)
if ($LASTEXITCODE -ne 0) {
    throw 'Ubuntu-24.04 is not ready. See code/ros2_ws/README.md for setup and restart steps.'
}
# Pass paths as arguments; no constructed Bash command or credential handling.
& wsl.exe -d Ubuntu-24.04 -- bash "$($linuxPath.Trim())/scripts/build_and_run.sh" $Scenario
if ($LASTEXITCODE -ne 0) {
    throw "ROS demo exited with code $LASTEXITCODE. Read the messages above."
}
