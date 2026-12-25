param(
    [Parameter(Position = 0)]
    [ValidateSet('all', 'slam', 'bridge')]
    [string]$Component = 'all',

    [string]$SimulatorPath = (Join-Path ([Environment]::GetFolderPath('UserProfile')) 'Downloads\fsds-v2.2.0-windows\FSDS.exe')
)

$ErrorActionPreference = 'Stop'
$composeDirectory = Join-Path $PSScriptRoot '.devcontainer'
$composeFile = Join-Path $composeDirectory 'docker-compose.yml'
$composeArgs = @('compose', '--project-directory', $composeDirectory, '-f', $composeFile)

$setup = @'
set -e
source /opt/ros/humble/setup.bash
source /root/Formula-Student-Driverless-Simulator/ros2/install/setup.bash
'@

if ($Component -eq 'all') {
    if (-not (Test-Path -LiteralPath $SimulatorPath -PathType Leaf)) {
        throw "FSDS.exe was not found at $SimulatorPath. Pass -SimulatorPath with the path to FSDS.exe."
    }
}

if ($Component -eq 'all') {
    $simulator = (Resolve-Path -LiteralPath $SimulatorPath).Path
    $simulatorDirectory = Split-Path -Parent $simulator
    $simulatorWindow = Get-Process -Name ([IO.Path]::GetFileNameWithoutExtension($simulator)), 'Blocks' -ErrorAction SilentlyContinue |
        Where-Object {
            $_.MainWindowHandle -ne 0 -and
            ($_.Path -eq $simulator -or $_.Path -like "$simulatorDirectory\FSOnline\Binaries\*")
        } |
        Select-Object -First 1
    if ($simulatorWindow) {
        Write-Host 'Using the open FSDS window.'
    } else {
        $settings = Join-Path $PSScriptRoot 'sim\settings.json'
        Write-Host "Opening FSDS from $simulator"
        Start-Process -FilePath $simulator -WorkingDirectory $simulatorDirectory -ArgumentList "-settings `"$settings`"" -WindowStyle Normal
    }
    Write-Host 'In FSDS, click Run simulation if the menu is open.'
    Write-Host 'Foxglove WebSocket: ws://127.0.0.1:8765'
    Write-Host "Layout: $(Join-Path $PSScriptRoot 'ws\src\fsds_slam\config\TREV Cone SLAM.json')"
}

if ($Component -in @('all', 'slam')) {
    & docker @composeArgs up -d --no-recreate dev
    if ($LASTEXITCODE -ne 0) { exit $LASTEXITCODE }

    $launch = @'
cd /workspaces/fsds_ros2/ws
test -x /opt/cone-slam/bin/python || bash ../.devcontainer/scripts/install-slam.sh
colcon build --symlink-install --packages-up-to fsds_slam
source install/setup.bash
'@
    if ($Component -eq 'all') {
        $launch += "`nexec bash ../.devcontainer/scripts/launch-fsds-session.sh"
    } else {
        $launch += "`nexec ros2 launch fsds_slam slam.launch.py foxglove:=true"
    }
} else {
    $launch = @'
exec ros2 launch fsds_ros2_bridge fsds_ros2_bridge.launch.py host:=host.docker.internal manual_mode:=true competition_mode:=false
'@
}

$command = ("$setup`n$launch").Replace("`r", '')
& docker @composeArgs exec dev bash -c $command
exit $LASTEXITCODE
