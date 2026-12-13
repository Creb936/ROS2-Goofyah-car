# Navigation on a SAVED map (no SLAM): map_server + AMCL + Nav2 + RViz2.
# Start the Pi hardware first (~/start_robot.sh on the Pi).
#   .\start_navmap.ps1                         newest map in maps\
#   .\start_navmap.ps1 -Map maps\map_X.yaml    a specific map
#   .\start_navmap.ps1 -NoRviz
param([string]$Map, [switch]$NoRviz)
$ErrorActionPreference = 'Stop'
Set-Location $PSScriptRoot
$pixi = "$env:USERPROFILE\.pixi\bin\pixi.exe"

# 0) Only one session at a time
& "$PSScriptRoot\stop_nav.ps1"

# 1) Which map
if (-not $Map) {
    $Map = (Get-ChildItem maps\map_*.yaml | Where-Object { $_.Name -notlike '*_nav2_params.yaml' } |
            Sort-Object LastWriteTime -Descending | Select-Object -First 1).FullName
}
if (-not $Map -or -not (Test-Path $Map)) { throw 'No saved map in maps\ (save one from a SLAM session first).' }
$Map = (Resolve-Path $Map).Path
$params = $Map -replace '\.yaml$', '_nav2_params.yaml'
if (-not (Test-Path $params)) { $params = "$PSScriptRoot\config\nav2_params.yaml" }
Write-Host "map:    $Map"
Write-Host "params: $params"

# 2) Interface on the robot router
$robotNets = 'TP-Link_AF0A', 'Xế siêu vip pro'
$ip = (Get-NetConnectionProfile -ErrorAction SilentlyContinue | Where-Object { $robotNets -contains $_.Name } |
       ForEach-Object { Get-NetIPAddress -AddressFamily IPv4 -InterfaceIndex $_.InterfaceIndex -ErrorAction SilentlyContinue } |
       Where-Object { $_.IPAddress -like '192.168.0.*' } | Select-Object -First 1).IPAddress
# AETA_212 (another Wi-Fi) also uses 192.168.0.x: only the robot router's interface is valid
if (-not $ip) { throw 'Not on the robot router network (192.168.0.x).' }
(Get-Content config\fastdds_template.xml) -replace '__IP__', $ip | Set-Content -Encoding UTF8 config\fastdds_robot.xml
$env:FASTDDS_DEFAULT_PROFILES_FILE = "$PSScriptRoot\config\fastdds_robot.xml"
Remove-Item Env:ROS_STATIC_PEERS -ErrorAction SilentlyContinue
Write-Host "robot link: $ip"

# 3) Time reference for the Pi
if (-not (Get-NetUDPEndpoint -LocalPort 7600 -ErrorAction SilentlyContinue)) {
    Start-Process -WindowStyle Hidden -FilePath $pixi -ArgumentList 'run', 'python', 'tools\time_server.py'
}

# 4) map_server + AMCL + Nav2 + RViz (each node logs to %USERPROFILE%\.ros\log)
$rviz = if ($NoRviz) { 'false' } else { 'true' }
& $pixi run ros2 launch launch\nav_map.launch.py "map:=$Map" "params_file:=$params" "rviz:=$rviz"
