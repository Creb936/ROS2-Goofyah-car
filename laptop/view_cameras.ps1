# Stereo camera images (abc left + cam1 right) in an OpenCV window: unlike RViz it keeps showing
# images after being minimised. Pass abc's IP (router DNS fakes *.local).
param([string]$PiIp = '192.168.0.147')
$ErrorActionPreference = 'Stop'
Set-Location $PSScriptRoot
$pixi = "$env:USERPROFILE\.pixi\bin\pixi.exe"
$route = Find-NetRoute -RemoteIPAddress $PiIp | Select-Object -First 2
$ip = $route[0].IPAddress
if (-not $ip -or $route[1].DestinationPrefix -eq '0.0.0.0/0') {
    throw "$PiIp is not on a directly connected network (would go through $ip). Is the Ethernet cable on the robot router?"
}
(Get-Content config\fastdds_template.xml) -replace '__IP__', $ip | Set-Content -Encoding UTF8 config\fastdds_stereo.xml
$env:FASTDDS_DEFAULT_PROFILES_FILE = "$PSScriptRoot\config\fastdds_stereo.xml"
Remove-Item Env:ROS_STATIC_PEERS -ErrorAction SilentlyContinue
Write-Host "Pi $PiIp via $ip"
& $pixi run python tools\stereo_view.py
