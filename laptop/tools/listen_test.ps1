# Quick receive test from Windows: can this machine see the Pi's ROS topics?
Set-Location $PSScriptRoot\..
$ip = (Get-NetIPAddress -AddressFamily IPv4 | Where-Object { $_.IPAddress -like '192.168.0.*' } | Select-Object -First 1).IPAddress
(Get-Content config\fastdds_template.xml) -replace '__IP__', $ip | Set-Content -Encoding UTF8 config\fastdds_robot.xml
$env:FASTDDS_DEFAULT_PROFILES_FILE = "$PWD\config\fastdds_robot.xml"
Write-Host "windows ip: $ip"
& "$env:USERPROFILE\.pixi\bin\pixi.exe" run --color never python tools\check_link.py
