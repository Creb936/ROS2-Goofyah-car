# Run ONCE as Administrator: allow ROS 2 (DDS) and the Pi time sync from the robot router LAN.
# Without this, Windows Firewall drops the UDP traffic from the Raspberry Pi.
New-NetFirewallRule -DisplayName 'ROS2 robot LAN (UDP in)' -Direction Inbound -Protocol UDP `
    -RemoteAddress 192.168.0.0/24 -Action Allow -Profile Any | Out-Null
New-NetFirewallRule -DisplayName 'ROS2 robot LAN (TCP in)' -Direction Inbound -Protocol TCP `
    -RemoteAddress 192.168.0.0/24 -Action Allow -Profile Any | Out-Null
Write-Host 'Firewall rules added for 192.168.0.0/24'
