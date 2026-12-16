# The main PC as the robot's time server (Dec 16, rpi.md "Robot network"). On the TP-Link's omni-robot network the Pi
# has no internet, so it sets its clock from this PC's Windows Time service (NTP, UDP 123): the robot's and the PC's
# timestamps must agree for anything offloaded (Nav2 on the PC reads the Pi's scans and TF). The Pi asks the PC first
# and ntp.ubuntu.com after it (/etc/systemd/timesyncd.conf.d/omni.conf), so on the house Wi-Fi it still works.
#
# Run once, as administrator (it asks for elevation itself):
#   powershell -ExecutionPolicy Bypass -File ros\tools\pc_time_server.ps1
# Undo: pc_time_server.ps1 -Remove
param([switch]$Remove)

$admin = ([Security.Principal.WindowsPrincipal][Security.Principal.WindowsIdentity]::GetCurrent()).IsInRole(
    [Security.Principal.WindowsBuiltInRole]::Administrator)
if (-not $admin) {
    $a = @("-ExecutionPolicy", "Bypass", "-NoExit", "-File", "`"$PSCommandPath`"")
    if ($Remove) { $a += "-Remove" }
    Start-Process powershell.exe -Verb RunAs -ArgumentList $a
    exit
}

$key = "HKLM:\SYSTEM\CurrentControlSet\Services\W32Time\TimeProviders\NtpServer"
$rule = "NTP server for the robot (omni-robot)"
if ($Remove) {
    Set-ItemProperty -Path $key -Name Enabled -Value 0 -Type DWord
    Remove-NetFirewallRule -DisplayName $rule -ErrorAction SilentlyContinue
    Restart-Service w32time
    Write-Host "Removed: this PC no longer serves time."
    exit
}
Set-ItemProperty -Path $key -Name Enabled -Value 1 -Type DWord
# 5 = a time server and a reliable source: clients (systemd-timesyncd) accept its answers
Set-ItemProperty -Path "HKLM:\SYSTEM\CurrentControlSet\Services\W32Time\Config" -Name AnnounceFlags -Value 5 -Type DWord
Set-Service w32time -StartupType Automatic
Restart-Service w32time
w32tm /config /update | Out-Null
if (-not (Get-NetFirewallRule -DisplayName $rule -ErrorAction SilentlyContinue)) {
    New-NetFirewallRule -DisplayName $rule -Direction Inbound -Action Allow -Protocol UDP -LocalPort 123 `
        -RemoteAddress 192.168.0.0/24 | Out-Null
}
Write-Host "This PC now serves time (NTP) to the robot network 192.168.0.0/24."
w32tm /query /configuration | Select-String -Pattern "NtpServer|Enabled|AnnounceFlags"
