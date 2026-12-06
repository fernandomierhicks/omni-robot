# Keep the PC's clock on NTP to a few ms (README.md "Clocks"): run ONCE in an ADMIN PowerShell:
#
#   powershell -ExecutionPolicy Bypass -File "C:\Dropbox\Personal Projects\Robotics\omni-robot\characterization\wifi\fix_pc_clock.ps1"
#
# Why: the Windows Time service was stopped (it's trigger-started on a PC outside a domain and hadn't run), so the PC
# drifted: 1.2 s behind on Dec 2, 444 ms behind the Pi on Dec 4. Even running, its default syncs about once a week.
# This makes it start at boot, use public NTP servers in client mode, poll every 64-1024 s and discipline the clock
# every second. WSL follows Windows' clock. Check afterwards with: bash characterization/wifi/offload.sh clock
# Undo: w32tm /config /syncfromflags:domhier /update ; Set-Service W32Time -StartupType Manual

$ErrorActionPreference = "Stop"
if (-not ([Security.Principal.WindowsPrincipal][Security.Principal.WindowsIdentity]::GetCurrent()).IsInRole(
        [Security.Principal.WindowsBuiltInRole]::Administrator)) {
    Write-Host "Run this in an ADMIN PowerShell (right-click PowerShell > Run as administrator)." -ForegroundColor Red
    exit 1
}

Set-Service W32Time -StartupType Automatic
Start-Service W32Time

$cfg = "HKLM:\SYSTEM\CurrentControlSet\Services\W32Time\Config"
Set-ItemProperty $cfg -Name MinPollInterval -Value 6 -Type DWord      # 2^6  = 64 s
Set-ItemProperty $cfg -Name MaxPollInterval -Value 10 -Type DWord     # 2^10 = 1024 s
Set-ItemProperty $cfg -Name UpdateInterval -Value 100 -Type DWord     # adjust the clock every 1 s (in 10 ms units)

# 0x8 = client mode: polled at the intervals above
& w32tm /config /manualpeerlist:"time.cloudflare.com,0x8 time.google.com,0x8 pool.ntp.org,0x8" `
    /syncfromflags:manual /reliable:no /update
if ($LASTEXITCODE -ne 0) { Write-Host "w32tm /config failed ($LASTEXITCODE)" -ForegroundColor Red; exit 1 }
Restart-Service W32Time
Start-Sleep -Seconds 2
Write-Host "Peers now (should list time.cloudflare.com, not time.windows.com):"
& w32tm /query /peers
Start-Sleep -Seconds 2
& w32tm /resync /force
Start-Sleep -Seconds 3
& w32tm /query /status
Write-Host ""
Write-Host "Offset against an NTP server (should be a few ms):"
& w32tm /stripchart /computer:time.cloudflare.com /samples:3 /dataonly
