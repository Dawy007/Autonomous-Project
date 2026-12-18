# Find the car's Raspberry Pi on the current network and keep the 'pi-ip' SSH address up to date.
#   powershell -ExecutionPolicy Bypass -File tools\find-pi.ps1
# 1. tries the name jarvis.local; 2. if that fails, scans the laptop's Wi-Fi subnet for the Pi's
# hardware (MAC) address; 3. writes the address found into the 'pi-ip' entry of ~/.ssh/config.
# -Scan skips the name lookup (useful to test the fallback).
param([switch]$Scan)
$mac = 'd8-3a-dd-65-cb-6c'
$cfg = "$env:USERPROFILE\.ssh\config"

function Set-PiIp($ip) {
    $text = Get-Content $cfg -Raw
    $new = [regex]::Replace($text, '(Host pi-ip\s+HostName )\S+', "`${1}$ip")
    if ($new -ne $text) { Set-Content -Path $cfg -Value $new -Encoding ascii -NoNewline }
}

# 1. the mDNS name
$ip = $null
if (-not $Scan) {
try {
    $ip = (Resolve-DnsName jarvis.local -Type A -ErrorAction Stop | Select-Object -First 1).IPAddress
} catch { $ip = $null }
if (-not $ip) {
    try { $ip = ([System.Net.Dns]::GetHostAddresses('jarvis.local') | Where-Object { $_.AddressFamily -eq 'InterNetwork' } | Select-Object -First 1).IPAddressToString } catch { $ip = $null }
}
}

# 2. scan the Wi-Fi subnet and look the Pi up by its MAC address
if (-not $ip) {
    $wifi = Get-NetIPConfiguration | Where-Object { $_.IPv4DefaultGateway -and $_.InterfaceAlias -like 'Wi-Fi*' } | Select-Object -First 1
    if (-not $wifi) { Write-Output 'Laptop is not on a Wi-Fi network: connect it to the phone hotspot.'; exit 1 }
    $base = ($wifi.IPv4Address.IPAddress -split '\.')[0..2] -join '.'
    Write-Output "Name lookup failed; scanning $base.0/24 ..."
    $jobs = 1..254 | ForEach-Object { [System.Net.NetworkInformation.Ping]::new().SendPingAsync("$base.$_", 400) }
    [System.Threading.Tasks.Task]::WaitAll($jobs)
    $line = arp -a | Select-String -Pattern $mac | Select-Object -First 1
    if ($line) { $ip = ($line.ToString().Trim() -split '\s+')[0] }
}

if (-not $ip) { Write-Output 'Pi not found: is it switched on, and is the laptop on the phone hotspot?'; exit 1 }
Set-PiIp $ip
Write-Output "Pi found at $ip  (ssh pi-ip now points there)"
