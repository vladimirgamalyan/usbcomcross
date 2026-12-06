# Flash the firmware: wait for the board to appear as the RPI-RP2 volume and copy the .uf2 to it.
#
# Put the board into BOOTSEL in one of two ways:
#   - with usbcomcross firmware running: hold BOOT for more than 3 seconds
#     (or send `bootsel` to the control port);
#   - in any other case: hold BOOT while plugging in the cable.

param(
    [string]$Uf2 = (Join-Path $PSScriptRoot '..\firmware\build\usbcomcross.uf2'),
    [int]$TimeoutSec = 180
)

$ErrorActionPreference = 'Stop'

if (-not (Test-Path $Uf2)) { throw "$Uf2 not found: build the firmware first" }
$Uf2 = (Resolve-Path $Uf2).Path

Write-Host "waiting for the board in BOOTSEL (RPI-RP2 volume), up to $TimeoutSec s..."

$deadline = (Get-Date).AddSeconds($TimeoutSec)
$vol = $null
while ((Get-Date) -lt $deadline) {
    $vol = Get-Volume | Where-Object { $_.FileSystemLabel -eq 'RPI-RP2' -and $_.DriveLetter }
    if ($vol) { break }
    Start-Sleep -Milliseconds 500
}

if (-not $vol) { throw "the board never appeared: BOOTSEL not pressed, or a charge-only cable" }

$drive = "$($vol.DriveLetter):"
Write-Host "found $drive, copying $(Split-Path $Uf2 -Leaf)..."

# The copy breaks off by itself: the board reboots before reading the file to the
# end, and Windows reports an error on a successful flash. Hence the try around Copy-Item.
try { Copy-Item -Path $Uf2 -Destination $drive -ErrorAction Stop } catch { }

Start-Sleep -Seconds 2
Write-Host "flashed, the board is rebooting"
