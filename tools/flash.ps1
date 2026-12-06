# Flash the firmware: wait for the board to appear as the RPI-RP2 volume, copy the .uf2
# to it, and make sure the board really leaves BOOTSEL and comes back up as a USB device.
#
# Put the board into BOOTSEL in one of two ways:
#   - with usbcomcross firmware running: hold BOOT for more than 3 seconds
#     (or send `bootsel` to the control port);
#   - in any other case: hold BOOT while plugging in the cable.
#
# Exits with 0 only when the board has left BOOTSEL and, unless -DeviceId is empty,
# has enumerated again as that USB device. Otherwise it fails with the reason.

param(
    [string]$Uf2 = (Join-Path $PSScriptRoot '..\firmware\build\usbcomcross.uf2'),
    [int]$TimeoutSec = 180,
    # USB ID the new firmware enumerates with. Empty skips the check (for another .uf2).
    [string]$DeviceId = 'VID_1209&PID_C0C5',
    [int]$Attempts = 3
)

$ErrorActionPreference = 'Stop'

function Get-BootVolume {
    Get-Volume | Where-Object { $_.FileSystemLabel -eq 'RPI-RP2' -and $_.DriveLetter }
}

function Test-DevicePresent([string]$Id) {
    [bool](Get-PnpDevice -PresentOnly -ErrorAction SilentlyContinue |
        Where-Object { $_.InstanceId -like "USB\$Id*" -and $_.Status -eq 'OK' })
}

function Wait-Condition([scriptblock]$Condition, [double]$Seconds) {
    $deadline = (Get-Date).AddSeconds($Seconds)
    while ((Get-Date) -lt $deadline) {
        if (& $Condition) { return $true }
        Start-Sleep -Milliseconds 250
    }
    return [bool](& $Condition)
}

if (-not (Test-Path $Uf2)) { throw "$Uf2 not found: build the firmware first" }
$Uf2 = (Resolve-Path $Uf2).Path

Write-Host "waiting for the board in BOOTSEL (RPI-RP2 volume), up to $TimeoutSec s..."
if (-not (Wait-Condition { Get-BootVolume } $TimeoutSec)) {
    throw "the board never appeared: BOOTSEL not pressed, or a charge-only cable"
}

# With another board of the same kind plugged in, its presence would prove nothing.
$checkDevice = [bool]$DeviceId
if ($checkDevice -and (Test-DevicePresent $DeviceId)) {
    Write-Warning "another USB\$DeviceId device is connected: can't confirm that this board comes up"
    $checkDevice = $false
}

$left = $false
for ($attempt = 1; $attempt -le $Attempts -and -not $left; $attempt++) {
    $vol = Get-BootVolume
    if (-not $vol) { $left = $true; break }
    $drive = "$($vol.DriveLetter):\"

    # A freshly mounted volume can refuse writes for a moment; a copy made then fails
    # and the board stays in BOOTSEL. Wait until the bootloader's own file reads.
    if (-not (Wait-Condition { Test-Path (Join-Path $drive 'INFO_UF2.TXT') } 10)) {
        Write-Warning "$drive is not readable yet"
    }

    Write-Host "copying $(Split-Path $Uf2 -Leaf) to $drive (attempt $attempt of $Attempts)..."
    $copyError = $null
    try { Copy-Item -Path $Uf2 -Destination $drive -ErrorAction Stop } catch { $copyError = $_.Exception.Message }

    # The bootloader reboots as soon as it has written the last block, often before
    # Windows finishes the copy, so a copy error means nothing by itself: what counts
    # is whether the volume goes away.
    $left = Wait-Condition { -not (Get-BootVolume) } 10
    if (-not $left) {
        $why = if ($copyError) { ": $copyError" } else { "" }
        Write-Warning "the board is still in BOOTSEL after the copy$why"
    }
}

if (-not $left) {
    throw "the board did not leave BOOTSEL after $Attempts attempts: is $(Split-Path $Uf2 -Leaf) a valid RP2040 .uf2?"
}
Write-Host "the board left BOOTSEL"

if ($checkDevice) {
    Write-Host "waiting for USB\$DeviceId..."
    if (-not (Wait-Condition { Test-DevicePresent $DeviceId } 20)) {
        throw "the board left BOOTSEL but did not come up as USB\${DeviceId}: the new firmware may not start"
    }
    Write-Host "flashed: the board is up as USB\$DeviceId"
} else {
    Write-Host "flashed"
}
