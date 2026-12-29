# Build a program for a board, flash it, reset the board and log its console
# for a while: one bench run. Prints the log and leaves it in -Log. Some
# programs' console shows a secret, so that is not in the shared temporary
# folder.
#
#   pwsh scripts/run.ps1 -Board nano -Program usb-webcam-probe -Seconds 90
#   pwsh scripts/run.ps1 -Board nano -Program usb-webcam-probe -Features psram-pool
#
# The port is the one whose bridge has the board's USB ID (docs/bench.md);
# -Serial picks among several such bridges, -Port names the port outright.
# esptool runs as `python -m esptool`, or under $env:ESPTOOL_PYTHON.
# While it runs, the bench's busy file (zomp-bench) says so, and a run
# waits while another session's disrupt file stands.
param(
  [Parameter(Mandatory)] [ValidateSet('nano', 'wt99p4c5-s1')] [string]$Board,
  [Parameter(Mandatory)] [string]$Program,
  [string[]]$Features = @(),
  [int]$Seconds = 60,
  [string]$Serial,
  [string]$Port,
  [string]$Log = (Join-Path (Split-Path $PSScriptRoot) "target/$Program.log")
)
$ErrorActionPreference = 'Stop'
$root = Split-Path $PSScriptRoot
$bridge = @{ 'nano' = 'VID_1A86&PID_55D3'; 'wt99p4c5-s1' = 'VID_10C4&PID_EA60' }[$Board]

if (-not $Port) {
  $ports = Get-PnpDevice -PresentOnly -Class Ports |
    Where-Object { $_.InstanceId -match [regex]::Escape($bridge) -and (-not $Serial -or $_.InstanceId -match [regex]::Escape($Serial)) }
  if (@($ports).Count -ne 1) {
    throw "found $(@($ports).Count) $Board bridges ($bridge); pass -Serial or -Port"
  }
  $Port = [regex]::Match($ports.FriendlyName, '\((COM\d+)\)').Groups[1].Value
}
"$Board on $Port"

$Log = [System.IO.Path]::GetFullPath($Log, $PWD.Path)
New-Item -ItemType Directory -Force (Split-Path $Log) | Out-Null
$image = [System.IO.Path]::ChangeExtension($Log, '.bin')
. "$PSScriptRoot/build.ps1"
$null = Build-Program $Board $Program $Features $image

$bench = Join-Path $HOME '.claude/bench'
New-Item -ItemType Directory -Force $bench | Out-Null
$busy = Join-Path $bench "esp32p4-boards-$Board-busy.txt"
while (Get-ChildItem $bench -Filter '*-disrupt.txt' | Where-Object {
    $end = [datetime]::Parse((Get-Content $_.FullName -TotalCount 1)).ToUniversalTime()
    $end -gt (Get-Date).ToUniversalTime().AddMinutes(-10)
  }) {
  'waiting: another session is disrupting the bench'
  Start-Sleep 10
}
$until = (Get-Date).ToUniversalTime().AddSeconds($Seconds + 300).ToString('yyyy-MM-ddTHH:mm:ssZ')
Set-Content $busy "$until`nesp32p4-boards: $Program on the $Board ($Port)"
try {
  $python = if ($env:ESPTOOL_PYTHON) { $env:ESPTOOL_PYTHON } else { 'python' }
  # The first slot, and no choice of another: with none, the first boots.
  & $python -m esptool --chip esp32p4 -p $Port --after no-reset erase-region 0xd000 0x2000
  if ($LASTEXITCODE) { throw 'erase failed' }
  & $python -m esptool --chip esp32p4 -p $Port write-flash 0x10000 $image
  if ($LASTEXITCODE) { throw 'flash failed' }
  Start-Sleep 1

  # RTS is wired to EN and DTR to the boot pin: open with both low, then
  # pulse RTS to reset into the program.
  $console = [System.IO.Ports.SerialPort]::new($Port, 115200)
  $console.DtrEnable = $false
  $console.RtsEnable = $false
  $console.Open()
  Set-Content $Log "=== $Program on the $Board, reset $(Get-Date -AsUTC -Format o)"
  try {
    $console.RtsEnable = $true; Start-Sleep -Milliseconds 200; $console.RtsEnable = $false
    $end = (Get-Date).AddSeconds($Seconds)
    while ((Get-Date) -lt $end) {
      $text = $console.ReadExisting()
      if ($text) { [System.IO.File]::AppendAllText($Log, $text) }
      Start-Sleep -Milliseconds 50
    }
  } finally { $console.Close() }
} finally { Remove-Item $busy -ErrorAction SilentlyContinue }

Get-Content $Log
"log: $Log"
