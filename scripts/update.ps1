# Build a program, sign it, and send it to a board on the network, which
# installs it and restarts into it.
#
#   pwsh scripts/update.ps1 -Program climate-page -Address <address>
#   pwsh scripts/update.ps1 -NewKey
#
# -NewKey makes the signing key, once: programs built from then on take
# updates signed with it. Keep a copy of it: without it, a board takes a
# program only over USB. The key is $env:UPDATE_KEY_FILE, or
# ~/.config/esp32p4-boards/update-key.
[CmdletBinding(DefaultParameterSetName = 'Send')]
param(
  [Parameter(Mandatory, ParameterSetName = 'Send')] [string]$Program,
  [Parameter(Mandatory, ParameterSetName = 'Send')] [string]$Address,
  [Parameter(ParameterSetName = 'Send')] [string]$Board = 'nano',
  [Parameter(ParameterSetName = 'Send')] [string[]]$Features = @(),
  [Parameter(Mandatory, ParameterSetName = 'NewKey')] [switch]$NewKey
)
$ErrorActionPreference = 'Stop'
. "$PSScriptRoot/build.ps1"
$root = Split-Path $PSScriptRoot
$target = [regex]::Match((rustc -vV | Out-String), 'host: (\S+)').Groups[1].Value
function Invoke-Update {
  cargo run --quiet --release -p update --target $target --manifest-path "$root/Cargo.toml" -- @args
  if ($LASTEXITCODE) { throw 'update failed' }
}

if ($NewKey) {
  New-Item -ItemType Directory -Force (Split-Path $updateKey) | Out-Null
  Invoke-Update new-key $updateKey
  if ($IsWindows) {
    # The folder's permissions can let other accounts read it.
    icacls $updateKey /inheritance:r /grant:r "${env:USERNAME}:F" | Out-Null
    if ($LASTEXITCODE) { throw "could not make $updateKey private" }
  }
  "the key is $updateKey; keep a copy of it"
  return
}

$image = Join-Path ([System.IO.Path]::GetTempPath()) "$Program-update.bin"
$elf = Build-Program $Board $Program $Features $image
try {
  $env:UPDATE_SIGNING_KEY = Get-Content $updateKey -Raw
  Invoke-Update send $elf $image $Address
} finally {
  Remove-Item Env:UPDATE_SIGNING_KEY -ErrorAction SilentlyContinue
}
