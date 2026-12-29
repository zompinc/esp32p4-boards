# Build a program, sign it, and send it to a board on the network, which
# installs it and restarts into it. Then keep it, once it works.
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
# Built first, so the key is in nothing a dependency's build script is given.
cargo build --quiet --release -p update --target $target --manifest-path "$root/Cargo.toml"
if ($LASTEXITCODE) { throw 'the update tool did not build' }
function Invoke-Update {
  & "$root/target/$target/release/update$($IsWindows ? '.exe' : '')" @args
  if ($LASTEXITCODE) { throw 'update failed' }
}

if ($NewKey) {
  if (Test-Path $updateKey) { throw "$updateKey is there already" }
  New-Item -ItemType Directory -Force (Split-Path $updateKey) | Out-Null
  if ($IsWindows) {
    # The folder's permissions can let other accounts read it: private first,
    # and then the key.
    New-Item -ItemType File $updateKey | Out-Null
    icacls $updateKey /inheritance:r /grant:r "${env:USERNAME}:F" | Out-Null
    if ($LASTEXITCODE) { throw "could not make $updateKey private" }
  }
  Invoke-Update new-key $updateKey
  "the key is $updateKey; keep a copy of it"
  return
}

if (-not (Test-Path "$updateKey.pub")) {
  throw "no $updateKey.pub to build into the program: it could not be updated again"
}
# Not in the shared temporary folder, where another account could swap it.
$image = "$root/target/$Program-update.bin"
$elf = Build-Program $Board $Program $Features $image
Invoke-Update send $updateKey $elf $image $Address
