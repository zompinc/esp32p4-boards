# Dot-sourced by run.ps1 and update.ps1: how both build a program.

# Where the key that signs updates is; its public half has .pub added.
$updateKey = if ($env:UPDATE_KEY_FILE) { $env:UPDATE_KEY_FILE } else { Join-Path $HOME '.config/esp32p4-boards/update-key' }

# Build a program with the updates' public key, if there is one, make an
# application image of it, and return its ELF's path.
function Build-Program([string]$Board, [string]$Program, [string[]]$Features, [string]$Image) {
  $root = Split-Path $PSScriptRoot
  if (Test-Path "$updateKey.pub") {
    $env:UPDATE_PUBLIC_KEY = (Get-Content "$updateKey.pub" -Raw).Trim()
  }
  cargo build --release -p esp32p4-boards-firmware --features ((@($Board) + $Features) -join ',') --bin $Program --manifest-path "$root/Cargo.toml" | Out-Host
  if ($LASTEXITCODE) { throw 'build failed' }
  $elf = "$root/target/riscv32imafc-unknown-none-elf/release/$Program"
  # Both boards have 16 MB of flash.
  espflash save-image --chip esp32p4 --flash-size 16mb $elf $Image | Out-Host
  if ($LASTEXITCODE) { throw 'save-image failed' }
  $elf
}
