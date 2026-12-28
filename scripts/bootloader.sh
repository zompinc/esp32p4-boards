#!/bin/sh
# Build ESP-IDF's second-stage bootloader with rollback, and the partition
# table with two program slots, in Espressif's container: bootloader.bin
# (for 0x2000) and partition-table.bin (for 0x8000) in the folder named, or
# in target/bootloader. The container is release-v5.5 of 2026-12: the chip's
# revision 3.2 needs v5.5.7 or later.
#
#   sh scripts/bootloader.sh [folder]
set -eu
root=$(cd "$(dirname "$0")/.." && pwd)
out=${1:-$root/target/bootloader}
mkdir -p "$out"
out=$(cd "$out" && pwd)
run=$(command -v podman || command -v docker)
# Git Bash would turn the container's paths into Windows ones.
export MSYS_NO_PATHCONV=1
native() { cygpath -w "$1" 2>/dev/null || echo "$1"; }
"$run" run --rm -v "$(native "$root/firmware"):/src:ro" -v "$(native "$out"):/out" \
  docker.io/espressif/idf@sha256:c92e9ccd87782e36c7bdeb8ad7dfb8bf88ce65405a6a2db405da6486ad550c76 sh -c '
    set -e
    cp -r "$IDF_PATH/examples/get-started/hello_world" /tmp/project
    cd /tmp/project
    cp /src/partitions.csv .
    cp /src/bootloader/sdkconfig.defaults .
    rm -f sdkconfig sdkconfig.ci*
    idf.py set-target esp32p4 >/tmp/log 2>&1 || { tail -30 /tmp/log; exit 1; }
    idf.py bootloader partition-table >/tmp/log 2>&1 || { tail -30 /tmp/log; exit 1; }
    grep -E "ROLLBACK_ENABLE|FLASHSIZE=" sdkconfig
    cp build/bootloader/bootloader.bin build/partition_table/partition-table.bin /out/'
ls -l "$out"
