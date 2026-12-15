#!/usr/bin/env bash
# Bounded capture for emulator runs: refuses to fill the disk.
#
# Usage: tools/cap.sh [-m MAX_MB] LOGFILE -- command [args...]
#
# Runs the command with stdout+stderr to LOGFILE under `ulimit -f`, so the
# log cannot exceed MAX_MB (default 500) or an inherited file-size limit.
# Past the cap the command dies
# with SIGXFSZ instead of wedging the filesystem (three
# unfiltered MDILOG captures wrote 16 GB and took / to 100%, killing the
# run being observed and wedging unrelated writes).
#
# Prefer live filtering for chatty subsystems (MDILOG=2, RF traces):
#   tools/cap.sh run.log -- ./build/dct3_boot_trace ... 2>&1 | grep -E '...'
# does NOT bound the pipe — filter first, capture second:
#   ./build/dct3_boot_trace ... 2>&1 | grep -E '...' | tools/cap.sh run.log -- cat
set -Eeuo pipefail

max_mb=500
if [ "${1:-}" = "-m" ]; then max_mb="${2:?cap.sh: -m needs a size}"; shift 2; fi
log="${1:?cap.sh: usage: tools/cap.sh [-m MAX_MB] LOGFILE -- command [args...]}"; shift
[ "${1:-}" = "--" ] && shift
[ "$#" -gt 0 ] || { echo "cap.sh: no command given" >&2; exit 2; }
case "$max_mb" in ''|*[!0-9]*|0*) echo "cap.sh: -m needs a positive integer (MB)" >&2; exit 2;; esac
# Bash uses KiB for -f, or 512-byte blocks in POSIX mode.
blocks_per_mb=1024
if shopt -oq posix; then blocks_per_mb=2048; fi
limit=$((max_mb * blocks_per_mb))
for inherited in "$(ulimit -Sf)" "$(ulimit -Hf)"; do
    if [[ "$inherited" != unlimited ]] && (( inherited < limit )); then
        limit=$inherited
    fi
done
ulimit -f "$limit"
exec "$@" > "$log" 2>&1
