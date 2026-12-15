#!/bin/sh
# From the checkout root, run with TMPDIR on the build SSD.
set -eu
: "${TMPDIR:?Set TMPDIR to a directory on the build SSD}"
# Optional argument is a checkout with the private 5110 and 3310 firmware.
exec tools/safe_run.sh --kind analysis --memory-high 192M --memory-max 320M \
    --memory-swap-max 0 --runtime 45s -- env TMPDIR="$TMPDIR" sh tests/c54/run.sh "$@"
