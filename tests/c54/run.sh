#!/bin/sh
# Invoked inside the resource guard by check.sh or the build.
set -eu
: "${TMPDIR:?Set TMPDIR to a directory on the build SSD}"
C54_PHONE_ROOT="${1:-}"
out=$(mktemp -d "$TMPDIR/c54-check.XXXXXXXX")
cleanup() {
    rm -f "$out/run.o" "$out/mad2.o" "$out/vc5416.o" "$out/dma.o" "$out/boot.o" "$out/timer.o" "$out/test"
    rmdir "$out"
}
trap cleanup EXIT

compile() {
    "${CC:-cc}" -std=c11 -O0 -Wall -Wextra -Werror -pedantic -Isrc/lib/c54 "$@"
}

run_case() {
    compile "$@" "$out/run.o" -o "$out/test"
    "$out/test"
    printf 'PASS %s\n' "$1"
}

compile tests/c54/dump_decode.c -o "$out/test"
python3 -B tests/c54/test_decode.py "$out/test"
compile -c src/lib/c54/run.c -o "$out/run.o"
for test in tests/c54/test_*.c; do
    run_case "$test"
done

run_case tests/c54/chips/test_timer.c -Isrc
chips=src/dsp/c54x/chips
compile -Isrc -c "$chips/timer_port.c" -o "$out/timer.o"
run_case tests/c54/chips/test_timer_port.c -Isrc "$out/timer.o"
compile -Isrc -c "$chips/baseband/mad2_dsp.c" -o "$out/mad2.o"
compile -Isrc -c "$chips/vc5416/vc5416.c" -o "$out/vc5416.o"
compile -Isrc -c "$chips/vc5416/dma.c" -o "$out/dma.o"
compile -Isrc -c "$chips/vc5416/boot.c" -o "$out/boot.o"
run_case tests/c54/chips/test_boot.c -Isrc "$out/vc5416.o" "$out/dma.o" "$out/boot.o"
run_case tests/c54/chips/test_mad2.c -Isrc "$out/mad2.o" "$out/timer.o"
run_case tests/c54/chips/test_pll.c -Isrc "$out/mad2.o" "$out/timer.o"
run_case tests/c54/chips/test_mad2_timer.c -Isrc "$out/mad2.o" "$out/timer.o"
run_case tests/c54/chips/test_mad2_ports.c -Isrc "$out/mad2.o" "$out/timer.o"
run_case tests/c54/chips/test_mad2_hpi.c -Isrc "$out/mad2.o" "$out/timer.o"
run_case tests/c54/chips/test_vc5416.c -Isrc "$out/vc5416.o" "$out/dma.o"
run_case tests/c54/chips/test_dma.c -Isrc "$out/vc5416.o" "$out/dma.o"
run_case tests/c54/chips/test_together.c -Isrc "$out/mad2.o" "$out/timer.o" "$out/vc5416.o" "$out/dma.o"
run_case tests/c54/chips/test_mad2_quiet.c -Isrc "$out/mad2.o" "$out/timer.o"
compile_phone() {
    "${CC:-cc}" -std=gnu11 -O0 -Wall -Wextra -Werror -Isrc "$@" \
        src/dsp/c54x/dsp54_device.c src/models/sha1.c "$out/mad2.o" "$out/timer.o" \
        "$out/run.o" -o "$out/test"
}

compile_phone tests/c54/phone_state.c src/dsp/c54x/dsp54_device_state.c
"$out/test"
printf 'PASS tests/c54/phone_state.c\n'
if [ -n "$C54_PHONE_ROOT" ]; then
    compile_phone tests/c54/phone_loader.c src/dsp/c54x/dsp54_device_state.c \
        src/dsp/c54x/dsp54_drom_loader.c src/models/dsp_image_catalog.c
    (cd "$C54_PHONE_ROOT" && "$out/test")
fi
