#!/usr/bin/env bash
# Focused regression test: `./run <model> <mbus-tool> FW=<image>` must forward
# the explicit firmware override to the MBUS tool launcher (which boots the
# phone GUI itself). The tool scenarios exec the launcher before the binary
# arg scan, so a dropped FW= silently boots the curated pin instead of the
# caller's image (seen: ./run 3610 eeprom FW=<graft> ignored the graft).
set -Eeuo pipefail

repo_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
tmp_dir=$(mktemp -d "${TMPDIR:-/tmp}/run-fw-test.XXXXXX")
trap 'rm -rf "$tmp_dir"' EXIT

# Stub the MBUS tool launcher: record what it receives, launch nothing.
cat >"$tmp_dir/launcher.sh" <<'EOF'
#!/usr/bin/env bash
printf 'MODEL=%s SCEN=%s FW=%s\n' "${1:-}" "${2:-}" "${FW:-<unset>}" >"$RECORD_OUT"
EOF
chmod +x "$tmp_dir/launcher.sh"

# A stand-in firmware image so the FW override passes the existence check.
touch "$tmp_dir/graft.fls"

RECORD_OUT="$tmp_dir/seen.env" MBUS_TOOL_LAUNCHER="$tmp_dir/launcher.sh" \
  "$repo_dir/run" 3610 eeprom "FW=$tmp_dir/graft.fls" >/dev/null 2>&1

grep -F "MODEL=3610 SCEN=eeprom FW=$tmp_dir/graft.fls" "$tmp_dir/seen.env" >/dev/null || {
    printf 'FAIL: tool launcher did not receive FW override\n' >&2
    cat "$tmp_dir/seen.env" >&2
    exit 1
}
printf 'PASS: FW override reaches the MBUS tool launcher\n'

# Inner half: an FW inherited through the environment (exactly what the
# launcher passes to its `./run <model> gui`) must win over the curated pin.
# fw_for would otherwise clobber it before the binary arg scan.
# Record the resolved binary arguments. A zero-byte fixture cannot be booted
# by the emulator, and this launcher test also runs without a firmware tree.
mkdir -p "$tmp_dir"/{build,src,third_party,tools,mk}
cp "$repo_dir/run" "$tmp_dir/run"
cp "$repo_dir/tools/factory_eeprom.py" "$tmp_dir/tools/"
cat >"$tmp_dir/build/dct3_boot_trace" <<'EOF'
#!/usr/bin/env bash
printf 'image=%s\nsettings=%s\n' "$1" "${EEPROM-<unset>}" >"$RECORD_OUT"
printf 'mu4=%s\nnand=%s\n' "${MU4_DIR-<unset>}" "${MU4_STATE-<unset>}" >>"$RECORD_OUT"
EOF
chmod +x "$tmp_dir/build/dct3_boot_trace"
export RECORD_OUT="$tmp_dir/invocation"
unset EEPROM FW VER
FW="$tmp_dir/graft.fls" "$tmp_dir/run" 3610 boot 1000 >"$tmp_dir/boot.log" 2>&1
grep -Fxq "image=$tmp_dir/graft.fls" "$RECORD_OUT"
grep -Fxq "settings=<unset>" "$RECORD_OUT"
grep -F "firmware  $tmp_dir/graft.fls  (override)" "$tmp_dir/boot.log" >/dev/null || {
    printf 'FAIL: inherited FW override lost to the curated pin\n' >&2
    head -12 "$tmp_dir/boot.log" >&2
    exit 1
}
printf 'PASS: inherited FW override wins over the pin\n'

# A complete stock pair should reach the binary. Explicit overrides, even
# an empty EEPROM=, suppress automatic selection of this pair.
cd "$tmp_dir"
stock="firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls"
chip="firmware/3310/NHM-5/nvram/factory-default.bin"
mkdir -p "$(dirname "$stock")" "$(dirname "$chip")"
printf 'test flash' >"$stock"
printf 'test settings' >"$chip"
python3 - "$stock" "$chip" <<'PY'
from pathlib import Path
import hashlib, json, sys
image, settings = (Path(p).read_bytes() for p in sys.argv[1:])
entry = dict(product="NHM-5", version="5.79", storage="flash", bytes=len(settings),
             sha256=hashlib.sha256(settings).hexdigest(), previous_sha256="0" * 64,
             flash_sha256=hashlib.sha256(image).hexdigest())
Path("tools/factory_eeprom.json").write_text(json.dumps({"models": {"3310": entry}}))
PY
./run 3310 boot 1000 >/dev/null
grep -Fxq "settings=$chip" "$RECORD_OUT"
./run 3310 boot 1000 "FW=$tmp_dir/graft.fls" >/dev/null
grep -Fxq "settings=<unset>" "$RECORD_OUT"
./run 3310 boot 1000 VER=5.79 >/dev/null
grep -Fxq "settings=<unset>" "$RECORD_OUT"
./run 3310 boot 1000 EEPROM= >/dev/null
grep -Fxq "settings=" "$RECORD_OUT"
EEPROM="my save.bin" ./run 3310 boot 1000 >/dev/null
grep -Fxq "settings=my save.bin" "$RECORD_OUT"
printf 'wrong' >>"$stock"
rm "$RECORD_OUT"
if ./run 3310 boot 1000 >"$tmp_dir/mismatch.log" 2>&1; then
    echo 'FAIL: a wrong flash/settings pair reached the emulator' >&2
    exit 1
fi
grep -q 'Wrong firmware' "$tmp_dir/mismatch.log"
test ! -e "$RECORD_OUT"
printf 'PASS: verified stock settings, explicit overrides and mismatch rejection\n'

# Headless NPM-5 uses an installed music board with a fresh RAM copy.
# A disconnected board, private save or replay remains a caller choice.
unset MU4_DIR MU4_STATE REPLAY DSP54_COSIM HLE_COLD_BOOT
mu4=firmware/5510/NPM-5/dsp/mu4/R061
mkdir -p "$mu4" firmware/5510/NPM-5/v3.50
touch "$mu4/ResidentBoot.bin" "firmware/5510/NPM-5/v3.50/Nokia 5510 NPM-5 v3.50 A.fls"
boot_music() { ./run 5510 boot EEPROM= 1000 "$@" >/dev/null; }
boot_music
grep -Fxq 'mu4=<unset>' "$RECORD_OUT"
touch "$mu4/FactoryNAND.pages.bin"
boot_music
grep -Fxq "mu4=$mu4" "$RECORD_OUT"
grep -Fxq 'nand=<unset>' "$RECORD_OUT"
boot_music COSIM=1
grep -Fxq "mu4=$mu4" "$RECORD_OUT"
boot_music MU4_DIR=
grep -Fxq 'mu4=' "$RECORD_OUT"
MU4_DIR= boot_music
grep -Fxq 'mu4=' "$RECORD_OUT"
boot_music MU4_DIR="other pair" MU4_STATE="other save"
grep -Fxq 'mu4=other pair' "$RECORD_OUT"
grep -Fxq 'nand=other save' "$RECORD_OUT"
for opt in MU4_STATE=private REPLAY=test HLE_COLD_BOOT=0; do
    boot_music "$opt"
    grep -Fxq 'mu4=<unset>' "$RECORD_OUT"
done
./run 3310 boot EEPROM= 1000 >/dev/null
grep -Fxq 'mu4=<unset>' "$RECORD_OUT"
printf 'PASS: 5510 boot uses an installed music board and respects explicit settings\n'
