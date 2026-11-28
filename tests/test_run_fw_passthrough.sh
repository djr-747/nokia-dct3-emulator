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
FW="$tmp_dir/graft.fls" "$repo_dir/run" 3610 boot 1000 >"$tmp_dir/boot.log" 2>&1
grep -F "firmware  $tmp_dir/graft.fls  (override)" "$tmp_dir/boot.log" >/dev/null || {
    printf 'FAIL: inherited FW override lost to the curated pin\n' >&2
    head -12 "$tmp_dir/boot.log" >&2
    exit 1
}
printf 'PASS: inherited FW override wins over the pin\n'
