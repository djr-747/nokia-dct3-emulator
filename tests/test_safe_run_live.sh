#!/usr/bin/env bash
# Opt-in integration checks against the host's real user systemd/cgroup v2.
set -Eeuo pipefail

repo_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
wrapper="$repo_dir/tools/safe_run.sh"
tmp_dir=$(mktemp -d "${TMPDIR:-/tmp}/safe-run-live.XXXXXX")
holder=
cleanup() {
    [[ -z $holder ]] || kill "$holder" 2>/dev/null || true
    rm -rf "$tmp_dir"
}
trap cleanup EXIT

if ! systemctl --user show-environment >/dev/null 2>&1 ||
   [[ ! -r /sys/fs/cgroup/cgroup.controllers ]] ||
   [[ " $(</sys/fs/cgroup/cgroup.controllers) " != *" memory "* ]]; then
    printf 'safe_run live tests: SKIP (user systemd or memory cgroup v2 unavailable)\n'
    exit 0
fi

common=(--kind analysis --memory-high 64M --memory-max 96M
        --memory-swap-max 0 --runtime 10s --)

"$wrapper" "${common[@]}" /bin/true >/dev/null
"$wrapper" "${common[@]}" /bin/pwd >"$tmp_dir/pwd.out"
grep -Fx "$repo_dir" "$tmp_dir/pwd.out" >/dev/null

set +e
"$wrapper" "${common[@]}" bash -c 'kill -TERM $BASHPID' >/dev/null 2>&1
signal_status=$?
set -e
[[ $signal_status -ne 0 ]]

start=$SECONDS
set +e
"$wrapper" --kind analysis --memory-high 64M --memory-max 96M \
    --memory-swap-max 0 --runtime 1s -- /bin/sleep 10 >/dev/null 2>&1
timeout_status=$?
set -e
elapsed=$((SECONDS - start))
[[ $timeout_status -ne 0 ]]
((elapsed < 5))

SAFE_RUN_LOCK_FILE="$tmp_dir/aggregate.lock" \
    "$wrapper" "${common[@]}" /bin/sleep 3 >/dev/null 2>&1 &
holder=$!
for _ in {1..100}; do
    if ! flock -n "$tmp_dir/aggregate.lock" true 2>/dev/null; then
        break
    fi
    sleep 0.01
done
! flock -n "$tmp_dir/aggregate.lock" true 2>/dev/null
set +e
SAFE_RUN_LOCK_FILE="$tmp_dir/aggregate.lock" \
    "$wrapper" "${common[@]}" /bin/true >"$tmp_dir/lock.out" 2>&1
lock_status=$?
set -e
wait "$holder"
holder=
[[ $lock_status -ne 0 ]]
grep -F 'another safe_run job already holds' "$tmp_dir/lock.out" >/dev/null

printf 'safe_run live tests: PASS\n'
