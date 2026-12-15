#!/usr/bin/env bash
set -Eeuo pipefail

repo_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
wrapper="$repo_dir/tools/safe_run.sh"
tmp_dir=$(mktemp -d "${TMPDIR:-/tmp}/safe-run-test.XXXXXX")
trap 'rm -rf "$tmp_dir"' EXIT

# The outer build may already own the real per-user lock. Isolate the
# mock services, including their contention test, inside this fixture.
export SAFE_RUN_LOCK_FILE="$tmp_dir/mock.lock"

assert_contains() {
    local needle=$1 file=$2
    grep -F -- "$needle" "$file" >/dev/null || {
        printf 'not found: %s\n' "$needle" >&2
        cat "$file" >&2
        exit 1
    }
}

cat >"$tmp_dir/systemd-run" <<'EOF'
#!/usr/bin/env bash
printf '%s\n' "$@" >"$FAKE_SYSTEMD_ARGS"
exit "${FAKE_SYSTEMD_STATUS:-0}"
EOF
cat >"$tmp_dir/systemctl" <<'EOF'
#!/usr/bin/env bash
if [[ ${FAKE_SYSTEMD_SIGNAL:-0} == 1 ]]; then
    printf 'Result=success\nExecMainCode=2\nExecMainStatus=15\nMemoryPeak=123456\n'
else
    printf 'Result=success\nExecMainCode=exited\nExecMainStatus=0\nMemoryPeak=123456\n'
fi
EOF
cat >"$tmp_dir/pgrep" <<'EOF'
#!/usr/bin/env bash
if [[ ${FAKE_PGREP_CONFLICT:-0} == 1 || ${FAKE_PGREP_CONFLICT:-} == "${2-}" ]]; then
    printf '%s\n' "${FAKE_PGREP_PID:-999999}"
fi
exit 0
EOF
chmod +x "$tmp_dir/systemd-run" "$tmp_dir/systemctl" "$tmp_dir/pgrep"
printf 'memory cpu\n' >"$tmp_dir/cgroup.controllers"

dry_output=$(
    "$wrapper" --dry-run --kind analysis --memory-high 1G --runtime 5m -- \
        /bin/echo 'argument with spaces' 2>&1
)
[[ $dry_output == *'MemoryHigh=1G'* ]]
[[ $dry_output == *"argument\ with\ spaces"* ]]

set +e
FAKE_SYSTEMD_ARGS="$tmp_dir/args" \
FAKE_SYSTEMD_STATUS=7 \
SYSTEMD_RUN="$tmp_dir/systemd-run" \
SYSTEMD_CTL="$tmp_dir/systemctl" \
PGREP="$tmp_dir/pgrep" \
CGROUP_ROOT="$tmp_dir" \
    "$wrapper" --kind run --runtime 10s -- /bin/true >"$tmp_dir/run.out" 2>&1
run_status=$?
set -e
[[ $run_status -eq 7 ]]
assert_contains '--property=MemoryHigh=1536M' "$tmp_dir/args"
assert_contains "--working-directory=$repo_dir" "$tmp_dir/args"
assert_contains '--property=MemoryMax=2G' "$tmp_dir/args"
assert_contains '--property=MemorySwapMax=256M' "$tmp_dir/args"
assert_contains '--property=Type=oneshot' "$tmp_dir/args"
assert_contains '--property=OOMPolicy=kill' "$tmp_dir/args"
assert_contains '--property=KillMode=control-group' "$tmp_dir/args"
assert_contains '--property=LimitCORE=0' "$tmp_dir/args"
assert_contains '--property=TimeoutStartSec=10s' "$tmp_dir/args"
assert_contains '--property=RuntimeMaxSec=10s' "$tmp_dir/args"
assert_contains 'memory_peak=123456' "$tmp_dir/run.out"

# systemd regards SIGTERM as clean for ordinary services; the wrapper must not
# turn that into a successful command status.
set +e
FAKE_SYSTEMD_ARGS="$tmp_dir/signal-args" \
FAKE_SYSTEMD_STATUS=0 \
FAKE_SYSTEMD_SIGNAL=1 \
SYSTEMD_RUN="$tmp_dir/systemd-run" \
SYSTEMD_CTL="$tmp_dir/systemctl" \
PGREP="$tmp_dir/pgrep" \
CGROUP_ROOT="$tmp_dir" \
SAFE_RUN_LOCK_FILE="$tmp_dir/signal.lock" \
    "$wrapper" --kind run -- /bin/true >"$tmp_dir/signal.out" 2>&1
signal_status=$?
set -e
[[ $signal_status -eq 143 ]]
assert_contains 'exit_status=143' "$tmp_dir/signal.out"

set +e
SYSTEMD_RUN="$tmp_dir/systemd-run" \
PGREP="$tmp_dir/pgrep" \
CGROUP_ROOT="$tmp_dir/missing" \
    "$wrapper" -- /bin/true >"$tmp_dir/fail.out" 2>&1
missing_status=$?
set -e
[[ $missing_status -ne 0 ]]
assert_contains 'refusing uncapped execution' "$tmp_dir/fail.out"

set +e
FAKE_PGREP_CONFLICT=1 \
SYSTEMD_RUN="$tmp_dir/systemd-run" \
PGREP="$tmp_dir/pgrep" \
CGROUP_ROOT="$tmp_dir" \
    "$wrapper" --kind run -- /bin/true >"$tmp_dir/conflict.out" 2>&1
conflict_status=$?
set -e
[[ $conflict_status -ne 0 ]]
assert_contains "conflicting 'make' process" "$tmp_dir/conflict.out"

# An unrelated PID still conflicts with build; only an actual ancestor may be
# exempted by the wrapper's /proc walk.
set +e
FAKE_PGREP_CONFLICT=1 \
SYSTEMD_RUN="$tmp_dir/systemd-run" \
PGREP="$tmp_dir/pgrep" \
CGROUP_ROOT="$tmp_dir" \
    "$wrapper" --kind build -- /bin/true >"$tmp_dir/build-conflict.out" 2>&1
build_conflict_status=$?
set -e
[[ $build_conflict_status -ne 0 ]]
assert_contains "conflicting 'make' process" "$tmp_dir/build-conflict.out"

FAKE_PGREP_CONFLICT=make \
FAKE_PGREP_PID=$$ \
FAKE_SYSTEMD_ARGS="$tmp_dir/build-self-args" \
SYSTEMD_RUN="$tmp_dir/systemd-run" \
SYSTEMD_CTL="$tmp_dir/systemctl" \
PGREP="$tmp_dir/pgrep" \
CGROUP_ROOT="$tmp_dir" \
    "$wrapper" --kind build -- /bin/true >"$tmp_dir/build-self.out" 2>&1
assert_contains '--property=MemoryHigh=3G' "$tmp_dir/build-self-args"

FAKE_PGREP_CONFLICT=make \
FAKE_PGREP_PID=$$ \
FAKE_SYSTEMD_ARGS="$tmp_dir/analysis-self-args" \
SYSTEMD_RUN="$tmp_dir/systemd-run" \
SYSTEMD_CTL="$tmp_dir/systemctl" \
PGREP="$tmp_dir/pgrep" \
CGROUP_ROOT="$tmp_dir" \
    "$wrapper" --kind analysis -- /bin/true >"$tmp_dir/analysis-self.out" 2>&1
assert_contains '--property=MemoryHigh=1G' "$tmp_dir/analysis-self-args"

set +e
FAKE_PGREP_CONFLICT=dct3_boot_trace \
SYSTEMD_RUN="$tmp_dir/systemd-run" \
PGREP="$tmp_dir/pgrep" \
CGROUP_ROOT="$tmp_dir" \
    "$wrapper" --kind analysis -- /bin/true >"$tmp_dir/dct3-conflict.out" 2>&1
dct3_conflict_status=$?
set -e
[[ $dct3_conflict_status -ne 0 ]]
assert_contains "conflicting 'dct3_boot_trace' process" "$tmp_dir/dct3-conflict.out"

# Per-job caps are not an aggregate host cap.  A held per-user lock must reject
# a second otherwise-valid invocation before it reaches systemd-run.
(
    exec 9>"$tmp_dir/held.lock"
    flock 9
    : >"$tmp_dir/lock-ready"
    sleep 10
) &
lock_holder=$!
for _ in {1..100}; do
    [[ -e $tmp_dir/lock-ready ]] && break
    sleep 0.01
done
[[ -e $tmp_dir/lock-ready ]]
set +e
SYSTEMD_RUN="$tmp_dir/systemd-run" \
SYSTEMD_CTL="$tmp_dir/systemctl" \
PGREP="$tmp_dir/pgrep" \
CGROUP_ROOT="$tmp_dir" \
SAFE_RUN_LOCK_FILE="$tmp_dir/held.lock" \
    "$wrapper" --kind analysis -- /bin/true >"$tmp_dir/lock-conflict.out" 2>&1
lock_status=$?
set -e
kill "$lock_holder" 2>/dev/null || true
wait "$lock_holder" 2>/dev/null || true
[[ $lock_status -ne 0 ]]
assert_contains 'another safe_run job already holds' "$tmp_dir/lock-conflict.out"

printf 'safe_run tests: PASS\n'
