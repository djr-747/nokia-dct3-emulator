#!/usr/bin/env bash
# Run a command in a bounded, transient systemd user service.
#
# This wrapper deliberately has no uncapped fallback. If the user systemd
# manager or a memory-enabled cgroup v2 hierarchy is unavailable, it refuses
# to run the command.
set -Eeuo pipefail

script_name=${0##*/}

usage() {
    cat >&2 <<'EOF'
Usage: tools/safe_run.sh [options] -- command [argument ...]

Options:
  --kind KIND                 run, build, or analysis (default: run)
  --memory-high SIZE          cgroup MemoryHigh (for example: 4G)
  --memory-max SIZE           cgroup MemoryMax (for example: 6G)
  --memory-swap-max SIZE      cgroup MemorySwapMax (for example: 0)
  --runtime TIME              RuntimeMaxSec (for example: 30m or 2h)
  --dry-run                   print the bounded invocation without running it
  -h, --help                 show this help

The command must follow --. SAFE_RUN_* environment variables provide the
corresponding defaults; SYSTEMD_RUN, SYSTEMD_CTL, PGREP, FLOCK, CGROUP_ROOT,
and SAFE_RUN_LOCK_FILE are overridable seams for tests and constrained
environments.
EOF
}

die() {
    printf '%s: error: %s\n' "$script_name" "$*" >&2
    exit 2
}

is_executable() {
    local candidate=$1
    if [[ $candidate == */* ]]; then
        [[ -x $candidate ]]
    else
        command -v "$candidate" >/dev/null 2>&1
    fi
}

valid_memory() {
    [[ $1 =~ ^(0|[1-9][0-9]*)(B|K|M|G|T|P|KiB|MiB|GiB|TiB|PiB)?$ ]]
}

valid_runtime() {
    [[ $1 =~ ^[1-9][0-9]*(ms|us|s|min|m|h|d|w)?$ ]]
}

kind=${SAFE_RUN_KIND:-run}
memory_high=${SAFE_RUN_MEMORY_HIGH-}
memory_max=${SAFE_RUN_MEMORY_MAX-}
memory_swap_max=${SAFE_RUN_MEMORY_SWAP_MAX-}
runtime=${SAFE_RUN_RUNTIME_MAX_SEC-${SAFE_RUN_RUNTIME-}}
dry_run=0

while (($#)); do
    case $1 in
        --)
            shift
            break
            ;;
        --kind)
            (($# >= 2)) || die "--kind requires a value"
            kind=$2
            shift 2
            ;;
        --kind=*)
            kind=${1#*=}
            shift
            ;;
        --memory-high)
            (($# >= 2)) || die "--memory-high requires a value"
            memory_high=$2
            shift 2
            ;;
        --memory-high=*)
            memory_high=${1#*=}
            shift
            ;;
        --memory-max)
            (($# >= 2)) || die "--memory-max requires a value"
            memory_max=$2
            shift 2
            ;;
        --memory-max=*)
            memory_max=${1#*=}
            shift
            ;;
        --memory-swap-max)
            (($# >= 2)) || die "--memory-swap-max requires a value"
            memory_swap_max=$2
            shift 2
            ;;
        --memory-swap-max=*)
            memory_swap_max=${1#*=}
            shift
            ;;
        --runtime)
            (($# >= 2)) || die "--runtime requires a value"
            runtime=$2
            shift 2
            ;;
        --runtime=*)
            runtime=${1#*=}
            shift
            ;;
        --dry-run)
            dry_run=1
            shift
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        run|build|analysis)
            # Convenient shorthand: safe_run.sh build -- make ...
            if (($# == 1)) || [[ ${2-} != -- ]]; then
                die "options must precede -- command"
            fi
            kind=$1
            shift
            ;;
        *)
            die "unknown option '$1' (put the command after --)"
            ;;
    esac
done

(($# > 0)) || die "no command supplied (use -- command [argument ...])"

# Conservative profiles for a 10 GiB host.  They deliberately leave several
# GiB outside the job cgroup for the desktop, Codex, and the kernel.  Callers
# may raise a limit explicitly for a measured workload, but uncapped execution
# is never the default.
case $kind in
    run)
        : "${memory_high:=1536M}"
        : "${memory_max:=2G}"
        : "${memory_swap_max:=256M}"
        : "${runtime:=30m}"
        ;;
    build)
        : "${memory_high:=3G}"
        : "${memory_max:=4G}"
        : "${memory_swap_max:=512M}"
        : "${runtime:=2h}"
        ;;
    analysis)
        : "${memory_high:=1G}"
        : "${memory_max:=2G}"
        : "${memory_swap_max:=256M}"
        : "${runtime:=1h}"
        ;;
    *) die "invalid kind '$kind' (expected run, build, or analysis)" ;;
esac
valid_memory "$memory_high" || die "invalid memory high value '$memory_high'"
valid_memory "$memory_max" || die "invalid memory max value '$memory_max'"
valid_memory "$memory_swap_max" || die "invalid memory swap max value '$memory_swap_max'"
valid_runtime "$runtime" || die "invalid runtime value '$runtime'"

command_label=${1##*/}
[[ -n $command_label ]] || command_label=command
command_label=${command_label//[^A-Za-z0-9_.-]/_}
command_label=${command_label:0:40}
stamp=$(date -u +%Y%m%d%H%M%S%N 2>/dev/null || printf '%s' "$$")
unit="dct3-safe-${kind}-${command_label}-${stamp}-${BASHPID}-${RANDOM}"
unit=${unit//[^A-Za-z0-9_.-]/_}
unit=${unit:0:220}

systemd_run=${SYSTEMD_RUN:-systemd-run}
systemd_ctl=${SYSTEMD_CTL:-systemctl}
pgrep_cmd=${PGREP:-pgrep}
flock_cmd=${FLOCK:-flock}
cgroup_root=${CGROUP_ROOT:-/sys/fs/cgroup}
lock_file=${SAFE_RUN_LOCK_FILE:-${XDG_RUNTIME_DIR:-/tmp}/dct3-safe-run-${UID}.lock}
working_dir=$(pwd -P) || die "cannot resolve current working directory"
[[ -d $working_dir ]] || die "current working directory is unavailable"

print_invocation() {
    local arg
    printf 'safe_run: kind=%s unit=%s\n' "$kind" "$unit"
    printf 'safe_run: MemoryHigh=%s MemoryMax=%s MemorySwapMax=%s RuntimeMaxSec=%s\n' \
        "$memory_high" "$memory_max" "$memory_swap_max" "$runtime"
    printf 'safe_run: command='
    for arg in "$@"; do
        printf '%q ' "$arg"
    done
    printf '\n'
}

if ((dry_run)); then
    print_invocation "$@"
    printf 'safe_run: dry-run; command was not started\n'
    exit 0
fi

is_executable "$systemd_run" || die "systemd-run is unavailable; refusing uncapped execution"
[[ -r $cgroup_root/cgroup.controllers ]] || \
    die "memory cgroup v2 is unavailable at $cgroup_root; refusing uncapped execution"
controllers=$(<"$cgroup_root/cgroup.controllers")
[[ " $controllers " == *" memory "* ]] || \
    die "memory controller is unavailable in cgroup v2; refusing uncapped execution"

is_executable "$pgrep_cmd" || die "pgrep is unavailable; refusing to skip process-conflict checks"
is_executable "$flock_cmd" || die "flock is unavailable; refusing concurrent uncapped aggregate use"

# Individual cgroup limits do not protect the host from several concurrent
# jobs whose limits add up. Hold one host-user lock until systemd-run returns.
exec {lock_fd}>"$lock_file" || die "cannot open aggregate-run lock '$lock_file'"
"$flock_cmd" -n "$lock_fd" || die "another safe_run job already holds '$lock_file'"

parent_pid() {
    local pid=$1 stat rest
    [[ -r /proc/$pid/stat ]] || return 1
    stat=$(<"/proc/$pid/stat")
    rest=${stat##*) }
    set -- $rest
    [[ ${2-} =~ ^[0-9]+$ ]] || return 1
    printf '%s' "$2"
}

is_ancestor() {
    local candidate=$1 probe=$$
    while [[ $probe =~ ^[0-9]+$ ]] && ((probe > 1)); do
        [[ $probe == "$candidate" ]] && return 0
        probe=$(parent_pid "$probe") || return 1
    done
    return 1
}

check_process_conflicts() {
    local process pid matches rc
    for process in make dct3_boot_trace; do
        set +e
        matches=$("$pgrep_cmd" -x "$process" 2>/dev/null)
        rc=$?
        set -e
        ((rc <= 1)) || die "could not inspect exact '$process' processes (pgrep status $rc)"
        [[ -z ${matches//[[:space:]]/} ]] && continue
        while read -r pid; do
            [[ -z $pid ]] && continue
            [[ $pid =~ ^[0-9]+$ ]] || die "pgrep returned a non-PID for '$process': $pid"
            # A Make target may intentionally invoke this wrapper for any kind.
            # Ignore only that exact ancestor; unrelated processes remain a
            # conflict.
            if [[ $process == make ]] && is_ancestor "$pid"; then
                continue
            fi
            die "conflicting '$process' process is already running (pid $pid)"
        done <<< "$matches"
    done
}

check_process_conflicts
print_invocation "$@" >&2

set +e
"$systemd_run" \
    --user \
    --wait \
    --pipe \
    --unit="$unit" \
    --working-directory="$working_dir" \
    --property="MemoryHigh=$memory_high" \
    --property="MemoryMax=$memory_max" \
    --property="MemorySwapMax=$memory_swap_max" \
    --property=MemoryAccounting=yes \
    --property=Type=oneshot \
    --property=OOMPolicy=kill \
    --property=KillMode=control-group \
    --property=LimitCORE=0 \
    --property="TimeoutStartSec=$runtime" \
    --property="RuntimeMaxSec=$runtime" \
    -- "$@"
status=$?
set -e

# Keep this best-effort: the command's status is authoritative, and reporting
# must not turn a completed run into a different result if the user manager is
# already gone or an older systemd lacks MemoryPeak.
unit_result=
main_code=
main_status=
if is_executable "$systemd_ctl"; then
    details=$("$systemd_ctl" --user show "$unit" \
        -p Result -p ExecMainCode -p ExecMainStatus -p MemoryPeak 2>/dev/null || true)
    if [[ -n $details ]]; then
        while IFS='=' read -r key value; do
            case $key in
                Result) unit_result=$value ;;
                ExecMainCode) main_code=$value ;;
                ExecMainStatus) main_status=$value ;;
                MemoryPeak) memory_peak=$value ;;
            esac
        done <<< "$details"

        # Type=oneshot makes signal death fail the service.  If execution
        # details are still retained, restore conventional shell signal status;
        # otherwise systemd-run's nonzero status remains authoritative.
        if [[ $main_code == killed || $main_code == dumped ||
              $main_code == 2 || $main_code == 3 ]]; then
            if [[ $main_status =~ ^[1-9][0-9]*$ ]] && ((main_status < 128)); then
                status=$((128 + main_status))
            elif ((status == 0)); then
                status=1
            fi
        elif [[ -n $unit_result && $unit_result != success && $status == 0 ]]; then
            status=1
        fi

        printf 'safe_run: unit=%s exit_status=%s result=%s code=%s main_status=%s memory_peak=%s\n' \
            "$unit" "$status" "${unit_result:-unknown}" "${main_code:-unknown}" \
            "${main_status:-unknown}" "${memory_peak:-unknown}" >&2
    else
        printf 'safe_run: unit=%s exit_status=%s (unit details unavailable)\n' "$unit" "$status" >&2
    fi
else
    printf 'safe_run: unit=%s exit_status=%s (systemctl unavailable)\n' "$unit" "$status" >&2
fi

exit "$status"
