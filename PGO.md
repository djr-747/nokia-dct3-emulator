# Native profile-guided builds

PGO counts describe this emulator's compiled code, not handset firmware. They
are compiler-, source- and build-specific. Never reuse the development repo's
archive after exporting a different source tree. No private candidate or
performance waiver is supplied as a qualified public profile.

The automated workload/qualification driver currently targets GNU/Linux with
GCC, GDB and SDL2. Its macOS qualification path is not validated. Native Clang
generate/use targets exist, but a compiler-plumbing smoke test is not proof of
call performance or correct audio.

## Compile and exercise a local candidate

Install normal build dependencies and your own firmware/DSP inputs first.
Run one build/emulator at a time. On the Linux development workflow, use the
bounded wrapper for builds and captures. A basic local profile can be generated
with the following targets; exercise representative calls before rebuilding
with the counts:

```sh
tools/safe_run.sh --kind build -- make -j2 THREADED_PGO=1 pgo-gui-gen
tools/safe_run.sh --kind run -- tools/cap.sh /tmp/my-pgo-training.log -- \
  env -i HOME="$HOME" PATH="$PATH" LANG=C.UTF-8 \
  DISPLAY="${DISPLAY-}" WAYLAND_DISPLAY="${WAYLAND_DISPLAY-}" XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR-}" \
  DSP54_COSIM=1 DSP54_EXEC=threaded DSP54_THREAD_SCHED=parallel \
  DSP54_THREAD_WINDOW=64 DSP54_JIT=0 GUI=1 \
  build/pgo/gui/lean/dct3_boot_trace_gui_pgo_gen \
  'firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls' 400000000
tools/safe_run.sh --kind build -- make -j1 THREADED_PGO=1 pgo-gui-use pgo-gui-check
```

Set runtime variables inside the bounded command; a systemd user manager can carry its own
environment. A local candidate can be chosen explicitly with `gui-pgo`. That
does not mark it qualified or make it the automatic default. Ordinary `gui`
selects an optimized executable only with a matching validation manifest.

## Complete training and qualification

This workflow requires a build of the standalone relay server, which is
pending a separate release. Install GDB and the GCC-matching
`gcov-tool`/`gcov-dump` tools. The helper consumes the documented 3310/ROM6 and
5110/ROM4 firmware inputs, deterministic PCM/probes, key replays, native local
calls and real networked MO/MT calls. Keep both user-supplied firmware sets at
the paths documented by `run`.

```sh
tools/safe_run.sh --kind build --runtime 90m -- \
  env -i HOME="$HOME" PATH="$PATH" LANG=C.UTF-8 \
  DCT3_PGO_RELAY_BIN=/path/to/relay/build/dct3_link_relayd \
  DCT3_PGO_RELAY_WORKER=/path/to/relay/tools/gsm_link_storage_worker.py \
  python3 tools/perf/train_threaded_gui.py --retrain
```

The relay binary and its own storage worker are required. The driver builds
only client tools in the emulator checkout, records relay/runtime hashes and
accounts for the relay and peer's same-host CPU use. Network calls must use
the production worker and BTS-observed progression; they cannot be skipped to
obtain a pass. The threaded DSP schedule remains parallel with window 64.

Training, compilation and performance qualification are different results.
Use `--retrain --train-only` to retain the completed five-workload candidate
and its count/source hashes for a separate qualification run. This option
never installs the binary or exports counts as qualified. Follow with
`--qualify-built EVIDENCE_DIR` after reviewing the candidate. Explicit
accepted-speed qualification is executable-specific and does not imply
realtime; the default policy remains strict.

Without explicit executable-specific speed acceptance, failure to meet the
absolute/relative performance bars leaves the candidate unpublished. The helper
does not infer approval for a slower build. Shared
counts require a matching compiler, source inventory and build settings.
An explicit local build from producer-qualified shared counts retains that
producer's evidence; it is not a local realtime measurement.

The selector binds native dependencies too: Linux development SDK builds keep
their SDK link; system-library builds bind their OpenSSL headers and shared
library. Changing either dependency, qualification tools, source or executable
invalidates automatic selection. System-library builds need no private SDK.

The [release host dependency recipe](docs/native-release-build.md) records the
matching Ubuntu development-package extraction, system runtime and serial-LTO
settings used for the current Linux build. Reproduce those flags and dependency
hashes before attempting to consume counts produced in that environment.

## Linux release measurements

Training covered ordinary and file-fed ROM6 calls, a ROM4 four-leg replay,
and outgoing and incoming ROM6 calls through the standalone relay. The
test host was an x86-64 Linux system with
an Intel Core i7-1255U and GCC 15.2.0. The profile-use build verified 361
count files. The SHA-256 of the measured executable was
`8d89285fc19eefe93bc4b0153cc65c8ebdbdecba7ccb305c9d67cd5598668d8d`.

The table reports emulated time divided by wall-clock time, measured over
the same guest cycle interval for each build. The active call comparisons
matched the complete speech records and, for file-fed audio, the PCM record.

| Local workload | Matched guest seconds | Normal | PGO | PGO repeat |
| --- | ---: | ---: | ---: | ---: |
| Registered idle | 36.80 | 1.472× | 2.174× | |
| Ordinary call | 57.50 | 0.743× | 1.060× | 1.046× |
| File-fed call | 46.65 | 0.740× | 1.039× | 1.046× |

With the GUI clock paced, PGO measured 1.000× while idle and 1.003× during
the file-fed call. The paced call reproduced the unpaced media record.

The latest network measurements used the standalone relay built against the
system OpenSSL runtime and a scripted remote peer on the same host. The
active intervals came from BTS protocol events. Both directions exchanged
speech and recorded zero resets. The measured relay executable SHA-256 was
`605b03c5d7413253a3f14179c4fcf1cd21e3debeba516186a19470bf1b57a87a`.

| Network call | Active guest seconds | PGO | Decoded frames |
| --- | ---: | ---: | ---: |
| Handset originated | 32.07 | 0.916× | 1,582 |
| Handset terminated | 32.53 | 0.930× | 1,627 |

The strict outgoing run measured 0.919× over 32.18 active guest seconds
and missed the 1.0× qualification target. With that earlier relay binary,
the diagnostic runs measured 0.934× outgoing and 0.950× incoming. The
immediate-answer test failed to establish the handset leg on its first
attempt. Its retry connected, and it also passed with the freshly built
relay, decoding 1,909 frames at 0.960× over 38.42 active guest seconds.
The subsequent qualification run with the same relay again stalled
after CONNECT while waiting for handset acknowledgement.
The measured below-realtime throughput is explicitly accepted for the
emulator executable identified above. Functional checks still apply, and
the default realtime requirement applies to other executables.
