# Profile-guided builds for the native GUI

The regular SDL build runs without training. On Linux, Clang can also
collect execution counts while the emulator runs real handset workloads.
A second build uses those counts to optimize the interpreter and the
code that handles audio, radio events and the network connection.

## What you need

- The [native build dependencies](README.md#build-the-sdl-app), Clang,
  a matching `llvm-profdata`, LLD, GDB and a Linux systemd user session
  with cgroup v2 memory limits. The qualification path uses Linux. The
  example below uses the versioned Clang 21 toolchain.
- Your own stock 3310 NHM-5 v5.79 and 5110 NSE-1 v5.30 firmware in the
  [standard folders](README.md#firmware-and-dsp-images). Supply both
  ROM4 and ROM6 program and data image pairs. Training exercises C54x
  co-simulation.
- A local build of the [standalone relay](https://github.com/djr-747/nokia-dct3-relay)
  and its storage worker. The driver runs its own local relay and peer.
  It needs no public account or invitation. Allow several hours and
  keep the host idle during measurements.

## Train, measure and install

Run this from the project root. Set the relay paths for your installation.
Only run one build or emulator at a time. This make target launches
`tools/safe_run.sh` itself.

```sh
mkdir -p build/tmp
export TMPDIR="$PWD/build/tmp"
export DCT3_PGO_RELAY_BIN=/path/to/relay/build/dct3_link_relayd
export DCT3_PGO_RELAY_WORKER=/path/to/relay/tools/gsm_link_storage_worker.py
make pgo-gui-promote GUI_CC=/usr/bin/clang-21 PGO_PROMOTE_ARGS="--retrain --no-export"
python3 tools/perf/gui_binary.py select
./run 3310 gui-pgo cosim=1
```

The training driver builds a separate instrumented GUI. It records ordinary
and file-fed 3310 calls, a 5110 replay with calls and texts, and outgoing
and incoming 3310 relay calls. It merges the profiles and builds the
optimized GUI. The tests compare audio transcripts and PCM, check boot
and call state, and measure the same active call interval in emulated
and elapsed wall time. A realtime factor of 1.00× means that a second
on the phone took one second on the host. Paced runs check whether the
GUI keeps normal time. Unpaced runs measure available headroom.

Before running `gui-pgo`, check that the selector prints
`build/pgo/gui/lean/dct3_boot_trace_gui_pgo_use`. If it prints
`build/dct3_boot_trace_gui`, the optimized build lacks a matching
qualification. The ordinary `gui` scenario always runs the standard build.

## Separate training and qualification

To inspect an intermediate build, use the same command with
`PGO_PROMOTE_ARGS="--retrain --train-only"`. Note the directory printed
after `Qualification evidence`. To finish, run the target with the same
compiler, source and relay settings and
`PGO_PROMOTE_ARGS="--qualify-built /absolute/path/to/evidence --no-export"`.
Keep the evidence directory intact until the second command finishes.

The low-level targets `make gui-pgo-gen` and `make gui-pgo` build
instrumented and profile-use executables. An explicit
`./run 3310 gui-pgo cosim=1` requests the local profile-use build, even
when its qualification is missing or stale.

## Reproducing a result

Keep the compiler version, optimization flags, profile data and measured
executable hash together. The Linux x86-64 default uses `-march=native`.
The selector checks source files, build rules, qualification tools and
native crypto dependencies. The relay and speech fixtures are also
part of the measurements. Regenerate counts for this checkout and
machine. The source release contains no prequalified private profiles.

Throughput varies with the host, handset and workload. The automated
measurements cover local loopback networking. They cannot establish
call behavior over a particular Internet connection.
