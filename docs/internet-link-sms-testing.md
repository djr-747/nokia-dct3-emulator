# Native SMS integration tests

The emulator and relay build separately. These opt-in tests use real handset
firmware, the native network client and genuine BTS-observed RP receipts.
Ordinary unit tests exercise the assertions and process cleanup without
booting a handset. They do not establish end-to-end delivery.

Build the emulator GUI and SMS counterpart in this checkout:

```sh
make gui build/dct3_link_sms_peer
```

Build the relay in its own checkout. Supply your own 3310 flash and ROM6 DSP
images, and run with no other emulator or build using the run slot:

```sh
tools/safe_run.sh --kind run --runtime 30m -- \
  tools/cap.sh -m 64 /tmp/new-sms-acceptance.log -- \
  python3 tools/link_sms_acceptance.py \
  --only loopback,offline_restart \
  --binary build/dct3_boot_trace_gui \
  --relay /path/to/relay/build/dct3_link_relayd \
  --relay-worker /path/to/relay/tools/gsm_link_storage_worker.py \
  --firmware /path/to/3310.fls \
  --image /path/to/rom6-program.be16 --drom /path/to/rom6/drom.txt \
  --out /tmp/new-sms-acceptance
```

Both output paths must be new. Reports bind the selected executables, firmware,
DSP inputs, UI replay and relay storage sources by hash. The storage worker
defaults to the relay checkout, never the emulator's worker. An explicit
`--relay-worker` supports another source layout. The runner does not rebuild
or silently select a PGO executable.

The output directory contains fresh test credentials, private keys, SMS
journals and UI captures. Keep it outside Git. No operator credentials or
existing relay instance are used.

`--list` lists scenarios. `loopback` submits through the real Messages UI;
`offline_restart` queues a message while its recipient is absent, restarts the
relay, and requires a later handset receipt. Other cases cover Unicode and
concatenation, a full inbox, memory-available recovery, delivery reports and
UI readback. All seven cases passed with the release's Linux PGO executable,
3310 v5.79 firmware and the standalone relay. On that firmware, the keypad
readback displayed the single and concatenated messages and the GSM7 euro
and circumflex. The two CJK characters appeared as missing-glyph boxes.

Offline delivery preserves the handset's expiry and caps retention at 72
hours. The storage unit tests exercise expiry using controlled timestamps;
the native restart scenario does not wait three days or prove every crash
window.

The related `link_sms_voice_recovery.py`, `link_sms_voice_coexistence.py` and
`link_sms_crash_recovery.py` runners test additional ordering and recovery
boundaries. Their `--help` describes extra fixtures. They also accept a
separate relay and storage worker. The 3310 recipient crash test passed
with the release executable. After the process stopped during an unfinished
air exchange, a cold restart reused its journal, retained the uncertainty,
and obtained a genuine handset receipt on one server-authorized retry.
The coexistence test also passed. During an incoming call with bidirectional
speech, the relay held the SMS for 18.3 seconds without a radio attempt.
After the remote hangup, the handset acknowledged the message and completed
the physical release. Post-call SMS passed after incoming and outgoing
calls ended by either the handset or the peer. The UI and input-shim
recipes target Linux.
ROM4 recovery needs its own handset/DSP inputs. Background sleep and realtime
performance are separate work.

All normal actions use firmware keys, network events and BTS protocol facts.
Private handset observations and runtime mutation are disabled. Optional
P1, SIM, RF and MDI tracing is diagnostic only and does not relax receipt or
physical-release requirements.

## Firmware-free process recovery

The scripted TLS counterpart can also check authentication failure and relay
restart without handset images. Build both client peers and the independent
relay, then run from the emulator checkout:

```sh
make build/dct3_link_sms_peer build/dct3_link_peer
tools/safe_run.sh --kind run --runtime 5m -- \
  tools/cap.sh -m 64 /tmp/new-process-recovery.log -- \
  python3 tests/test_link_sms_peer.py \
  --peer build/dct3_link_sms_peer --voice-peer build/dct3_link_peer \
  --relay /path/to/relay/build/dct3_link_relayd \
  --relay-worker /path/to/relay/tools/gsm_link_storage_worker.py
```

The authentication case requires both client failure and the daemon's rejected-
authentication census, followed by a successful valid control. The restart case
keeps a client alive, waits for the new daemon's public registered-directory
status, then requires a call and media in both directions plus a reconnect
counter. Omitting `--voice-peer` explicitly skips that restart/media case.
These are scripted client/server checks, not handset receipts, audio fidelity
measurements or evidence that every native recovery boundary is qualified.
