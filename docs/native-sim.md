# Portable GSM SIM cards

The reference handsets are Nokia 3310 NHM-5 v5.79 and 5110 NSE-1 v5.30.
A `.d3sim` carries one simulated subscriber between phones. It includes
contacts, SMS, last network and location, writable files, PIN and PUK retry
counts, application selection and the laboratory authentication key.
It is a binary file. Keep it private because its contents are unencrypted.

## Start with a test card

| Profile | Home PLMN | Card services |
| --- | --- | --- |
| `default` | 505-01 | Original compatibility profile, GSM Phase 2 |
| `telstra` | 505-01 | Telstra test menu, Phase 2+ |
| `optus` | 505-02 | Optus test menu, Phase 2+ |

The named profiles use separate fictional identities, ICCIDs and provider
names. Each new card starts with empty storage. These are local test
subscriptions for the emulator. They have no connection to a live carrier.
The factory settings are PIN1 `1234` (disabled), PUK1 `12345678`, PIN2
`5678` and PUK2 `87654321`. A loaded file supplies its own codes.

### Native handset

Launch with `SIM_PROFILE=optus ./run 3310 gui`. Click **SIM** or press
**Shift+F9**. The default directory is `firmware/sim/` relative to the
emulator's working directory. Set `SIM_DIR` to use another directory.

- Select a profile under **New SIM**, then **Save As** and enter a name.
  The picker adds `.d3sim`. **Save** writes the current card. **Save As**
  makes an independent copy and selects it. Save changes before you quit.
- **Refresh** rescans the directory. Click a listed file to load it. A
  star marks unsaved changes. Save first if switching is blocked. If the
  backing file changed externally, choose a new name with **Save As**.
- **Remove SIM** empties the tray while keeping the card available for
  saving. **Insert SIM** reconnects it. Loading another card with the tray
  occupied signals removal, holds the tray empty for 300 ms of emulated
  time and signals insertion. The firmware decides whether to re-read the
  card. On the 3310 v5.79 the screen stays at **Insert SIM card**
  after a live replacement. Use the normal warm restart to read the new
  card. The emulator never restarts the phone automatically.

### Browser

Open **SIM cards** in either interface. Choose a test profile, press
**New SIM**, name the copy and press **Save As**. **Load SIM** picks from
this site's IndexedDB library. **Save SIM** updates the selected entry.
A second tab cannot silently overwrite a newer version. Use **Save As**
to keep both versions. The card library is shared across models on the
same origin. Flash and I²C EEPROM remain handset-specific.

**Export .d3sim** downloads the current card. **Import file** loads a
file into memory. Use **Save As** to keep it in this browser. Browser
storage can be evicted or cleared, so export important cards. Enabling
NVRAM persistence also allows periodic saves of the default or named
card. Save new and imported cards explicitly. Clearing the handset's
EEPROM leaves the cards alone.

### Command line

From the repository root, build the independent card utility once.

```sh
tools/safe_run.sh --kind build -- make sim-card
mkdir -p firmware/sim
build/sim_card new optus firmware/sim/Optus.d3sim
build/sim_card new telstra firmware/sim/Telstra.d3sim
build/sim_card list
build/sim_card info firmware/sim/Optus.d3sim
build/sim_card copy firmware/sim/Optus.d3sim firmware/sim/Work.d3sim
```

The utility refuses to overwrite a destination. The optional
`new default --sms-records 2 small.d3sim` creates a two-slot card for
storage-full tests. `set-binary SOURCE DDDD/EEEE HEX DEST` provisions a
copy of a transparent file with an exact-length payload. For example,
`7F20/6F7E` identifies EF_LOCI under DF_GSM.

Select either `SIM_PROFILE` or `SIM_IN` at cold boot. Use `SIM_OUT` to
write the mounted card on normal exit. Use the same native path for
`SIM_IN` and `SIM_OUT` to resume editing that file, or a new path for a
copy. Only an unchanged, currently selected file can be replaced. If
you switch cards, the old input is protected even when you supplied it
as the exit path. A legacy input is read-only.
The host writes to a private sibling
file, checks the write, syncs and closes it, then links a new destination
or renames over an existing one. Use a separate output for parallel runs.

For deterministic interaction in a single native run, `SIM_EVENTS` is a
semicolon-separated list ordered by instruction number. Actions are
`save`, `save-as=PATH`, `remove`, `insert`, `new=PROFILE` and `load=PATH`.
Repeated steps execute in order. A failed action or an unreached step
makes the run fail. Use new output paths for each run.

```sh
tools/safe_run.sh --kind run -- tools/cap.sh -m 16 /tmp/tray.log -- \
  env SIM_IN=firmware/sim/Optus.d3sim \
  'SIM_EVENTS=55000000:save;55000000:remove;58000000:load=firmware/sim/Telstra.d3sim;63000000:save;63000000:load=firmware/sim/Optus.d3sim' \
  ./run 3310 boot 72000000
```

In `tools/nav.mjs` use `--sim-profile optus` or `--simload FILE`,
`--simsave NEWFILE` and the key tokens `sim:save=NEWFILE`, `sim:remove`,
`sim:insert`, `sim:new=telstra` and `sim:load=FILE`. Append `@30` to run
30 guest frames after a token. Save modified cards before switching.
Use `SIMBRIDGE` for the [physical reader](sim-bridge-protocol.md).
A connected physical card cannot be saved, replaced with a virtual
card or rolled back by restoring an emulator snapshot.

### Try the SIM Toolkit

Start the Nokia 3310 v5.79 with an Optus or Telstra card. After start-up,
press **Menu**, **Up**, **Up**, then **Select** to open the provider menu.
**About this SIM** shows the provider and home network. **SIM memory**
counts contacts or messages. **Find contact** asks for a location
from 1 to 50. Save a name in the phone book first, then ask for its
location to read it from this card. **Play tone** uses the handset.

To exercise a change in the browser harness, start with
`--sim-profile telstra`, then use the following tokens after `--`.
The explicit restart allows this firmware to initialise the inserted
card. The saved names must be unused.

```text
sim:save=A.d3sim@1 sim:remove@80 sim:new=optus@100 sim:save=B.d3sim@1
reboot@1200 sim:save=B2.d3sim@1 sim:load=A.d3sim@100 reboot@1200
```

## Import older cards

```sh
build/sim_card migrate previous.swiccfs firmware/sim/Recovered.d3sim
```

The reader detects raw swICC filesystem trees and D3SWSIM version 1
envelopes by their bytes, including the old host byte order. It accepts
the supported MF, one-level DF and EF layouts. It preserves the on-disk
EF data and invalidation flags. Old runtime structs contain process
state, so imports always begin a fresh protocol session. Only data in
the source filesystem can be recovered. Old files without card codes
or an authentication key receive the test defaults.

Older browser saves appear as original entries if available in this
origin. Select the original, load it, then **Save As**. The importer
leaves the old entry intact. Invalid, oversized and unsupported images
fail before replacing a mounted card.

## What a snapshot resumes

| Operation | What comes back |
| --- | --- |
| Load a `.d3sim` | Persistent records, codes and counters, fresh MF selection and no pending response |
| Reset the SIM | The same media and counters, a new card session |
| Restore a card snapshot | Media plus directory and record selection, verification, response data, Toolkit session and write observer |
| Restore a machine snapshot | All of the above plus UART FIFOs, T=0 assembly, interrupt lines, guest clock deadlines and any timed insertion |

Machine schema 13 carries MAD2 section 6 and a dedicated SIM section 2.
The UART component ends before the card and host fields. MCORE packs
around the portion stored separately. Its duplicate UART bytes must
agree with the component at load. An earlier machine schema needs a fresh
boot. The card image is independent of native machine struct layout.
The card and C54x core both encode into memory without staging files.
A machine snapshot contains no card path or serial connection and does
not re-read an external SIM. Save the resumed card to a new file to
keep its changes separately.

## Library interface

`src/lib/gsm_sim/gsm_sim.h` is the public C11 header. For a host build,
run `tools/safe_run.sh --kind build -- make -j2 gsm-sim-lib gsm-sim-test`.
Link `build/libgsm_sim.a` after your object files and add `-Isrc/lib/gsm_sim`
to the compile flags. For a different toolchain, compile the six C files
in that directory directly. The caller owns one `SimCard` per slot, all
buffers, persistence and scheduling. Initialization and command handling
require no heap, files, emulator or OS service. Use `sim_reset` on the
activation edge. `sim_transceive` accepts a complete five-byte command
header followed by any command data. The status bytes are part of the
returned response. The reader provides ATR, procedure bytes and pacing.
It can call `sim_command_takes_data(ins)` to distinguish Lc commands from
reads and commands without a data phase.

```c
#include "gsm_sim.h"

int read_master_file(void)
{
    SimCard card;
    uint8_t reply[SIM_RESPONSE_MAX];
    uint8_t select[] = {0xA0, 0xA4, 0, 0, 2, 0x3F, 0};
    uint8_t get[] = {0xA0, 0xC0, 0, 0, 0};
    if (!sim_init(&card, SIM_PROFILE_OPTUS)) return 0;
    int n = sim_transceive(&card, select, sizeof select, reply, sizeof reply);
    int ok = n == 2 && reply[0] == 0x9F;
    if (ok) {
        get[4] = reply[1];
        n = sim_transceive(&card, get, sizeof get, reply, sizeof reply);
        ok = n == get[4] + 2 && reply[n-2] == 0x90 && reply[n-1] == 0;
    }
    sim_destroy(&card);
    return ok;
}
```

Call `sim_image_size` then `sim_save` for persistent media, or
`sim_snapshot_size` then `sim_snapshot_save` for an exact continuation.
The writers return a byte count or zero. `sim_load` and
`sim_snapshot_restore` return one on success and leave the destination
untouched on failure. The buffers must be separate from the card.
The public structs describe storage and observations, never a wire ABI.
`sim_begin_epoch` clears host write counters without modifying the media.
`sim_destroy` clears the caller's instance.

## Version 1 binary format

All multibyte integers are little-endian, with no alignment padding.
Lengths are bytes. Check the header before decoding the contents.

| Offset | Bytes | Meaning |
| --- | ---: | --- |
| 0 | 6 | ASCII `D3SIM` followed by zero |
| 6 | 1 | Format version 1 |
| 7 | 1 | Kind 0 for a portable card, 1 for a card snapshot |
| 8 | 4 | Exact total length, header included |
| 12 | 4 | Adler-32 over bytes 16 through the end |
| 16 | 16 | Laboratory subscriber key |
| 32 | 19 | CHV1 code block |
| 51 | 19 | CHV2 code block |
| 70 | 1 | Application 0 default, 1 Telstra, 2 Optus |
| 71 | 2 | Count of elementary files |
| 73 | variable | File headers with inline contents, then continuation for kind 1 |

A code block holds eight ASCII digits padded on the right with `FF` for
the PIN, eight ASCII PUK digits, then one byte each for remaining PIN
attempts, remaining PUK attempts and enabled flag. Flags use 0 or 1.
Each elementary file has three 16-bit words for parent directory, file
ID and content length, followed by a structure byte (0 transparent,
1 linear fixed, 3 cyclic), one record-width byte and one invalidated
flag. A zero width denotes transparent content. File data immediately
follows each nine-byte header. Directory and file IDs sort strictly
ascending as a pair. The current limits are 128 files and 8,192 bytes of
contents. The decoder checks the geometry, requires a ten-byte EF_ICCID
and a correctly coded nine-byte EF_IMSI and rejects trailing data. Adler-32 detects
accidental damage. It provides no authentication or encryption.

For kind 1 a 30-byte preamble follows the files.

| Relative offset | Bytes | Contents |
| --- | ---: | --- |
| 0 | 4 | Current DF and EF as 16-bit words |
| 4 | 2 | Record number, then verification bits 0 and 1 with first-command flag in bit 7 |
| 6 | 2 | Pending response length, terminal profile length |
| 8 | 8 | 32-bit write generation and UPDATE serial |
| 16 | 4 | Last UPDATE directory and file ID |
| 20 | 4 | CLA, INS, P1 and P2 |
| 24 | 2 | Updated record and updated data length |
| 26 | 4 | Proactive command number, installed flag, fetched flag and command length |

Variable bytes then follow in order for pending response, terminal
profile, last UPDATE data and proactive command. Their exact lengths
come from offsets 6, 7, 25 and 29. The device's separate UART captures
any frame not yet delivered to the card.

## Coverage and references

- [ETSI TS 100 977 V8.2.0](https://www.etsi.org/deliver/etsi_ts/100900_100999/100977/08.02.00_60/ts_100977v080200p.pdf)
  is the May 2000 GSM 11.11 reference. Clauses 8.1 and 8.5–8.8 define
  record selection, cursor movement, search and cyclic rotation.
  Clauses 8.9–8.16 cover access state and the GSM application context.
  Clauses 9.1, 9.2.1–2, 9.2.18 and 9.4.6 govern the 23-byte directory
  response, STATUS length and the immediate GET RESPONSE sequence.
  A short request reads a prefix once. An intervening GSM command expires
  that response. A pending proactive command has a separate FETCH path.
- [ETSI TS 151 011 V4.15.0](https://www.etsi.org/deliver/etsi_ts/151000_151099/151011/04.15.00_60/ts_151011v041500p.pdf)
  covers the GSM 11.11 interface. See clauses 6–9 for file navigation,
  access conditions, T=0, command/status coding and CHV operations,
  clause 10 for EF layouts and clause 11 for activation and polling.
  The library handles SELECT, GET RESPONSE, STATUS, READ and UPDATE
  BINARY/RECORD, SEEK, INCREASE, INVALIDATE, REHABILITATE, CHV commands
  and RUN GSM ALGORITHM. Authentication uses COMP128-1 with the offline
  test key. A5/1 radio ciphering belongs to the laboratory network.
- [ETSI TS 101 267 V8.12.0](https://www.etsi.org/deliver/etsi_ts/101200_101299/101267/08.12.00_60/ts_101267v081200p.pdf)
  defines GSM 11.14 Release 1999. See clauses 5–8 for capability exchange
  and proactive operation, 12–13 for data encoding and annexes C–F for
  examples. The test application negotiates TERMINAL PROFILE, `91xx`,
  FETCH, TERMINAL RESPONSE and menu selection via ENVELOPE. The available
  items use SET UP MENU, DISPLAY TEXT, SELECT ITEM, GET INPUT and PLAY
  TONE, subject to the handset's capabilities. **SIM memory** reads the
  current SMS or phonebook records. **Find contact** takes a record number.
- [ETSI TS 100 908 V8.11.0](https://www.etsi.org/deliver/etsi_ts/100900_100999/100908/08.11.00_60/ts_100908v081100p.pdf#page=39)
  covers GSM 05.02. Clauses 6.5.2 and 6.5.3 specify the paging group,
  multiframe and block. The BTS derives these from the IMSI and cell
  configuration. The HLE receiver follows the handset's MDI configuration.
  On the test cell, two multiframes each have eight usable paging blocks.
- [ITU E.212 assignments](https://www.itu.int/dms_pub/itu-t/opb/sp/T-SP-E.212B-2023-PDF-E.pdf)
  provide the identifiers for the two Australian test operators.

This is a bounded GSM card for historical handsets. Support does not
extend to arbitrary card layouts or all optional GSM services. The
Toolkit app is a local demonstration. There is no general application
loader, remote provisioning, carrier billing or operator backend.
A USIM, UICC application framework and eSIM provisioning are outside
the implemented interface.

## Repeat the checks

Run from the repository root. The independent tests and command benchmark
need a C11 compiler and Python. The handset cases additionally use the local
3310 v5.79 firmware and `3310-netmonitor-off-nvram.bin`. Use a fresh output
directory for each run. The firmware tests keep capped traces, so treat
their output like saved SIMs.

| Behaviour | Reference | Test |
| --- | --- | --- |
| EF identity, selection, STATUS and records | GSM 11.11 clauses 8.1–8.8, 9.2 and 10 | `identity`, `profiles`, `files`, `sms_capacity` in `tests/test_gsm_sim.c` |
| PIN, PUK and authentication | GSM 11.11 clauses 8.9–8.16 | `verification` and `authentication` in the same suite |
| Authentication during restore | 3310 v5.79, offline A5/1 | `snapshot_authentication` in `tests/test_sim_handset.c` and `tests/test_hle_v2_checkpoint_replay.py --a51` |
| Capability bits, proactive commands, user responses and cancellation | GSM 11.14 clauses 5–8, 12–13 | `toolkit` in `tests/test_gsm_sim.c` and `tests/test_sim_toolkit_handset.py` |
| Serial timing and exact resume | DCT3 SIMI, 3310 v5.79 | `tests/test_sim_handset.c` in the snapshot sections test |
| Paging, calls and SMS | GSM 05.02 clauses 6.5.2–3 | `dsp_boot_paging_contract_test` plus 3310 and 6150 Optus service replays in the development tree |
| Live tray and registration | 3310 v5.79 HLE | `tests/test_native_sim_live.py` |
| Legacy trees, portable files and conflict handling | Project formats | `tests/test_sim_migration.c` and `tests/test_sim_tools.py` |
| WASM 3310 → native 5110 → WASM 3310 | Stored Optus identity, location, phone book and SMS | `tests/test_sim_handoff.py` |
| Browser storage and migration | Project formats | `tests/test_web_sim.mjs` and `tests/test_browser_sim.mjs` |

```sh
tools/safe_run.sh --kind build -- make -j2 gsm-sim-test sim-tools-test
tools/safe_run.sh --kind build -- tools/perf/bench_sim.sh
tools/safe_run.sh --kind build -- make -j2 build/dct3_boot_trace build/dct3_test_snapshot_sections
tools/safe_run.sh --kind run -- tools/cap.sh -m 64 /tmp/sim-sections.log -- build/dct3_test_snapshot_sections
tools/safe_run.sh --kind run -- python3 tests/test_native_sim_live.py --out /tmp/sim-live
tools/safe_run.sh --kind run -- tools/perf/bench_sim_boot.sh /tmp/sim-perf
```

### Reproducing the timing measurements

`bench_sim.sh` checks the recorded APDUs, then runs five fresh processes.
Each measures initialisation and first MF selection, 20,000 repetitions
of SELECT, GET RESPONSE and READ RECORD, and 300 saves and restores.
This measures host work. The handset still receives each T=0 byte at
its guest-cycle deadline.

`bench_sim_boot.sh` runs one warm-up and five measured 72-million-step
3310 boots on the event-driven DSP. It prints the binary and input
hashes, wall and user CPU time, peak RSS and throughput. It verifies
the exported card against the warm-up. It also compares the SIM
transcript, registration step, call observer, reset count, PCM audio and
display against the historical reference.
Use a fresh output path. To reduce variation on a hybrid CPU, insert
`taskset -c 4` before the script in the guarded command, substituting
an available CPU on the benchmark host. Keep the same CPU throughout.

To compare revisions, build each executable in its own working tree
and use the same firmware and EEPROM. Discard one warm-up per build,
then alternate which executable goes first for five measured pairs.
Compare medians only after verifying the same guest milestones.

### Machine continuation during an active command

Use a fresh output directory with at least 80 MiB available. For example,
the Telstra run on the 3310 v5.79 saved four bytes waiting in the SIMI
staging FIFO. The assertion fails if the chosen checkpoint has no bytes
in flight. The first process continues from cold boot. The next boots
to the checkpoint, then two new processes independently resume it.

```sh
tools/safe_run.sh --kind run -- python3 tests/test_hle_v2_checkpoint_replay.py \
  --sim-profile telstra --save-at 18000000 --end-at 20000000 \
  --machine-only --require-uart-active --out /tmp/sim-active
tools/safe_run.sh --kind run -- python3 tests/test_hle_v2_checkpoint_replay.py \
  --sim-profile optus --save-at 63000000 --end-at 66000000 --out /tmp/sim-late
```

All six canonical machine sections must agree between continuations.
The test also compares both continuations with uninterrupted execution.
It compares the entire SIM and UART directly, including interrupt and
timing state. The RF comparison predicts one change of host stream
identity on restore. A fresh automatic call observer can also start
a new stream baseline. The test checks both stored cursor copies and
accounts for these notifications on the reference side only.
`--machine-only` keeps the automatic call and SMS observers detached.

### Replay with A5/1

An independent cold boot normally generates a new network challenge.
The handset can therefore save a different session key in EF_Kc.
To test exact continuation, give the two cold test cells the same
16-byte challenge. The `--a51` test creates the fixture for each cold
start, removes it before restore and requires the saved network and
card to complete registration. The continuations receive no SIM input path,
new key material or challenge file.

```sh
tools/safe_run.sh --kind run -- python3 tests/test_hle_v2_checkpoint_replay.py \
  --a51 --sim-profile telstra --require-uart-active --out /tmp/sim-cipher
tools/safe_run.sh --kind run -- python3 tests/test_hle_v2_checkpoint_replay.py \
  --a51 --sim-profile optus --machine-only --save-at 43000000 --out /tmp/sim-cipher-optus
```

The Telstra case resumes from 18M to 72M instructions. With the
net-monitor-off EEPROM, 19 bytes were waiting in the SIMI FIFO.
The Optus case resumes from 43M just before authentication with the
automatic call observer disabled. Both check RUN GSM ALGORITHM, the
BTS response, cipher completion, registration, the final LCD and the
entire saved card. The snapshot sections suite also checkpoints the
T=0 response between `9F` and `0C` after PIN verification and checks
the remaining byte sequence on restore.

### WebAssembly and card handoff

With the Emscripten SDK and Node available, build a firmware-free module
and run the card tests. The last test additionally needs `playwright-core`
and Chromium. Set `PLAYWRIGHT_CHROMIUM_EXECUTABLE_PATH` if necessary.
It serves local fixtures directly to the browser with external requests
blocked.

```sh
tools/safe_run.sh --kind build -- env PATH="$PATH" EMCC_CORES=2 BINARYEN_CORES=2 make -j2 WEB_FW= all web-sim-test
tools/safe_run.sh --kind run -- env PATH="$PATH" python3 tests/test_sim_toolkit_handset.py --out /tmp/sim-toolkit
tools/safe_run.sh --kind run -- env PATH="$PATH" NODE_PATH="${NODE_PATH:-}" \
  PLAYWRIGHT_CHROMIUM_EXECUTABLE_PATH="${PLAYWRIGHT_CHROMIUM_EXECUTABLE_PATH:-}" \
  tools/cap.sh -m 24 /tmp/sim-browser.log -- node tests/test_browser_sim.mjs
```

After the Toolkit run, use its populated Optus card on the native
5110 NSE-1 v5.30 A with the stock ROM4 DSP. The handoff test checks
registration on the saved location, saves to a separate path, checks
both images byte-for-byte and opens the result in a fresh 3310
WASM instance through `tools/nav.mjs`. Use the same Toolkit output
directory as above.

```sh
tools/safe_run.sh --kind build -- make -j2 gui
tools/safe_run.sh --kind run -- env PATH="$PATH" python3 tests/test_sim_handoff.py \
  --toolkit /tmp/sim-toolkit --out /tmp/sim-handoff
```
