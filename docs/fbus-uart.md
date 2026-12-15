# Native FBUS service UART

This procedure uses the stock Nokia 5510 NPM-5 V 03.50 (11-02-02) and
3310 NHM-5 V 05.79 (11-11-02) with ROM6. Build the normal native GUI
with `make gui`. The 5510 uses the local R061 MU4 assets.

## Verify a phone at power-on

```sh
./run 5510 fbus
./run 3310 fbus cosim=0 --warm --repeat 2 --negative
make fbus-startup-test
```

The first command runs co-simulation. Add `cosim=0` for HLE v2. The make
target runs both phones on both backends in sequence. It checks two
identifications per boot, a deliberately bad checksum and one in-process
GUI warm reboot per case. The PTY client opens **before** the launcher
starts the phone and keeps its endpoint through the reboot. The test
runs the real GUI with dummy SDL drivers, an isolated SIM and, on the
5510, a private test music library. It leaves the user's NAND untouched.

The command prints a private directory under `tmp/`. Its `command.json`
records the launch and a portable replay command. `wire.jsonl` contains
the UTC start, monotonic nanosecond timestamps, raw TX and RX chunks,
assembled frames, XOR residues, retries and decoded values. A residue of
`0000` means both parity lanes passed. The test writes `verified.json`
only after the phone exits and the checks pass. These files, including
`launcher.log`, contain full identifiers. Keep them private. The terminal
masks the IMEI unless given `--show-imei`.

## Identify with Gammu

With Gammu on your PATH, run either command. Set `GAMMU` to the path
of an executable if it is installed elsewhere.

```sh
./run 5510 gammu
./run 3310 gammu cosim=0
```

These commands give Gammu a dedicated Unix PTY at 115200 8N1. Each
boots a private instance, runs `gammu --identify` with the FBUS driver
and checks the reported release, model and active IMEI. Gammu may also
list an original IMEI. On a provisioned handset that can differ from
the active one. On the 5510 a passive observer records the handset's
music board startup in `startup.jsonl` and closes before Gammu opens
the PTY. The private evidence directory contains the report,
configuration and launcher log. Use the `fbus` command above to record
the raw traffic from power-on, repeat requests or test a warm reboot.

Use **FBUSPTY=1 only** for Gammu. Some versions of the tty0tty kernel
driver can crash the host on a B0 hangup. This shortcut rejects other
ports and ignores inherited bridge settings. It was tested with Gammu
1.42.0. The older gnokii 0.6.31 client identified the 3310 but did
not complete identification of the 5510.

## Connect a serial tool

```sh
./run 5510 gui music=demo FBUSPTY=1 cosim=1
./run 3310 gui FBUSBRIDGE=1 cosim=0
./run 5510 gui FBUSPORT=/dev/ttyUSB0 cosim=1
```

Choose one option. Use raw **115200 baud, 8 data bits, no parity, one
stop bit**, without flow control or local echo. The emulator prints the
client endpoint as `[fbus-bridge] peer=...`. `FBUSPTY=1` allocates a PTY.
`FBUSBRIDGE=1` tries a free even tty0tty device and prints its odd peer,
falling back to a PTY. Use the peer in a serial program or map that peer
to a virtual COM port. `FBUSPORT` accepts a host TTY path and opens the
emulator side of the cable. Connect the client to the other end. Close
any competing serial client first. MBUS keeps its own independent port
and settings. The bridges reserve distinct tty0tty pairs when both
are enabled. A stalled receiver gets a short retry window. After 250 ms
of emulated time the bridge warns and drops undeliverable TX bytes so
that an absent client cannot block the phone.

For other tools, verify your tty0tty driver handles B0 safely before
using a virtual COM pair. For a Wine prefix with COM3 already mapped
to `/dev/tnt1`, run
`./run 3310 gui cosim=0 FBUSPORT=/dev/tnt0`. Select COM3 and the
**FBUS** protocol in a compatible client. Use `cosim=1` for ROM6.
For simultaneous service on both buses, give each a separate pair,
for example `./run 3310 gui cosim=1 MBUSPORT=/dev/tnt0 FBUSPORT=/dev/tnt2`.
The tool endpoints are then `/dev/tnt1` for MBUS and `/dev/tnt3` for
FBUS. The existing `./run 3310 noktool` shortcut delegates to an external
MBUS launcher. Changing a COM port's baud rate cannot translate between
the two protocols.

For a separate client on an already running emulator, substitute its
peer path in the following command. On a preconnected pair, replace
`--live` with `--mu4` for a 5510 cold boot or omit `--live` for a 3310.

```sh
python3 tools/fbus_identify.py /dev/pts/5 --live --log tmp/phone.jsonl
```

This standalone command prints the full wire result. It creates a new
capture and refuses to overwrite an existing file. It does no fixture
comparison. To exercise automatic peer discovery with the launcher,
use `./run 5510 fbus --bridge pty` or `./run 3310 fbus --bridge auto`.
These two modes open the announced peer after the emulator creates it.
Use the default pre-attached mode for power-on qualification.

When switching from MBUS to FBUS on the same phone, allow the handset to
finish the MBUS transaction. The 3310 v5.79 took about 560 ms to acknowledge
the next FBUS request in a paced co-simulation run. During boot, an unanswered
firmware probe is retried after 400 ms. Once the service is live, the
client sends one request and waits up to four seconds for the matching
ACK and one more second for the payload. Verification fails on a timeout
or a mismatched reply.

On the 5510, leave the client connected and allow a pause between service
queries. The PC and music board share the phone's active FBUS route. If
the board has nothing else to send after a PC exchange, it announces
itself once after a second of idle time. A `D0/05` from the handset to
station `28` is a normal reply to that registration. The interval is
estimated. Continuous PC polling can delay music controls during a call.
Pause polling to let the music board recover the link.

## Where the data comes from

Co-simulation shifts received words into AccIF on PA35 and takes TX
from PA34. ROM6 handles the PA1 requests, verifies the checksum and
delivers MDI 8E to the ARM. A corrupt frame produces 8D/01. HLE v2
models the timed serial transfer and MDI boundary. Both backends take
outgoing data from the phone. The external client sees other traffic,
including the 5510's MU4 frames. It acknowledges only traffic addressed
to the PC. FBUS is opt-in and a live descriptor cannot be snapshotted.

The normal MCU–DSP MDI send and receive rings carry the service messages.
ROM6 also has two private 250-word circular buffers for the serial frames.
In the stock 5510 v3.50 trace, the receive buffer begins at DSP word
`0x2000` with write and read pointers at `0x21FA` and `0x21FB`.
The transmit buffer begins at `0x2100` with pointers at `0x21FC` and
`0x21FD`. An 11-word received frame including its checksum left both
receive pointers at `0x200B` after consumption. HLE v2 models the
serial timing and the handoff through MDI. Only co-simulation executes
the ROM's internal ring management code.

The client waits for D0 and F4. The 5510 shares the UART with the MU4
board. A PC request during board registration can return a correct
version yet prevent the stock phone from starting its music self-test.
For third-party tools, let the phone finish startup before connecting.
The `5510 fbus` and `5510 gammu` commands listen for the handset's
D0/05 registration reply, 47/02 self-test, 4F readiness query and
the handset ACK after each exchange. This takes no fixed delay.
The test also checks the board's actual 6F and 77 responses in the
MDI trace after each boot. After the final PC request on each boot,
`5510 fbus` listens for the phone's registration ACK and `D0/05` on
the UART. It then checks the trace for the board's `D0/04`, the
matching board ACK and exactly one power-up. No values from that
trace enter the client.

The client synchronizes with 32 bytes of 55 and sends a D1 version
request. It requires a matching 7F acknowledgement
and an actual D2 response. It uses 40/64/01 to enable extended commands,
40/66 to read the IMEI, then 40/64/00 to disable them. The phone may
acknowledge a request before its service task is ready. A new attempt
uses a fresh sequence. The phone's own sequence includes notifications
and MU4 transactions. The test rejects stale, malformed, incomplete or
incorrect replies. `make fbus-client-test` exercises these cases offline.

For a client that stays connected during playback, watch for phone
ACKs addressed to the music board (`28`). The 5510 v3.50 checks for
duplicate requests across both senders. For example, after a track
update ending in `01 44`, a PC request ending in `01 44` received
an ACK but no D2. Start the next PC request with sequence byte `60`
after the phone acknowledges the board or reboots. Then continue with
`41`, `42` and so on through `47`, wrapping to `40`. Keep checking
the handset's transmit sequence across both destinations until reboot.

The first 5510 request after MU4 startup produced the following
exchange. The earlier handset-to-MU4 frames are omitted here.

```text
RX 1eff00d000030101e000ff2d
RX 1e1400f4000103001de1
TX 1e000cd10007000100030001600072d5
RX 1e0c007f0002d100cf71
RX 1e0c00d2002601000003562030332e35300a31312d30322d30320a4e504d2d350a286329204e4d502e00014425a4
TX 1e000c7f0002d204c079
```

The D2 string supplies the firmware version, date and product type.
The client maps NPM-5 to 5510 and NHM-5 to 3310. The 40/66 response
carries 15 ASCII IMEI digits and a NUL. The client checks the digit
count and Luhn checksum. A separate verifier compares the result with
the known release and the SHA-256 of the persistent identity. The 5510
uses the provisioned test identity and the 3310 keeps the identity
already in its factory-reset EEPROM.

## Scope

The service interface targets ROM6 and the identification client
recognizes the two products above. The external transport arbitrates
complete receive frames with MU4 and models two 8N1 characters per
shifter word. Host scheduling, USB latency and electrical signalling
are outside the emulated clock. HLE v2 accepts a received MDI record
that fits its mailbox. Identification uses single-fragment replies.
This procedure does not qualify flashing, other service operations or
physical cable timing.
