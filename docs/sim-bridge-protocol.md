# SIM-card bridge — emulator ↔ ESP32 ↔ real GSM SIM

The [SIM-only ESP32 sketch](../esp32/simbridge/simbridge.ino) implements the
framed serial protocol described here.

The reference handset is the Nokia 3310 NHM-5 with firmware v5.79.
The native SIM handlers live in `src/hw/sim/sim.c`. The bridge connects
those handlers to a physical SIM and supports comparison of card and
software SIM responses.

## Architecture

Three layers, decided per `AskUserQuestion` 2026-06-03: **APDU-level tap** + **thin
ESP32** + host owns T=0.

```
  ┌────────────────────────┐   APDU      ┌──────────────────┐  bridge   ┌─────────┐  ISO-7816  ┌────────┐
  │ emulator (mad2.c)      │  boundary   │ host T=0 driver  │  frames   │ ESP32   │   T=0      │ real   │
  │ sim_run_apdu()         │────────────▶│ tools/sim_bridge │──USB────▶ │ "thin   │──CLK/IO──▶ │ GSM    │
  │ sim_deliver_atr()      │◀────────────│ .c (TPDU SM)     │◀──serial──│  reader"│◀──RST/VCC─ │ SIM    │
  └────────────────────────┘  data+SW    └──────────────────┘  (115200) └──────────┘            └────────┘
                                 ▲
                                  │
                          tools/simprobe.c  ← bench bring-up, no emulator
```

- **ESP32 = electrical only.** Generates the card clock, drives RST/VCC, shuttles
  bytes on the half-duplex I/O line. **No T=0 logic, no APDU awareness.** Mirrors
  the existing smart-host, dumb-wire philosophy — but it must *own the
  clock*, which a SIM requires.
- **Host (`tools/sim_bridge.c`) = T=0 TPDU state machine.** Procedure bytes, the
  `0x60` NULL, single-byte vs all-remaining ACK, SW1/SW2. POSIX `termios`; built
  only into native targets (never the wasm glob).
- **APDU boundary.** The SIM model assembles a complete APDU before sending
  it to the card. The bridge feeds the returned data and status bytes into
  the same receive FIFO as the software SIM. The host driver handles the
  card's T=0 timing.

## Host ↔ ESP32 wire protocol

Binary, framed, runs over the USB-serial link at **115200 8N1** (independent of the
card's own f/372 baud). Little-endian length.

```
request  (host→esp):  0xA5  CMD     LEN_lo LEN_hi  payload[LEN]  CK
response (esp→host):  0x5A  STATUS  LEN_lo LEN_hi  payload[LEN]  CK
CK = XOR of all bytes after the sync byte (CMD/STATUS .. last payload byte)
```

### Commands (request `CMD`)

| CMD  | name        | payload          | response payload            |
|------|-------------|------------------|-----------------------------|
| 0x01 | PING        | —                | ASCII id string + clock kHz |
| 0x02 | ACTIVATE    | —                | ATR bytes (cold reset)      |
| 0x03 | DEACTIVATE  | —                | —                           |
| 0x04 | TRANSFER    | bytes to clock out | bytes read back from card |

`TRANSFER` is the only primitive the host T=0 SM needs:
- payload **non-empty** → clock those bytes out on I/O, discard the half-duplex
  echo, then read the card's reply until the inter-byte gap exceeds WWT.
- payload **empty** (LEN=0) → *read-only continuation*: don't send, just read more
  bytes from the card (used to fetch procedure-byte continuations / SW).

### Response `STATUS`

| STATUS | meaning                              |
|--------|--------------------------------------|
| 0x00   | OK                                   |
| 0x01   | no card present (socket switch open) |
| 0x02   | mute card (no ATR within timeout)    |
| 0x03   | I/O timeout                          |
| 0x04   | malformed request / bad checksum     |

## ISO-7816 wiring (WROOM dev board defaults — adjust in the sketch)

Bring-up uses the same series-resistor trick as the MBus bridge (host already
tolerates self-echo). For a hardened build, use a proper 3 V load switch for VCC
and an open-drain I/O buffer.

```
  ESP32 GPIO25 ── CARD_CLK ─────────────── SIM C3 (CLK)
  ESP32 GPIO26 ── CARD_RST ─────────────── SIM C2 (RST)
  ESP32 GPIO27 ── CARD_VCC_EN ─[switch]──── SIM C1 (VCC, 3.0 V)
  ESP32 GPIO17 ── (Serial1 TX) ─[1k]──┬──── SIM C7 (I/O)
  ESP32 GPIO16 ── (Serial1 RX) ───────┘
                          10k pull-up from I/O ── VCC
  ESP32 GND ───────────────────────────── SIM C5 (GND)
  (SIM C6 VPP unused; optional card-detect switch → GPIO32)
```

- **Card clock** ≈ 3.5712 MHz (LEDC). Card initial etu = f/372 ⇒ **9600 baud**.
- **Convention:** direct only (ATR TS = `0x3B`), 8E2, LSB-first — matches the ESP32
  hardware UART. Inverse-convention cards (TS = `0x3F`) are **not** handled in v1.
- **Voltage:** target 3 V (Class B) SIMs. ESP32's 3.3 V is at the top of 3 V ±10 %;
  prefer a regulated 3.0 V VCC for anything beyond bench bring-up.

## Bring-up sequence (bench, no emulator)

```bash
tools/safe_run.sh --kind build -- make simprobe
./build/simprobe /dev/ttyUSB0 atr           # cold reset, dump ATR
./build/simprobe /dev/ttyUSB0 iccid          # SELECT MF / 2FE2, READ BINARY
./build/simprobe /dev/ttyUSB0 imsi           # SELECT 7F20 / 6F07, READ BINARY
./build/simprobe /dev/ttyUSB0 apdu A0A40000023F00   # raw APDU (hex)
```

Use `SIMLOG=1` only with test subscriptions. Traces can include PINs,
contacts and subscriber data. Keep captures private and size limited.

## Use the reader with the emulator

Set `SIMBRIDGE` to the serial device when starting the native emulator.

```sh
tools/safe_run.sh --kind run -- env SIMBRIDGE=/dev/ttyUSB0 ./run 3310 gui
```

The handset receives the physical card's ATR and responses. If the
reader fails, the handset sees no reply. `SIMBRIDGE_COMPARE=1` also
runs the commands on the [native test card](native-sim.md) and logs
`MATCH` or `DIFF` per command. This comparison is observational.
Outgoing APDUs still go to the physical card and can change it.

Virtual card operations and machine snapshots are unavailable with a
reader attached. The bridge and `simprobe` use the same POSIX serial
driver. Each reader connection belongs to its own handset or probe.
