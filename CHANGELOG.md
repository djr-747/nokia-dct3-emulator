# Emulator change log

[31 December 2026](#2026-12-31) · [30 December 2026](#2026-12-30) · [27 December 2026](#2026-12-27) · [Earlier releases](#earlier-releases) · [Upgrade guide](docs/upgrading-from-july-2026.md)

## 2026-12-31

### Nokia 6090 car phone

The [6090](docs/6090.md) brings the native GUI and trace program to
31 profiles. Build with `make gui` and run `./run 6090 gui` after
preparing the radio firmware and EEPROM. The browser supports the
30 handheld models.

The GM8B radio runs NME-3 5.13 A firmware and sends
display commands over MBUS. The RTE-2HJ handset draws the 84 × 48 display
with fonts from the radio's language pack and sends key presses
back over the same wire.

- Use **F11** to lift or replace the handset and **Ctrl+F11** to
  switch the ignition. Menu 4-2-5 controls the display and keypad
  lights. The one-hour shutdown setting runs about a minute early.
- Keep a [SIM in each reader](docs/6090.md#controls-and-saves).
  Only one registers at a time. Changing the preferred reader in
  Menu 4-2-7 starts a new registration. Each card keeps its own
  contacts, messages and PIN.
- The [serial modem](docs/6090.md#local-calls-and-modem) accepts AT
  commands at 19,200 bit/s. On both ROM4 C54x and HLE v2, the 6090
  made and received calls, sent and received SMS, and opened a PPP
  connection at 9,600 bit/s in both transparent and RLP modes.
  The local receiver reproduced a full A4 page from each outgoing
  fax class tested (1, 2 and 2.0).

The local network remembers call forwarding and waiting settings for
each subscriber during a session. It cannot yet route a forwarded
call, offer a second call, hold or swap calls, or place an incoming
data or fax call.

### SIM and radio

- Run `make sim-card` and `build/sim_card new telstra --fdn card.d3sim`
  to try [fixed dialling](docs/6090.md#pin-and-fixed-dialling).
  The restriction starts off. When enabled, the 6090 checks outgoing
  numbers against the saved prefixes, including after a cold start.
- The transmitter now identifies the slow associated control channel
  by its scheduled time slot. This keeps early control bursts from
  interrupting speech decoding. The 5110 call replay delivered the
  same 17 speech frames with the handset and the hands-free kit.

### Native startup

The `[arm-boot]` line identifies a supplied boot ROM, the synthetic boot
ROM or direct flash entry. The trace shows the ARM reset vector and
flash target separately. Resuming a snapshot shows the saved step.

### Upgrading

Keep your EEPROM and SIM saves. Start each native model from those
saves and create fresh snapshots. Machine snapshots now use format 24,
which includes the car phone's handset state. The local network state
uses version 4. Keep `GSM_LIVE_PEER` the same when resuming.
When the peer is enabled, also match the RF monitor setting
(`GUICOSIM`) between the GUI and the tracer.

## 2026-12-30

### Clock and alarm

Set the clock and alarm in the phone's own menus. Switch off with
the phone's Power key and leave the emulator running with its
battery connected. The clock keeps time while the phone is off.
At the alarm time the handset starts with Power released. Closing
the app or browser tab ends the session.

- The [clock and alarm tests](docs/board-profiles.md#clock-validity-and-power-on-cause)
  covered 29 factory configurations on HLE v2 and C54x. Each phone
  showed the new time after a manual restart and rang in a separate
  alarm test. The 3390 NPB-1 v7.16 asked for a security code. Its
  checks covered the clock registers and wake signal only.
- The 6110, 6130 and 6150 now read a valid clock at alarm startup.
  The 6150 previously switched off again almost immediately.
- On the [5510](docs/5510-controller.md#power-return), an alarm can
  arrive during shutdown. The controller and baseband now restart
  together so the phone can ring even in that interval.

### Infrared contacts

[Exchange a business card](docs/irda.md) with a local peer on 14
handsets, including the 6110, 6130, 6150 and 7110. Use **Infrared**
in either browser layout. The phone decides which fields to save.

The native GUI and headless runner can [open a pseudo-terminal](docs/irda.md#use-a-terminal-with-the-native-emulator)
with `IRDAPTY=1` or use an existing serial TTY with
`IRDAPORT=/dev/ttyUSB0`. Both carry serial infrared (SIR) frames.

Reception is on Menu 9 on most of the tested phones. Use Menu 8 on
the 5210 and 8855 and Menu 1 then 2 on the 6250. The 6190 uses Menu 9
for keypad lock. The tests covered the default DSP configurations
and seven ROM5 combinations with C54x.

### Radio, timing and resets

- During a channel search, every profile now supplies a repeatable
  [noise floor on vacant channels](docs/board-profiles.md#noise-during-channel-search).
  The receiver applies gain before converting the samples. On the
  serving channel it receives the scheduled bursts and idle fill.
- The GUI, headless runner and WebAssembly now share a scheduler
  that tracks the next device event in emulated CPU cycles. It
  caches the earliest deadline so the processor can advance through
  a wait without missing a timer interrupt or a serial transfer.
- The emulator reads [Timer 0](docs/board-profiles.md#timer-register-accesses)
  one byte at a time. As observed on the 6110 and 8210, the count
  can change between the two reads in a single instruction. On
  the 6110, the DSP can still read the previous frame count just
  after writing a new one.
- In [receive-only bench tests](docs/board-profiles.md#receive-block-timing),
  the first block interrupt appeared 110–111 GSM quarter-symbols
  after the programmed start on the 6110 (ROM4) and 113 on two
  8210 boards (ROM5 and ROM6). The emulator now selects the initial
  delay by RF front end. Subsequent blocks averaged 32 quarter-symbols
  (about 29.5 µs) on all three boards, even across a frame boundary.
- Native execution spends less host time in repeated waits during
  boot and registration. On phones with a separate EEPROM, the
  processor can advance through a recognised delay loop up to the
  next device event. This also reduces the work during paging.
- The CCONT and MAD watchdogs have separate deadlines. An unfed
  watchdog restarts the emulated handset, including while a flash
  loader is waiting. A normal power-off still leaves the phone off
  until a wake source arrives.
- The native launcher reports whether it loaded a local 256-byte
  ARM boot ROM from `firmware/bootrom/bootrom.bin` or used the
  built-in reset page.

### Upgrading

Keep your handset, EEPROM and SIM saves. Start a new session and
make fresh snapshots. Machine snapshots now use format 23 and the
C54x section uses version 79. The emulator checks the RAM image
before replacing a running session. A firmware software restart
retains powered external SRAM and reports the software reset cause.

## 2026-12-27

### Nokia 5510 music board

The 5510 can now run the original U301 MSP430 program. It scans the
keyboard and audio sockets, releases the U101 music DSP from reset and
sends it a 528-byte boot table. Both the native and browser
emulators support MU4 R060 and R061 with NPM-5 v3.50.

| Local files | How the music board starts |
| --- | --- |
| `ResidentBoot.bin` and `FactoryNAND.pages.bin` | The high-level controller (HLE) starts the resident DSP program. Existing installations keep working. |
| Add `U301_MSP430.bin` | The MSP430 sends the boot table over the serial link. The emulator decodes it and the DSP runs the loader. |
| Also add `maskrom.bin` | The music DSP runs its own boot ROM to receive the table. |

All three options run the original music DSP code. To use the high-level
controller with the extra files installed, run `./run 5510 gui MU4_MSP430=`.
In the browser, select just the original two files again.
See the [controller guide](docs/5510-controller.md) for file locations
and browser setup. Supply your own firmware and ROM images.

- Connect the mono headset, stereo headphones and line input independently.
  In the native GUI use **F10**, **Ctrl+F10** and **Ctrl+F11** respectively.
  The browser has a separate switch for each socket.
- Record from a stereo WAV through **Music → Recorder**. Save the track,
  unplug the line cable and restart the handset. Both channels play
  back. Browser recordings survive handset restarts in the same tab.
  Reloading the page clears them.
- A headless 5510 boot now connects the installed R061 board so the
  phone can stay registered. It uses a fresh copy of the music volume
  in memory.

Thanks to [retrohack.eu](https://retrohack.eu/) for the Nokia 5510 U301 MSP430 firmware and U101 music DSP boot ROM.

### Nokia 3395

The 3395 brings the [handset list](docs/MODELS.md) to 30 profiles.
Use NPB-1BB v4.03 A with its own 4 MiB image and 704 KiB settings
partition. It shares the 3310 shell in SDL and the browser. The 3390
and 3395 keep separate saves.

- Native ROM6 co-simulation and HLE v2 registered on PCS 1900 channel
  586 and held standby without a reset.
- The browser registered on the same channel. The keypad test entered
  all ten digits and removed them with Clear. These checks covered
  registration and controls. Calls and SMS on this model remain untested.

### Boards and firmware

- On native builds, choose a [board](docs/board-profiles.md) with
  `BOARD`. The 8210 presets include A1 with Sharp flash and ROM5,
  A1 with Intel flash and ROM6, and the older A2 configuration.
  Boards with several possible flash parts accept `FLASHCHIP`.
  Measured presets already specify the fitted chip.
- Native and browser startup follow the MCU version pointer in the flash
  boot directory. A different language pack version no longer determines
  the handset identity. Native images without identification need an
  explicit `MODEL` or `BOARD`.
- Board profiles distinguish the MAD part number from the inferred DSP
  ROM revision. The 5110 UP8P 01 and 6150 UG3_11 both carry 4370551.
  The 3210 GD7_21 has three processor options, including WD1 V16 with ROM6.
- For the 6110 NSE-3 v5.48, the 3 September 1999 MCU selects ROM4.
  The 8 September build has a different DSP upload attributed to ROM3.
  The emulator stops before booting that unsupported configuration.

### Flash, EEPROM and saves

- The [NOR catalogue](src/core/dct3_flash_catalogue.h) covers 58 IDs
  across Intel, Sharp, ST, AMD, Fujitsu and Atmel. A shared ID can
  need a part number to select the erase layout. For example, Sharp
  `00B00060@lrs1319` and `00B00060@lrs1321` place the small blocks at
  opposite ends of the chip.
- Handset firmware can program more parts than the original D3FP/1
  virtual cable, which has eight write algorithms. On 4 MiB phones the
  board's A21 wiring determines the physical erase and lock blocks.
  Raw backups stay in ascending CPU address order.
- Settings backups for the 2100, 3610, 5210 and 8855 now include the
  earlier parameter blocks and reserved blank banks.
- Serial EEPROMs on ten handset profiles now model page programming,
  busy polling and writes that finish after a warm reset. The 5190
  preserves all 8 KiB and still accepts 2 KiB and 4 KiB saves.
- The browser saves settings when a NOR write or erase finishes,
  including the last word of a write. A blank partition leaves the
  previous save intact.
- **Keep your handset files and SIM saves when upgrading.** Machine
  snapshots now use format 20. Start a fresh session from saved data if
  an older snapshot no longer loads. To resume a DSP snapshot, use the
  same clock source and ratio.

### MBUS and flash tracing

- The 2100 once again sends all three MBUS startup broadcasts. The
  serial bridge waits for the host to release the line before it
  delivers the first reply byte.
- The built-in MBUS client sends the final acknowledgement and keeps
  UI settings by default. `REPROVISION=with-ui-reset` requests defaults
  after successful readback. A timeout does not repeat the writes.
- Native `FLASHLOG` tracing now covers the entire fitted flash, including
  settings above address `0x400000` on 4 MiB boards.

### Timing and network registration

- The Sharp and Intel 8210 presets use measured timings for code running
  in flash and SRAM. The Intel 6110 preset uses measured SRAM and
  peripheral timings. Flash execution on the 6110 remains unmeasured.
- Timer comparisons take effect after the processor writes the register.
  The three measured presets finish the following instruction before
  taking a fast interrupt. The CCONT power controller keeps both bytes
  of a measurement consistent if an accessory changes between reads.
- The 5510 NPM-5 v3.50 and the measured 5210 A1 with v5.40 now receive
  background noise on vacant channels. This lets the firmware find the
  cell again after a settings reload.
- The strict 7110 radio check recognises the closed receiver during
  setup. It verifies that the NSE-5 v5.01 handset stays registered
  after release.

## Earlier releases

Dates use Perth time (UTC+8) and link to the public source revisions.

[Applications](#applications) · [Handset hardware](#handset-hardware) · [Handset identity](#handset-identity) · [SIM](#sim) · [GSM DSP](#gsm-dsp) · [Radio and network](#radio-and-network) · [Audio and music](#audio-and-music) · [Service ports](#service-ports) · [Internet relay](#internet-relay) · [Diagnostics](#diagnostics)

### Applications

- [21 Dec 2026][c9b6370] · `make serve` starts the web server on
  localhost only.
- [16 Dec 2026][cdd965e] · The browser requests firmware
  when a handset boots. Brief touches now persist through the firmware's
  keypad scan.
- [16 Dec 2026][34e605e] · The browser exposes RF samples and
  the 5510 music board to the host page.
- [15 Dec 2026][58e308d] · The SDL application adds handset
  shells, battery profiles and power and radio controls. Battery level,
  charger state and signal strength can follow host inputs.
- [29 Jul 2026][f3afcf2] · Henri Lavikainen contributed the
  [Android 3410 port](android/README.md) in [PR #8](https://github.com/djr-747/nokia-dct3-emulator/pull/8).
  He wrote the JNI interface, LCD view and physical keypad mapping and
  tested the port on an HMD Terra M.

### Handset hardware

- [22 Dec 2026][ae58fee] · The ARM Timer0 divider now advances on 125 of
  every 128 clock pulses. Tests on a 6110 and two 8210s covered all 32
  compare phases. The activity timer keeps counting while its interrupt
  is masked. This change required a fresh machine snapshot.
- [21 Dec 2026][c9b6370] · The 3390 NPB-1 shares the 3310 handset shell
  and has its own settings and PCS 1900 radio profile. All 29 profiles
  registered on the local network.
- [21 Dec 2026][c9b6370] · The 8210 NSM-3 v5.21 uses ROM5. The 3210 NSE-8
  can use ROM6 with its external EEPROM and still defaults to ROM4.
  All models can run the supplied ARM reset program or a local 256-byte
  boot ROM.

#### Flash and EEPROM

- [16 Dec 2026][133f518] · A [factory settings manifest](tools/factory_eeprom.json)
  pairs each of the 28 profiles with a reference settings image. Ten
  profiles use compiled I²C images. The other 18 can load matching flash
  partitions. The reference images open at standby with blank greetings
  and no operator logo. [Browser migration](docs/factory-eeprom.md#existing-browser-saves)
  replaces recognised templates and clears known donor fields in used saves.
- [16 Dec 2026][133f518] · The 5110i and 5190 now address 4 KiB of EEPROM.
  The 6190 addresses 8 KiB. The former 2 KiB mapping aliased higher
  addresses onto low addresses.
- [15 Dec 2026][58e308d] · Incomplete MCU images caused the 5110i charging
  fault. An earlier importer lost the last 20 bytes of v5.53 or
  104 bytes of v5.51. Reassemble affected images from the original packages.

#### Display and keypad

- [21 Dec 2026][c9b6370] · On the 5510 QWERTY keyboard, **Shift** with
  the right-hand `+` key types `#`. **Shift** with the left-hand `*` key
  types `/`.
- [16 Dec 2026][da72cc5] · The 5210 display backlight now follows the keypad
  timer when it switches off.
- [16 Dec 2026][28edaa9] · The 2100 and 3610 LCD backlights now follow the
  keypad light output.

### Handset identity

- [16 Dec 2026][34e605e] · A browser host can supply a saved COBBA
  serial number for each model. The [browser](src/web/identity.c)
  checks it against the loaded settings before reusing it.
- [28 Nov 2026][c78fa34] · The [ROM6 provisioner](src/services/rom6_identity.c)
  recovers the COBBA serial number from a consistent full backup and
  sets the emulated registers before boot. Native and WebAssembly
  builds use the same checks. The native application also accepts
  explicit COBBA register values.

### SIM

- [16 Dec 2026][724d624] · The browser base station now directs paging and
  incoming SMS to the restored SIM. Previously a handset could register
  and then miss a call addressed to the default subscriber.
- [15 Dec 2026][58e308d] · Native and WebAssembly builds now share a
  [C implementation of the SIM](docs/native-sim.md) and exchange `.d3sim`
  files. The Android 3410 retains the card across handset restarts.

### GSM DSP

- [22 Dec 2026][ae58fee] · ARM and DSP firmware signal messages by
  writing the interrupt registers. Moving a queue pointer alone no
  longer raises an interrupt. ROM4, ROM5 and ROM6 use a common GSM
  frame counter that starts at power-on.

#### TI C54x core

- [15 Dec 2026][58e308d] · A new C11 [C54x interpreter](src/lib/c54/) runs
  both the GSM DSP in co-simulation and the 5510 music DSP. Each instance
  has its own registers, memory and clock. An idle core can wait for the
  next hardware event. The standard GUI build requires no profile training.

#### HLE v2

- [16 Dec 2026][133f518] · The 6210, 6250 and 7110 issue a DSP comparison
  during a factory reset. HLE v2 handles the case where the request
  establishes a mismatch. The MCU still checks the handset code.
- [15 Dec 2026][58e308d] · [HLE v2](docs/hle-dsp-v2-scope.md) became the
  default for standard ROM4 and ROM6 launches. The ARM firmware controls
  reset, code upload, shared memory and interrupts. HLE v2 implements
  the DSP operations as timed events inside that hardware interface.
- [29 Nov 2026][027552d] · Paired ROM4 and ROM6 traces established the
  transaction sequences used to design the event-driven DSP.

### Radio and network

#### Cell acquisition

- [22 Dec 2026][ae58fee] · On the 5130, changing gain during a
  synchronisation burst keeps the next receive block on schedule.
  The phone can retry and register.
- [16 Dec 2026][133f518] · On the 3210 a saved D2 network could lead to a
  watchdog reset after a failed channel probe. The ROM4 HLE search now
  measures both bands, returns ranked channels and accepts a retry.
  The regression test preserves the original SIM and network record.
- [16 Dec 2026][133f518] · A 6150 with fresh settings could miss the
  synchronisation burst. The first receive transfer now uses the ROM4
  lead. The 7110 also needed fewer attempts to acquire the cell.
- [16 Dec 2026][34e605e] · ROM4 HLE now scans both bands when the search
  request contains an empty channel list.
- [15 Dec 2026][58e308d] · The 8250 and 8290 completed cold registration in
  native co-simulation. This brought the [reference set](docs/MODELS.md)
  to 28 registered profiles, up from [26 on 28 November][c78fa34].

#### Calls, messages and data

- [16 Dec 2026][2301a43] · The browser interfaces expose network selection,
  the SIM provider name and Cell info as separate settings. Cell info
  uses broadcast messages.
- [16 Dec 2026][1ebc3fc] · The browser selects A5/1 by default and connects
  outgoing test calls to the audio source.
- [29 Nov 2026][2a04999] · The 3310 received local Cell Broadcast text.
  The 7110 followed a link through the native WAP gateway over A5/1.
- [29 Nov 2026][b048c0f] · Native co-simulation added A5/1. The 5110 completed
  encrypted registration, calls and SMS in both directions. The 7110
  and 3330 rendered WAP pages over circuit-switched data.

### Audio and music

- [16 Dec 2026][cdd965e] · The browser plays brief PCM bursts without waiting
  for the next key. The host page can supply a clip for each incoming call.
- [15 Dec 2026][58e308d] · The [5510](docs/5510-music.md) builds a writable
  music volume from user-supplied MU4 files and four included recordings.
  Tests covered stereo playback, interruption and resumption across calls,
  and FM.
- [15 Dec 2026][58e308d] · The native meters
  report the buzzer, earpiece and accessory outputs separately. The 5510
  stereo jack has left and right meters. The 8250 accepts the HDC-5 hook switch.
- [29 Nov 2026][dc85f57] · The 3310 recorded, saved and replayed local voice
  tags in native co-simulation.

### Service ports

- [21 Dec 2026][c9b6370] · The native emulator accepts a virtual flash
  cable on `FLASHPORT`. FBUS and MBUS also work over a serial port
  or pseudo-terminal.
- [15 Dec 2026][58e308d] · [FBUS](docs/fbus-uart.md) connects to a serial
  device or pseudo-terminal. The 3310 and 5510 startup tests read the
  firmware release and handset identity over that port.

### Internet relay

- [29 Nov 2026][b048c0f] · Two 3310s completed a relay call with independent
  A5/1 radio links, audio in both directions and normal release.
- [28 Nov 2026][c78fa34] · The [standalone relay](https://github.com/djr-747/nokia-dct3-relay)
  connected native emulators for calls and SMS. Each instance retained
  its own local cell.

### Diagnostics

- [15 Dec 2026][5a23a29] · The release check accepts a relay checkout reached
  through a symbolic link.
- [15 Dec 2026][c250486] · The isolated Python checks locate the Homebrew
  GSM codec on macOS.
- [15 Dec 2026][b0a8b58] · The SIM utility build applies the platform flags.

[ae58fee]: https://github.com/djr-747/nokia-dct3-emulator/commit/ae58feec1cb300faf0f791a245356e2a95f8409d
[c9b6370]: https://github.com/djr-747/nokia-dct3-emulator/commit/c9b637048025af2728791ce92e8ba9c2385a63cd
[133f518]: https://github.com/djr-747/nokia-dct3-emulator/commit/133f518b7c099d82ed15d1693c904ce34fe8da04
[da72cc5]: https://github.com/djr-747/nokia-dct3-emulator/commit/da72cc531fd5ebc73e99b8e7c77adbf42ccac48d
[28edaa9]: https://github.com/djr-747/nokia-dct3-emulator/commit/28edaa953253cb34b6c3772fbeea2477002a1f8e
[2301a43]: https://github.com/djr-747/nokia-dct3-emulator/commit/2301a43b3273514a86d1ee862b3560f1b0a3baf3
[1ebc3fc]: https://github.com/djr-747/nokia-dct3-emulator/commit/1ebc3fcf219e20b91a170e986ea54f79c91d93b1
[724d624]: https://github.com/djr-747/nokia-dct3-emulator/commit/724d6248c0a9be70e6d86eac03dc32a1368402d6
[cdd965e]: https://github.com/djr-747/nokia-dct3-emulator/commit/cdd965e1c2959f5459e1e366d976fb81f404eeb0
[34e605e]: https://github.com/djr-747/nokia-dct3-emulator/commit/34e605e6dee8f057a26e7a8ef82a72b9b5ece4f3
[58e308d]: https://github.com/djr-747/nokia-dct3-emulator/commit/58e308d134609b06a33964730fa399d6b0054a87
[b0a8b58]: https://github.com/djr-747/nokia-dct3-emulator/commit/b0a8b583459f4be5643509b8aa9a07fff82c0e83
[c250486]: https://github.com/djr-747/nokia-dct3-emulator/commit/c2504863f974e2fa1528ab0cf029c278b803ef8c
[5a23a29]: https://github.com/djr-747/nokia-dct3-emulator/commit/5a23a293773f531f3b3967c16fe5046536c4c95d
[c78fa34]: https://github.com/djr-747/nokia-dct3-emulator/commit/c78fa34af443b697b5016a570f9b734d7798ad40
[027552d]: https://github.com/djr-747/nokia-dct3-emulator/commit/027552dde0af8132c6e8594938e8ab66545f9a98
[dc85f57]: https://github.com/djr-747/nokia-dct3-emulator/commit/dc85f5727106cd0870bcba0216bb6b522d2204ad
[2a04999]: https://github.com/djr-747/nokia-dct3-emulator/commit/2a04999d65b08cd9ec6423cecaf5a37b51907154
[b048c0f]: https://github.com/djr-747/nokia-dct3-emulator/commit/b048c0fb806d21d34ba63eba87949ba797744b79
[f3afcf2]: https://github.com/djr-747/nokia-dct3-emulator/commit/f3afcf24b4a01b4909de99067916f1ece450ddd8
