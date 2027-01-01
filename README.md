# Nokia DCT3 Emulator

This emulator runs original Nokia DCT3 firmware. The native SDL app supports
**31 phones**, including the [Nokia 6090 car phone](docs/6090.md). The
browser supports the 30 handheld models. The emulator models the ARM MCU,
DSP, display, keypad, SIM and radio, so the phone's own firmware runs the
menus and handles calls and texts.

Start in a Git checkout with `make gui`, supply your [handset firmware and saved data](#firmware-and-dsp-images), then run `./run 3310 gui`. HLE v2 runs the ROM4 and ROM6 profiles without a separate GSM DSP dump. With matching DSP images, `./run 3310 gui cosim=1` executes the original TMS320C54x code.

## Changelog

### 2026-12-31

- **Nokia 6090 car phone.** Build with `make gui`, [prepare the NME-3
  5.13 A firmware and EEPROM](docs/6090.md), then run `./run 6090 gui`.
  Lift the handset to answer, switch to hands-free audio or turn off
  the ignition to start the shutdown timer. Fit a SIM in each reader
  and use Menu 4-2-7 to choose which one registers on the network.
- **Serial modem.** Add `MODEMPTY=1` to open the [RS-232 port](docs/6090.md#local-calls-and-modem).
  Use a terminal to make a 9,600 bit/s data call or send a fax to
  the local receiver.

Keep your EEPROM and SIM saves. [Create fresh native snapshots](CHANGELOG.md#upgrading)
after upgrading any model.

### 2026-12-30

- **Clock and alarm.** Switch the phone off with Power and leave
  the emulator open. The [alarm can start the handset](docs/board-profiles.md#clock-validity-and-power-on-cause)
  with the key released. The 6150 now stays on to ring.
- **Infrared.** [Exchange a contact](docs/irda.md) between the phone
  and a local peer on 14 handset profiles. Use the browser panel
  or a native serial port.
- **Radio and timing.** Channel searches include receiver noise.
  Native builds spend less time in repeated waits during startup,
  registration and paging.

See the [change log and upgrade notes](CHANGELOG.md#2026-12-30).
Keep your saved handset and SIM data and make fresh snapshots.

### 2026-12-27

- **Nokia 3395.** The 30th profile runs NPB-1BB v4.03 A on PCS 1900.
  It shares the 3310 handset shell and keeps its own 704 KiB settings
  partition. Native ROM6 and HLE v2 both reached standby on channel 586.
- **Nokia 5510.** Run the [MU4 controller](docs/5510-controller.md)
  from a local U301 MSP430 image. Add the U101 music DSP boot ROM
  to receive the serial boot table on the DSP. The original two-file
  setup still works with the high-level controller.
- **Board selection.** Choose a [board and fitted flash](docs/board-profiles.md)
  on native builds. The 8210 presets reproduce the measured Sharp
  ROM5 and Intel ROM6 configurations. The emulator now follows the
  MCU version pointer when it identifies firmware.

The [full change log](CHANGELOG.md#2026-12-27) covers NOR commands,
EEPROM timing, MBUS, recording and the move to snapshot format 20.
Keep your handset and SIM saves when upgrading.

### 2026-12-22

#### Rebuilding the MAD2 interrupt and timer model

We ran diagnostics in RAM on a **Nokia 6110** (ROM4) and two
**Nokia 8210s** (ROM5 and ROM6). We used the measurements to rebuild
how the emulator keeps time and passes interrupts between the ARM and
DSP. We then ran the same diagnostics in the emulator and compared
the handlers, register values and counter readings with the phones.

- **ARM and DSP messages.** Moving a queue pointer alone raised no
  interrupt on any of the phones. The emulator now delivers requests
  when firmware writes the interrupt registers in either direction.
  HLE v2 uses the same ARM notification.
- **GSM frame timing.** All three DSP ROMs now share one frame counter
  model that runs from power-on. Timer matches and incoming radio
  blocks can request interrupts independently. On the 5130, a gain
  adjustment during a synchronisation burst now leaves the next
  receive block on schedule, so the phone can retry and register.
- **ARM clocks.** The phones advanced the Timer0 divider on 125 of
  every 128 clock pulses. The emulator now reproduces that pattern
  and reaches all 32 divider phases in the compare tests. Acknowledging
  a match keeps the interrupt clear until the next match. The activity
  timer keeps counting while its interrupt is masked.
- **CPU use.** Removing duplicate timers and interrupt polling reduced
  host CPU time in native C54x runs on the 3310, 6110 and 8210. Some
  ROM4 firmware takes longer to register on the network.

**Upgrading.** The machine snapshot format has changed. Start a fresh
session with your existing [handset and SIM save files](#save-handset-and-sim-state).

### 2026-12-21

#### The GSM DSP in HLE v2

**HLE v2 runs inside the same emulated hardware boundary as the original GSM DSP ROM.** It models ROM4 and ROM6 behaviour as timed events on the handset’s radio, audio codec and serial hardware. The stock ARM firmware still starts the DSP, uploads code, accesses shared memory through the host port (HPI) and handles DSP interrupts.

Ask a 5510 for its identity over FBUS and you can follow the whole exchange. HLE v2 checks the serial frame and delivers the request through the MDI receive ring. The phone’s own firmware reads its stored IMEI and queues the reply in the MDI transmit ring. HLE v2 clocks the bytes back out to your serial client.

Run `./run 3310 gui` with your own handset firmware and persistent data. The handheld profiles use HLE v2 by default, without a separate GSM DSP ROM dump. Add `cosim=1` and matching DSP images to execute the original C54x instructions. The 5510’s separate MU4 music DSP runs its own firmware in both modes.

#### A new C54x interpreter

Both DSPs in the 5510 use the same [C11 interpreter](src/lib/c54), each with its own memory, registers and clock. During a call the baseband DSP can wait for the next hardware event while the music DSP keeps its own schedule. The emulator can advance an idle DSP to that event without injecting messages into the firmware’s queues. The standard SDL build needs no profile training.

#### Take a SIM from the desktop to the browser

Create a test card with **Shift+F9** in SDL. Save it as a `.d3sim` file and import it under **SIM cards** in the browser. Your contacts, stored texts and PIN settings travel with the card. Test profiles include Telstra and Optus with different identities and SIM Toolkit menus. The [native SIM guide](docs/native-sim.md) covers the standalone C library, legacy saves and command-line tools. Keep card files private. They are unencrypted.

#### Handsets, music and service tools

**All 29 handset profiles now register on the emulated network.** The [previous release](https://github.com/djr-747/nokia-dct3-emulator/tree/027552dde0af8132c6e8594938e8ab66545f9a98) registered 26 of its 28 profiles. The 8250 and 8290 now register, and this release adds the 3390. See the [per-model results](docs/MODELS.md) for the firmware tested and coverage of calls, speech and SMS.

- **Nokia 5510 keyboard.** On the QWERTY layout, use the right-hand `+` key for `+` and Shift with that key for `#`. The left-hand `*` key gives `/` with Shift. Tap or hold Shift. The firmware handles both keys in SDL and the browser. [Issue #17](https://github.com/djr-747/nokia-dct3-emulator/issues/17)
- **Browser startup.** [Run the emulator locally](#browser-build) with `make serve`. The server now listens on localhost only.
- **Nokia 3390.** The 3390 shares the 3310 shell in SDL and the browser. It has its own NPB-1 firmware, saved settings and PCS 1900 radio profile. Versions 7.13, 7.14 and 7.16 registered on channel 586 with HLE v2 and with ROM5 and ROM6 co-simulation.
- **DSP selection.** With ROM5 the 8210 NSM-3 v5.21 registered, made and received calls with speech, and sent and received texts on the local network. This firmware needs ROM5. The 3210 NSE-8 can now use ROM6 with its external EEPROM and still defaults to ROM4.
- **ARM reset.** All profiles run the included ARM reset program unless you supply your own 256-byte boot ROM.
- **Virtual flash cable.** Connect the separate ESP32 service tool to the native emulator over `FLASHPORT`. [Start a session with a full backup](#firmware-and-dsp-images).
- **Nokia 5510 music.** The phone, GSM DSP and MU4 music DSP can run together. Supply your own MU4 service files and the first launch builds a persistent library with four included Creative Commons tracks. Existing saves are preserved. Plug in stereo headphones with **Ctrl+F10**. Play a track, take a call and listen as playback resumes. [Set up the 5510](docs/5510-music.md)
- **FBUS alongside MBUS.** Attach a service tool to a serial port or PTY. Run `./run 5510 fbus` or `./run 3310 fbus` to read the firmware version, date, product type and IMEI directly from the running phone. Gammu and the independent client identified both phones in HLE v2 and co-simulation. [Connect a client](docs/fbus-uart.md)
- **Handsets and accessories.** SDL and the browser use 28 vector shells for the 29 handset profiles. Press **Shift+F8** in SDL to change the battery, power or radio settings. Host battery, power and Wi-Fi mirroring are off by default. The 8250 answers through the HDC-5 hook, and the 8890 receives paging and SMS.
- **5110i firmware import.** The WinTesla reader now preserves all three length bytes. Earlier imports could lose the last 20 bytes of v5.53 or 104 bytes of v5.51. Affected v5.53 phones could register and still miss a charger insertion. Reassemble affected flash images from the original packages.


#### How the phone finds a cell

In native co-simulation, the base station (BTS) owns the GSM air clock.
Its frame and timeslot schedule keeps advancing at the GSM rate as
emulated time passes, including while the handset is still searching for
a cell. The handset DSP has to find the frequency correction burst
(FCCH), decode the synchronization burst (SCH) and align its own timing.
Acquisition updates the handset's clock estimate. The BTS schedule stays
fixed, so a missed burst means waiting for the next one. On the 3310
and 3315, vacant channels now carry receiver noise. This prevents a
silent channel from being ranked as a strong signal after a missed burst.

Two native emulators running ROM4 or ROM6 co-sim can call and text each other
through a [DCT3 Internet relay](#internet-calls-and-sms).
Each emulator runs its own BTS. The authenticated relay carries signalling,
GSM full-rate speech and SMS, and can hold offline SMS for up to three days.

Coming from the July 2026 version? See the [upgrade notes](docs/upgrading-from-july-2026.md).

### 2026-11-29

- Added optional A5/1 radio ciphering for native DSP co-simulation. The
  stock 5110 v5.30 completes authentication, encrypted registration,
  release, incoming and outgoing calls, and both SMS directions.
- Verified native CSD and WAP through page rendering on the ROM4 7110 v5.01
  and ROM6 3330 v4.50. The 7110 replay uses A5/1 on the radio leg.
- Verified a Link call between two stock 3310 v5.79 handsets with
  independent A5/1 radio legs, reciprocal audio and normal release.
- Added native GSM Cell Broadcast for the 3310's **Cell info** display.
  With Cell info enabled, stock v5.79 shows the broadcast text below Telstra.
- Bundled the local WAP content gateway with the native emulator. A
  stock 7110 followed a link and rendered the origin page over A5/1 CSD.
- Enabled local voice-tag recording, saving, and playback on the
  stock 3310 v5.79 with native DSP co-simulation and an opted-in microphone.
- Recorded paired ROM4 and ROM6 co-sim traces and scoped the event-driven
  HLE DSP worker. [HLE DSP v2 scope](docs/hle-dsp-v2-scope.md)

## Screenshots

![Nokia 6090 at standby in SDL with ignition on, the handset SIM in use and the radio SIM loaded](docs/screenshots/nokia-6090-sdl-standby.png)

*6090 on the local network with ROM4 co-simulation. Both readers hold a SIM.
Only the handset SIM is registered.*

![Nokia 3310 showing Telstra standby in native SDL, with the ROM6 co-sim console open and the realtime factor reading 1.00×](docs/screenshots/nokia-3310-sdl-standby.png)

*3310 standby at 1.00× with the ROM6 co-sim console open.*

![Nokia 3410 display showing the WAP globe and Connecting progress bar](docs/screenshots/nokia-3410-wap-connecting.png)

*3410 starting a WAP connection.*

## Supported phones

The native GUI and trace program include all 31 profiles, grouped below
by default DSP ROM family. The [6090](docs/6090.md) runs in the native
programs only. It defaults to ROM4 C54x co-simulation. Use
`./run 6090 gui HLE_COLD_BOOT=1` for HLE v2.

### ROM4

3210, 5110, 5110i, 5130, 5190, 6090, 6110, 6130, 6150, 6190, 7110, 8810.

### ROM6

2100, 3310, 3315, 3330, 3350, 3390, 3395, 3410, 3610, 5210, 5510, 6210,
6250, 8210, 8250, 8290, 8850, 8855, 8890.

The DSP ROM family can vary with the firmware. Early 5110 and 6110
ROM3 variants remain unsupported. For the 6110 NSE-3 v5.48, use the
3 September 1999 MCU with ROM4. The 8 September MCU has a different
DSP upload. On the 8210 NSM-3, v5.21 supports ROM5 only. The first dual upload in the versions tested
was v5.27. Native registration worked with both ROM5 and ROM6 on the
8210 NSM-3 v5.31, 8290 NSB-7 v5.22, 8850 NSM-2 v5.31, 8890 NSB-6
v12.16 and the three 3390 versions above. The 3210 NSE-8 also registered
with ROM6 on v5.36 and v6.00.

The [model notes](docs/MODELS.md) cover model-specific firmware, features and
test results.

## What each DSP backend supports

The local GSM harness can fill a call with test audio and echo an outgoing
SMS back to the handset. The [Internet relay](#internet-calls-and-sms)
connects native emulators.

| DSP backend | GSM registration | Local calls | Local speech audio | Local SMS | Internet relay | WAP |
| --- | --- | --- | --- | --- | --- | --- |
| ROM4 co-sim | Yes | Incoming and outgoing | GSM speech with local audio fill or echo | Send, receive and local echo | Calls and SMS | CSD, verified on the 7110 |
| ROM5 co-sim | Yes | Incoming and outgoing on 8210 v5.21 | Speech in both call tests | Send and receive on 8210 v5.21 | Untested | Untested |
| ROM6 co-sim | Yes | Incoming and outgoing | GSM speech with local audio fill or echo | Send, receive and local echo | Calls and SMS | CSD, verified on the 3330 |
| ROM4 HLE v2 | Yes | Incoming and outgoing on 5110 and 6150 | Verified on selected profiles | Send and receive | Use native co-sim for relay tests | Coverage varies by firmware |
| ROM6 HLE v2 | Yes | Incoming and outgoing on 3310 and 5510 | Verified on selected profiles | Send and receive | Use native co-sim for relay tests | Coverage varies by firmware |

The [model notes](docs/MODELS.md) distinguish registration from audio,
accessory and call tests. HLE v2 models observed DSP behavior. Co-simulation
is the reference for instruction timing and unmodeled DSP commands.

## Build the SDL app

### Debian or Ubuntu

```sh
sudo apt-get install build-essential clang lld python3 pkg-config libsdl2-dev libssl-dev libgsm1
make gui
```

### macOS

Install the Xcode command-line tools and Homebrew first.

```sh
brew install make coreutils python sdl2 pkg-config openssl@3 libgsm
gmake gui
```

The firmware-free release check locates Homebrew's `libgsm` automatically.
For standalone Python audio and call tools on Apple Silicon, run this in
the same terminal first.

```sh
export DYLD_FALLBACK_LIBRARY_PATH="$(brew --prefix libgsm)/lib${DYLD_FALLBACK_LIBRARY_PATH:+:$DYLD_FALLBACK_LIBRARY_PATH}"
```

The build uses pkg-config to find OpenSSL. The ARM core and network libraries
are vendored. Linux is the tested native platform. On Windows, use WSL2 with
GUI and audio support. The Android build is untested for this release.

## Firmware and DSP images

The ARM starts at address zero on power-up and warm reset. To use
your own MAD reset page, place a 256-byte file at
`firmware/bootrom/bootrom.bin`. Otherwise the emulator runs the
[included ARM program](src/core/mad_reset.S). The same selection
applies to all profiles. See [Reset and execution](docs/architecture-3310.md#reset-and-execution).

Supply your own handset flash and keep it out of Git. Only co-simulation
requires GSM DSP images. The 5510 also needs its separate MU4 files for music.
Ten handheld models have built-in I²C EEPROM settings. For the other 20,
the launcher can pair a local settings partition with its matching flash.
See [Handset factory settings](docs/factory-eeprom.md) for image checks
and personal saves. The [6090 installer](docs/6090.md#start-the-radio)
prepares a separate 8 KiB D601 EEPROM for the radio.

The checkout has empty folders for all 31 models and three DSP ROM
families. Put handset images under
`firmware/<model>/<product-code>/v<version>/`. Here are some of the
launcher's default paths.

```text
firmware/
├── 3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls
├── 3395/NPB-1BB/v4.03/Nokia 3395 NPB-1BB v4.03 A.fls
├── 3410/NHM-2/v5.46/Nokia 3410 NHM-2 v5.46 (assembled).fls
├── 5110/NSE-1/v5.30/Nokia 5110 NSE-1 v5.30 A.fls
├── 6090/NME-3/v5.13/Nokia 6090 NME-3 v5.13 A.fls
├── 6110/NSE-3/v5.48/Nokia 6110 NSE-3 v5.48 A.fls
├── bootrom/bootrom.bin  (optional)
└── dsp/
    ├── rom4/
    │   ├── program.be16
    │   └── drom.txt
    ├── rom5/
    │   ├── program.be16
    │   └── drom.txt
    └── rom6/
        ├── program.be16
        └── drom.txt
```

The 3315 shares the 3310 v5.79 flash image. Keep its own NVRAM in
`firmware/3315/NHM-5/nvram/`.

On flash-backed phones such as the 3310, a full `.fls` contains the MCU
firmware, the PPM language pack and the EEPROM/NVRAM partition. If your
`.fls` contains only MCU and PPM, pass the matching NVRAM separately with
`EEPROM=`. The emulator loads it into the phone’s flash NVRAM partition.

Co-simulation needs two files from the DSP ROM family for your handset and
firmware. `program.be16` holds the DSP program ROM as big-endian 16-bit
words. `drom.txt` holds the matching DSP data ROM.

- **ROM4.** The program image contains page 0 only. The recovered ROM4
  program dump can be found online.
- **ROM5 and ROM6.** Extract program pages 0 and 1 from a handset in your
  possession. The emulator expects both pages in one `program.be16`,
  with page 0 first, and the matching `drom.txt` from the same ROM family.

For a standard firmware path, start with `./run 3310 gui`. To select HLE v2
explicitly with a custom handset image, use `HLE_COLD_BOOT=1` and `FW=`.
Keep the GSM DSP folders empty unless you have matching files. Explicit
image overrides still undergo validation. These examples use co-simulation.

```sh
DSP54_COSIM=1 ./run 3310 gui
DSP54_COSIM=1 ./run 3310 gui 'FW=/path/to/your/3310 image.fls'
DSP54_COSIM=1 EEPROM=/path/to/3310-nvram.bin ./run 3310 gui
```

To override the default DSP, select the program image explicitly. These
two native tests used a cell on channel 1 at −84 dBm. Both can stay in
search at −60 dBm.

```sh
./run 8210 gui COSIM=1 DSP54_IMAGE=firmware/dsp/rom5/program.be16 DSP54_RF_CELLS=1:-84
./run 3210 gui COSIM=1 DSP54_IMAGE=firmware/dsp/rom6/program.be16 DSP54_RF_CELLS=1:-84
```

The 5110 starts with the supplied I²C EEPROM defaults. Use `EE5110=` to
load your own dump.

```sh
EE5110=/absolute/path/to/your/5110-eeprom.bin DSP54_COSIM=1 ./run 5110 gui
```

Keep the NVRAM and audio calibration with the handset they came from. On the
5210, boot provisioning fills wholly erased audio records `0x0301` and
`0x0302` from verified 5210 defaults and preserves populated records. Audio
repair for the 8855 still needs validation.

For the [5510 music board](docs/5510-music.md), supply your own
`ResidentBoot.bin` and `FactoryNAND.pages.bin` for R060 or R061.
Use `./run 5510 music --verify` to check the files. The optional
`U301_MSP430.bin` and `maskrom.bin` enable the original
[controller and DSP boot ROM](docs/5510-controller.md).

The native 5510 GUI runs the GSM DSP on a parallel worker with a 64-grant
window. Its MU4 music DSP has a separate worker. Set `DSP54_EXEC=inline`
to run the GSM DSP on the MCU worker. Other models default to inline
execution. To try the parallel scheduler on a 3310, run

```sh
DSP54_COSIM=1 DSP54_EXEC=threaded DSP54_THREAD_SCHED=parallel \
DSP54_THREAD_WINDOW=64 ./run 3310 gui
```

**Connect the ESP32 service tool to a virtual phone.** Use the native
development build on a trusted machine. The cable listens on IPv4 loopback
without authentication only when you set `FLASHPORT`. Start with a flat,
full-size flash backup including the phone’s settings. For example, for
an 8210 NSM-3 v5.31 on Linux, run

```sh
make gui
./run fubu gui FW="/path/to/full-backup.fls" FLASHPORT=8210 FLASHWAIT=1
```

In a second terminal, from the separate [ESP32 service tool](https://github.com/djr-747/nokia-dct3-esp32-service-tool/blob/main/docs/native.md)
checkout, run

```sh
dist/linux/dct3 gui --port emu:8210
```

Select **Emulator** and **Detect**. Click **Run emulator** to boot the
backup.

**For the 4 MiB 3330 and 5510, clear LCD + lights before reading or
writing.** On the command line use `--no-lcd`. With the display enabled,
the tested client read the first 2 MiB twice on the 3330 NHM-6 v4.16
and 5510 NPM-5 v3.50, then stopped before writing. Discard those reads.
With the display off, both passed a full write, readback and restore.

To try a different firmware image, click **Open** and leave
**MCU + PPM** selected to preserve the settings. Click **Write**, check
the target and changed sectors, then confirm with **Write flash**.

The [tested client](https://github.com/djr-747/nokia-dct3-esp32-service-tool/blob/90f6c0b972aaf25737071fd969881847e4959b91/README.md#flash-catalogue)
writes Intel B3 and C3 top-boot parts over the virtual cable. The 8210
defaults to B3. With `FLASHASIC=A1 FLASHCHIP=00B00048`, the tool could
read and verify the 8210 v5.21 Sharp backup but could not write it.
Writing a 3210 requires an external programming voltage the cable cannot supply.

For a command-line check, use `dist/linux/dct3 status --port emu:8210`
and `dist/linux/dct3 emu-run --port emu:8210`. Use the same port in both
programs. The `emu:` connection needs no USB hardware.

`FLASHWAIT=1` holds the phone before boot. Reading the flash also leaves
it paused until you resume it. Writes change the emulated flash in memory.
Save a readback to keep changes. The original backup stays untouched.

`fubu` skips provisioning and preserves the phone’s saved security settings.
Use `./run 8210 gui` for normal HLE v2 startup. In a v5.31 test the named
profile registered, while forcing `HLE_COLD_BOOT=1` on the raw backup
stopped at DSP request `0x11` with or without the cable.

### Co-simulation console

Set `GUICOSIM=1` when starting native co-simulation. The console shows
receive and transmit spectra, waterfalls, GSM frame and timeslot numbers,
DSP state and host audio levels. It also has controls to page the handset
or send it a test SMS on the local BTS. Press **F6** to hide or show the panel.

```sh
DSP54_COSIM=1 GUICOSIM=1 ./run 3310 gui
```

### Save handset and SIM state

- **Flash NVRAM.** Press **F9** at standby. The default dump paths are
  `build/gui_dump.fls` and `build/gui_dump-nvram.bin`. Set
  `GUIDUMP=/path/to/prefix` to save elsewhere. Use `FW=` to load the whole
  flash dump or `EEPROM=` to load the NVRAM on its own.
- **I²C EEPROM.** Set `EE5110SAVE=/path/to/eeprom.bin` to save on exit.
  Load it next time with `EE5110=`.
- **Software SIM** — Open **SIM** or press **Shift+F9**. Create a card
  from Default, Telstra or Optus and use **Save As** to put a portable
  `.d3sim` in `firmware/sim/`. Use `SIM_IN=` and `SIM_OUT=` in scripts.
  Pass separate paths to migrate a legacy card or create a copy.
- **Browser** — Open **SIM cards** to save named cards in this browser,
  load them on another model or transfer a file with Import and Export.
  Keep a separate backup before clearing the site. Handset NVRAM is
  stored per firmware image. See the [SIM guide](docs/native-sim.md).

## Internet calls and SMS

The Internet link requires native ROM4 or ROM6 co-sim and an invite from a
relay operator. The [standalone relay server](https://github.com/djr-747/nokia-dct3-relay)
is available separately. Enroll each emulator in its own profile and keep
credentials and SMS journals out of Git.

```sh
python3 tools/gsm_link.py --help
python3 tools/gsm_link.py join
python3 tools/gsm_link.py run 3310 gui
```

Paste the operator's invite when `join` prompts for it. The launcher
keeps each device's SMS journal with its profile.

Wait for the GUI to show a connected link and extension, then wait for the
handset to register before calling or texting. Set `GUIMIC=1` to use the
host microphone. Set `GUIMIC_DEVICE` to choose an SDL capture device. Use a
headset if your microphone picks up the speaker.

The relay uses QUIC with ALPN `dct3-link/1`. It needs a reachable UDP port
and a certificate the client trusts. Background sleep/wake is currently
unavailable. The [SMS integration guide](docs/internet-link-sms-testing.md)
covers the local test setup and delivery checks.

The co-simulation GUI launcher enables A5/1 radio ciphering by default with
the built-in software SIM. Set `GSM_BTS_CIPHER=A5/0` to use clear radio mode.
The setting applies to the radio link between the handset and its
local BTS. QUIC/TLS protects each client-to-relay connection in either mode.

## Nokia 3310 voice tags

Launch native co-simulation with `GUIMIC=1` to use the host microphone
for local voice-tag recording.

```sh
GUIMIC=1 DSP54_COSIM=1 ./run 3310 gui
```

## Native WAP browsing

Set `WAPGW=1` when launching the native app to enable local WAP browsing.
The gateway uses Node.js and curl to fetch pages directly from their
origins and compile the replies locally. Set `WAPGW` to a URL to choose
a custom home page. With `WAPGW` unset, the built-in demo deck works offline.

## Browser build

Install Emscripten, Node.js and Python 3. Run these commands in a Git
checkout so the build can check its list of source files.

```sh
make WEB_FW= all
make serve
```

Open [localhost:8000](http://localhost:8000/) and load your flash image.
The server listens on `127.0.0.1` and makes any `.fls` files under
`firmware/` and `flash/` available to local users. Keep backups outside
those folders to load them through the file picker alone.

The default build uses HLE v2 with a local GSM cell. The browser module
contains no phone firmware or DSP images. Use native co-simulation for
Internet calls and SMS.

The main browser page can load EEPROM images, download NVRAM, merge it into
a new `.fls` and provision handset identity on supported models.

Open `/next/` for the clickable handset shells, LCD fullscreen and PNG
screenshots. On the 3410, choose a J2ME `.jar` under **Load a Java game**.
The phone reboots and the game appears under **Games → More games**.
A `.jad` is optional. The browser keeps the uploaded games in its library.

To try WAP on the 3410, open **Show developer tools** and choose **Send WAP
settings SMS**. Accept the settings on the handset, then open **Services →
Home** to dial the emulated CSD connection and view the built-in WAP page.
Send one settings SMS per boot.

To test a browser build with your own 3310 v5.79 flash, run
`python3 tools/check_web_radio.py /path/to/3310.fls` from the project root.
The test pages and answers the phone, checks uplink and earpiece audio,
then sends an SMS and reads it back from the saved SIM.

`make web-cosim` compiles C54x co-simulation to WebAssembly and expects both
ROM4 and ROM6 image pairs. It currently runs below realtime. Use SDL for
co-simulation at normal handset speed where the host can keep up.

## Tests and performance

The 3310 and 5110 are the reference phones for the automated native call,
SMS and audio tests.

Run `python3 tools/check_native_release.py` to build the GUI and both client
peers and run the firmware-free checks. The script selects `gmake` on macOS.
Run `make archcheck-public` to check component boundaries without firmware.

For `make test`, install Node.js and supply the three GSM DSP image pairs,
3310 NHM-5 v5.79 and 6150 NSM-1 v5.23. Add 5510 NPM-5 v3.50 to exercise
the printed keys and Shift in the Linux SDL app.

`make guard` includes `make test`. The Linux run also uses 5110 NSE-1
v5.30, 5130 NSK-1 v5.30, 6110 NSE-3 v5.48 and 6130 NSK-3 v5.61.

With the matching handset images, run `make guard-rom5` for the 8210
upload and ROM5 registration tests, or `make guard-3210-rom6` for the
3210 with external EEPROM.

- The [FBUS guide](docs/fbus-uart.md) covers startup checks, Gammu over
  a PTY and serial port setup at 115200 8N1. Use `./run 3310 gammu`
  or `./run 5510 gammu` with Gammu on your path.
- The [MBus guide](docs/mbus.md) covers connecting a handset service tool
  over a native serial port.
- The [SIM bridge guide](docs/sim-bridge-protocol.md) covers using a physical
  SIM through an ESP32 reader and probing it with `make simprobe`.
- The [forensics toolkit](docs/forensics-toolkit.md) covers the annotated
  disassembler, boot traces, RAM dumps and replay.

For a local call with real 3310 firmware, build `build/dct3_boot_trace` and
`build/dct3_link_peer` first. Use a fresh output directory outside Git for
the test credentials and captures.

```sh
tools/safe_run.sh --kind run --runtime 30m -- \
  python3 tools/link_acceptance.py --skip-pgo --only mo_call \
  --firmware /path/to/3310.fls --dsp-image /path/to/rom6-stitched.bin \
  --dsp-drom /path/to/rom6/drom.txt \
  --relay /path/to/relay/build/dct3_link_relayd \
  --relay-worker /path/to/relay/tools/gsm_link_storage_worker.py \
  --out /tmp/new-dct3-call-acceptance
```

Use `--list` for the other cases, `--binary` or `--peer` for alternate
builds, and `--media-dir` for acceptance probes. Incoming-call tests need
`stdbuf` (`gstdbuf` with Homebrew). The tests run a relay locally, so
Internet latency is outside their scope.

The audio probes are generated signals. To regenerate them, install the system
libgsm runtime (`libgsm1` on Debian/Ubuntu, `libgsm` with Homebrew) and use a
fresh output directory.

```sh
python3 tools/generate_test_audio.py --out /tmp/new-dct3-audio --seconds 24
```

The ordinary `gui` launcher runs the standard build from `make gui`.
Realtime pacing caps the guest clock at normal handset speed when the host
can keep up. The [PGO guide](PGO.md) covers optional developer profiling
and the separate `gui-pgo` scenario.

## Known issues

- **Internet calls.** Older 3310 builds could stall when the remote
  party answered immediately. The local relay tests now exercise this
  case. Internet latency and packet loss can also affect call setup.
- **8855.** The tested firmware image has erased audio calibration records
  and unusable call audio. A matching set of defaults is still needed for
  automatic repair. See the [model notes](docs/MODELS.md).
- **Browser co-sim.** The WebAssembly build runs below realtime. Use SDL
  for native co-simulation.
- **macOS.** Runtime testing is still pending.

## Acknowledgements

**Contributors**

**[Henri Lavikainen](https://github.com/djr-747/nokia-dct3-emulator/pull/8)**
contributed the [Android front end](android/README.md) for the Nokia 3410,
including the LCD view and HMD Terra M keypad mapping.

Thanks to [retrohack.eu](https://retrohack.eu/) for the Nokia 5510 U301 MSP430 firmware and U101 music DSP boot ROM.

**Source code used**

*Currently used*

- **Vicki Pfau and the mGBA team** wrote the [ARM7TDMI core](third_party/mgba-arm/)
  we adapted for big-endian operation.
- [libgsm](third_party/gsm610/) by **Jutta Degener** and **Carsten Bormann**
  encodes and decodes GSM full-rate speech.
- The native GUI loads images with **Sean Barrett’s** [stb_image](third_party/stb/).
- The handset link uses [quicly](third_party/quicly/) by **Fastly and Kazuho Oku**
  and [picotls](third_party/picotls/) by **DeNA and Kazuho Oku**.
  quicly uses [khash](third_party/klib/) by **Attractive Chaos**.
- The link reads JSON messages with [jsmn](third_party/jsmn/) by **Serge A. Zaitsev**.

*Previously used*

- Earlier versions ran DSP code with the [QEMU Calypso interpreter](https://github.com/bbaranoff/qemu/blob/main/hw/arm/calypso/calypso_c54x.c)
  by **bbaranoff and the QEMU Calypso team**. Our [C54x interpreter](src/lib/c54/)
  replaced it.
- Our [native SIM library](docs/native-sim.md) replaced
  [swSIM](https://github.com/tomasz-lisowski/swsim) and
  [swICC](https://github.com/tomasz-lisowski/swicc) by **Tomasz Lisowski**.

**References and acknowledgements**

- **[Project Blacksphere](https://web.archive.org/web/20160119id_/http://nokix.sourceforge.net/help/blacksphere/sub_400credits.htm)**
  published **AlexD’s** [MAD ARM boot ROM disassembly](https://web.archive.org/web/20160119id_/http://nokix.sourceforge.net/help/blacksphere/sub_100hardware/sub_arm/sub_bootrom.htm) with
  annotations by **wumpus**. The listing explains how the boot ROM sets up
  the bus and loads the secondary bootloader into shared RAM.
  Blacksphere credits **AlexD** and **TechTron** for DSP research,
  **Tomas** for FBUS, MBUS and EEPROM documentation, and **Peter Hanzel**
  for sharing reverse engineering details and decompiled code for the 5510.
- **[g3gg0](https://www.g3gg0.de/projects/) (Georg Hofstetter)** and the
  **[MADos team](https://github.com/g3gg0/mados)** wrote the
  flash, power and MBUS drivers we used as references. g3gg0 brought
  [wumpus’s DSP block definitions](https://github.com/g3gg0/mados/blob/master/hw/dspblocks.c#L24-L29)
  into MADos.
- The **[NokiX](https://sourceforge.net/projects/nokix/)** project credits
  Arkadiusz Wahlig (`[Yak]`), Kamil Klimek (Naresh), cieszak and druidbartek.
  Our [REXX runner](tools/nokix/README.md) executes the community’s
  `LOCATE` macros to [find firmware symbols](tools/symbols/README.md).
  The macros credit **mestrini** for extending phone support and
  **g3gg0** for search patterns from G3n0lite 2.0.
- **[OsmocomBB](https://github.com/osmocom/osmocom-bb/blob/master/src/target/firmware/include/calypso/dsp_api.h)**
  showed how the ARM and DSP exchange commands through shared memory
  on TI Calypso.
- **[gnokii](https://www.gnokii.org/)** documented Nokia’s FBUS messages.
  We tested handset identification with **Gammu** and used its
  [dct3trac dictionary](https://github.com/gammu/gammu/blob/master/gammu/depend/nokia/dct3trac/nhm5_587.txt)
  to name events in 3310 firmware traces.
- **[Gareth Davidson (bitplane)](https://github.com/bitplane/nokia-dct3-re)**
  documented the 3210’s DSP messages and network registration in MAME.
  His research guided the original ROM4 HLE. His findings on the
  3210’s external EEPROM also informed our provisioning code.
- **[Jumar Macato](https://github.com/jmacato)** documented registration,
  incoming calls and SMS. We used his work as a reference for the original
  ROM6 HLE.

The native launcher and browser now use HLE v2.

## Licensing

Project code retains GPLv2 with the owner-granted OpenSSL exception. The
compatibility review for the combined native binary remains open. Upstream
licences are under `third_party/`. The [asset notices](ASSET-NOTICES.md) cover
the handset artwork and screenshots.
