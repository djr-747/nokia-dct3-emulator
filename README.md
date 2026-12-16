# Nokia DCT3 Emulator

This emulator runs original Nokia DCT3 firmware and has profiles for 28
handsets. It emulates the ARM MCU, DSP, display, keypad, SIM and radio, so
the phone's own firmware runs the menus and handles calls and texts. Run it
in the native SDL app or in your browser.

Start with `make gui`, supply your [handset firmware and saved data](#firmware-and-dsp-images), then run `./run 3310 gui`. HLE v2 runs the ROM4 and ROM6 profiles without a separate GSM DSP dump. With matching DSP images, `./run 3310 gui cosim=1` executes the original TMS320C54x code.

## What’s changed since 29 November 2026

### The GSM DSP in HLE v2

**HLE v2 runs inside the same emulated hardware boundary as the original GSM DSP ROM.** It models ROM4 and ROM6 behaviour as timed events on the handset’s radio, audio codec and serial hardware. The stock ARM firmware still starts the DSP, uploads code, accesses shared memory through the host port (HPI) and handles DSP interrupts.

Ask a 5510 for its identity over FBUS and you can follow the whole exchange. HLE v2 checks the serial frame and delivers the request through the MDI receive ring. The phone’s own firmware reads its stored IMEI and queues the reply in the MDI transmit ring. HLE v2 clocks the bytes back out to your serial client.

Run `./run 3310 gui` with your own handset firmware and persistent data. The standard profiles use HLE v2 by default, without a separate GSM DSP ROM dump. Add `cosim=1` and matching DSP images to execute the original C54x instructions. The 5510’s separate MU4 music DSP runs its own firmware in both modes.

### A new C54x interpreter

Both DSPs in the 5510 use the same [C11 interpreter](src/lib/c54), each with its own memory, registers and clock. During a call the baseband DSP can wait for the next hardware event while the music DSP keeps its own schedule. The emulator can advance an idle DSP to that event without injecting messages into the firmware’s queues. The standard SDL build needs no profile training.

### Take a SIM from the desktop to the browser

Create a test card with **Shift+F9** in SDL. Save it as a `.d3sim` file and import it under **SIM cards** in the browser. Your contacts, stored texts and PIN settings travel with the card. Test profiles include Telstra and Optus with different identities and SIM Toolkit menus. The [native SIM guide](docs/native-sim.md) covers the standalone C library, legacy saves and command-line tools. Keep card files private. They are unencrypted.

### Handsets, music and service tools

The [previous release](https://github.com/djr-747/nokia-dct3-emulator/tree/027552dde0af8132c6e8594938e8ab66545f9a98) registered 26 of the 28 handset profiles. **All 28 now register** on the emulated network, including the 8250 and 8290. Every reference handset completed a cold start with A5/1 enabled and zero resets in native DSP co-simulation. Call audio and other features have their own [per-model results](docs/MODELS.md).

- **Nokia 5510 music.** The phone, GSM DSP and MU4 music DSP can run together. Supply your own MU4 service files and the first launch builds a persistent library with four included Creative Commons tracks. Existing saves are preserved. Plug in stereo headphones with **Ctrl+F10**. Play a track, take a call and listen as playback resumes. [Set up the 5510](docs/5510-music.md)
- **FBUS alongside MBUS.** Attach a service tool to a serial port or PTY. Run `./run 5510 fbus` or `./run 3310 fbus` to read the firmware version, date, product type and IMEI directly from the running phone. Gammu and the independent client identified both phones in HLE v2 and co-simulation. [Connect a client](docs/fbus-uart.md)
- **Handsets and accessories.** All 28 models have vector shells for SDL and the web. Press **Shift+F8** in SDL to change the battery, power or radio settings. Host battery, power and Wi-Fi mirroring are off by default. The 8250 answers through the HDC-5 hook, and the 8890 receives paging and SMS.
- **5110i firmware import.** The WinTesla reader now preserves all three length bytes. Earlier imports could lose the last 20 bytes of v5.53 or 104 bytes of v5.51. Affected v5.53 phones could register and still miss a charger insertion. Reassemble affected flash images from the original packages.


### How the phone finds a cell

In native co-simulation, the base station (BTS) owns the GSM air clock.
Its frame and timeslot schedule keeps advancing at the GSM rate as
emulated time passes, including while the handset is still searching for
a cell. The handset DSP has to find the frequency correction burst
(FCCH), decode the synchronization burst (SCH) and align its own timing.
Acquisition updates the handset's clock estimate. The BTS schedule stays
fixed, so a missed burst means waiting for the next one.

Two native emulators running ROM4 or ROM6 co-sim can call and text each other
through a [DCT3 Internet relay](#internet-calls-and-sms).
Each emulator runs its own BTS. The authenticated relay carries signalling,
GSM full-rate speech and SMS, and can hold offline SMS for up to three days.

Coming from the July 2026 version? See the [upgrade notes](docs/upgrading-from-july-2026.md).

## Earlier changes

### 2026-11-29

- Added optional A5/1 radio ciphering for native DSP co-simulation. The
  stock 5110 v5.30 completes authentication, encrypted registration,
  release, incoming and outgoing calls, and both SMS directions.
- Verified native CSD and WAP through page rendering on the ROM4 7110 v5.01
  and ROM6 3330 v4.50. The 7110 replay uses A5/1 on the radio leg.
- Verified a Link call between two stock 3310 v5.79 handsets with
  independent A5/1 radio legs, reciprocal audio and normal release.
- Added native GSM Cell Broadcast for the 3310's **Cell info** display.
  With Cell info enabled, stock v5.79 shows `retro-phone` below Telstra.
- Bundled the local WAP content gateway with the native emulator. A
  stock 7110 followed a link and rendered the origin page over A5/1 CSD.
- Enabled local voice-tag recording, saving, and playback on the
  stock 3310 v5.79 with native DSP co-simulation and an opted-in microphone.
- Recorded paired ROM4 and ROM6 co-sim traces and scoped the event-driven
  HLE DSP worker. [HLE DSP v2 scope](docs/hle-dsp-v2-scope.md)

## Screenshots

![Nokia 3310 showing Telstra standby in native SDL, with the ROM6 co-sim console open and the realtime factor reading 1.00×](docs/screenshots/nokia-3310-sdl-standby.png)

*3310 standby at 1.00× with the ROM6 co-sim console open.*

![Nokia 3410 display showing the WAP globe and Connecting progress bar](docs/screenshots/nokia-3410-wap-connecting.png)

*3410 starting a WAP connection.*

## Supported phones

These groups show the default DSP ROM family for each handset profile.

### ROM4

3210, 5110, 5110i, 5130, 5190, 6110, 6130, 6150, 6190, 7110, 8810.

### ROM6

2100, 3310, 3315, 3330, 3350, 3410, 3610, 5210, 5510, 6210, 6250, 8210,
8250, 8290, 8850, 8855, 8890.

The DSP ROM family can vary with the handset firmware. The 5110 has early
ROM3 and later ROM4 firmware. The 6110 can also use either family. The 8210
has ROM5 and ROM6 variants. ROM3 and ROM5 are outside this project's test
coverage and compatibility claims. The model profiles and DSP image catalog
already distinguish them for future support.

The [model notes](docs/MODELS.md) cover model-specific firmware, features and
test results.

## What each DSP backend supports

The local GSM harness can fill a call with test audio and echo an outgoing
SMS back to the handset. The [Internet relay](#internet-calls-and-sms)
connects native emulators.

| DSP backend | GSM registration | Local calls | Local speech audio | Local SMS | Internet relay | WAP |
| --- | --- | --- | --- | --- | --- | --- |
| ROM4 co-sim | Yes | Incoming and outgoing | GSM speech with local audio fill or echo | Send, receive and local echo | Calls and SMS | CSD, verified on the 7110 |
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

Supply your own handset flash and keep it out of Git. Only co-simulation
requires GSM DSP images. The 5510 also needs its separate MU4 files for music.
The ten phones with I²C EEPROMs have built-in factory settings. For the
other 18, the launcher can pair a local settings partition with its
matching flash. See [Handset factory settings](docs/factory-eeprom.md)
for the model list, image checks and how to keep a personal save.

The checkout has empty firmware folders for all 28 models and both DSP ROM
families. Put handset images under
`firmware/<model>/<product-code>/v<version>/`. Here are some of the
launcher's default paths.

```text
firmware/
├── 3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls
├── 3410/NHM-2/v5.46/Nokia 3410 NHM-2 v5.46 (assembled).fls
├── 5110/NSE-1/v5.30/Nokia 5110 NSE-1 v5.30 A.fls
├── 6110/NSE-3/v5.48/Nokia 6110 NSE-3 v5.48 A.fls
└── dsp/
    ├── rom4/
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
- **ROM6.** Extract program pages 0 and 1 from a handset in your
  possession. The emulator expects both pages in one `program.be16`,
  with page 0 first, and the matching ROM6 `drom.txt`.

For a standard firmware path, start with `./run 3310 gui`. To select HLE v2
explicitly with a custom handset image, use `HLE_COLD_BOOT=1` and `FW=`.
Keep the GSM DSP folders empty unless you have matching files. Explicit
image overrides still undergo validation. These examples use co-simulation.

```sh
DSP54_COSIM=1 ./run 3310 gui
DSP54_COSIM=1 ./run 3310 gui 'FW=/path/to/your/3310 image.fls'
DSP54_COSIM=1 EEPROM=/path/to/3310-nvram.bin ./run 3310 gui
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

The native 5510 GUI runs the GSM DSP on a parallel worker with a 64-grant
window. Its MU4 music DSP has a separate worker. Set `DSP54_EXEC=inline`
to run the GSM DSP on the MCU worker. Other models default to inline
execution. To try the parallel scheduler on a 3310, run

```sh
DSP54_COSIM=1 DSP54_EXEC=threaded DSP54_THREAD_SCHED=parallel \
DSP54_THREAD_WINDOW=64 ./run 3310 gui
```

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

Install Emscripten and Node.js, then run these commands.

```sh
make WEB_FW= all
make serve
```

Open the served URL and load your flash image in the browser. The default
build uses HLE v2 with a local GSM cell. The browser module contains no
phone firmware or DSP images. Use native co-simulation for Internet calls
and SMS.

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
Full `make test` needs the DSP images. Run `make archcheck-public` to check
component boundaries without firmware.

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

- **Jumar Macato** — direct contributor. His phone-side DSP reference
  and event-driven DSP work informed the emulator's HLE implementation,
  including GSM registration, SMS and incoming calls. [jmacato](https://github.com/jmacato)
- **bbaranoff and the QEMU Calypso project** — earlier versions used their
  DSP interpreter. The current baseband and music DSPs share an independently
  implemented [C54x core](src/lib/c54/).

## Licensing

Project code retains GPLv2 with the owner-granted OpenSSL exception. The
compatibility review for the combined native binary remains open. Upstream
licences are under `third_party/`. The [asset notices](ASSET-NOTICES.md) cover
the handset artwork and screenshots.
