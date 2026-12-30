# Keypad and audio controller on the Nokia 5510

The music board scans the keyboard and the switches in the audio sockets.
It reports changes to the handset on the accessory serial link. In the
opposite direction it receives commands from the handset and passes player
and radio requests to the audio DSP. The controller also releases that DSP
from reset and sends its first program.

This chapter covers NPM-5 v3.50 with MU4 R060 and R061. The [music and
storage guide](5510-music.md) describes how to prepare the board and add
tracks. The optional controller program and DSP mask ROM are separate from
the handset flash and the MU4 disk images.

## Controller selection

Keep the resident and factory files for the same MU4 revision together.
The default revision directory is `firmware/5510/NPM-5/dsp/mu4/R061/`.

| Additional files | U301 controller | U101 audio DSP startup |
| --- | --- | --- |
| None | High-level emulation (HLE) | Load the resident program from `ResidentBoot.bin` |
| `U301_MSP430.bin` | Run the MSP430 program | Receive the serial boot table, then execute its loader |
| `U301_MSP430.bin` and `maskrom.bin` | Run the MSP430 program | Execute the DSP mask ROM to receive the serial boot table |

Both controller paths run the U101 program on the C54x interpreter.
The baseband DSP has its own firmware and execution settings. Selecting
high-level emulation for one device leaves the other devices independent.

### Native

The loader looks for the optional files in the revision directory and
then in its parent for R060 or R061. For files shared by both revisions,
place `U301_MSP430.bin` and `maskrom.bin` in
`firmware/5510/NPM-5/dsp/mu4/`. Run `./run 5510 music --verify` to check
the installed images. To keep these files elsewhere, give their paths
on the command line.

```sh
./run 5510 gui MU4_MSP430=/path/to/U301_MSP430.bin MU4_MASKROM=/path/to/maskrom.bin
./run 5510 gui MU4_MSP430=/path/to/U301_MSP430.bin MU4_MASKROM=
./run 5510 gui MU4_MSP430=
```

An empty `MU4_MASKROM` selects the serial handoff. An empty `MU4_MSP430`
selects HLE. An empty `MU4_DIR` disconnects the entire music board.
The startup message identifies the selected controller and DSP boot path.
A supplied image with an unexpected size or digest stops the load.
A mask ROM requires the controller program.

### Browser

In a build with MU4 support, select `ResidentBoot.bin` and
`FactoryNAND.pages.bin` together. Include the controller program and,
optionally, the DSP mask ROM in the same selection. Selecting only the
original pair again restores HLE. The files are checked before installation.

## Audio sockets

Press the corresponding button in the native handset panel or change its
checkbox in the browser. The three switches operate independently.

| Socket | Native key | Effect |
| --- | --- | --- |
| Mono headset | F10 | Connect the HDC-5 microphone load to MA4 and operate the MU4 sense contact. Hold F11 for the headset button. |
| Stereo headphones | Ctrl+F10 | Connect both codec outputs and the FM antenna. Removing the plug silences playback and clears queued headphone audio. |
| Line input | Ctrl+F11 | Connect the external stereo source to the input selector. An open or undriven socket is silent. |

For a native start with plugs already inserted, pass
`AUDIO_ACCESSORY=headset,stereo,line-in` or any subset of these names.
Use `AUDIO_ACCESSORY=none` for empty sockets.

For a quick check, connect stereo headphones and open **Music → Radio**.
In NPM-5 v3.50 with R061, both controllers tuned to 87.5 MHz on a fresh
volume. Pulling the stereo plug displayed **Please connect headset**.
The FM tuner uses simulated stations.

For a line-level signal, set `MU4_LINE_WAV=/path/to/input.wav` or choose
**Line-in source** in the browser. Supply a 44.1 kHz stereo 16-bit PCM
WAV of up to 32 MiB. Connect the line-in plug separately. The source
loops while the plug is present and the controller selects the line input.
The codec still controls gain, bypass and mute. The file supplies samples
to the board without opening a host microphone.

### Record from the line socket

1. Connect stereo headphones and the line cable. Select a WAV as the
   source. A native example is
   `./run 5510 gui AUDIO_ACCESSORY=stereo,line-in MU4_LINE_WAV=/path/to/input.wav`.
2. Open **Music → Recorder** (8-3). The display reads **Recording via
   audio cable**. After a few seconds, choose **Stop**, then **Save**.
3. Enter a track name and artist. Wait for **Done**, remove the line
   cable and play the saved title with the stereo plug still connected.

The normal native GUI keeps recordings on the selected
[writable volume](5510-music.md). The browser keeps them in the current
tab across handset restarts. Reloading the page, installing a new factory
image or replacing the library clears the previous browser volume.

For a browser replay,
`tools/nav.mjs` accepts `--mu4 DIR`, `--mu4-msp430 FILE` and
`--mu4-maskrom FILE`. Add `--mu4-track FILE` for each local MP3 to
load into the temporary test volume. Use `--mu4-line-wav FILE` to drive the
line input. The actions `jack:mono=on`, `jack:stereo=on` and `jack:line=on`
connect plugs. Use `off` to remove one. The final `lineFrames` count
shows how many stereo frames the board took from that source.

## Operation

The [NPM-5 board profile](../src/models/5510/keymap.c) connects eight
P5 column lines to seven P1 row inputs through the keyboard contacts.
U301 reports 53 keys. Positions 47, 48 and 55 in the scan table produced
no press or release indication in the individual contact test.
The power key remains on the baseband. P2 senses the plugs. P6 selects
the audio input and controls DSP reset. The UART carries FBUS frames.
Timer_B and P4 shift the serial traffic to and from McBSP2 on U101.

A short closure can fall between scans. In an emulator test on each
board revision, the U301 program reported a press and release for
53 of 96 taps lasting 31 ms. It reported all 96 pairs at 50 ms.
The test repeated the 24 contacts used to set the clock and alarm,
with 251 ms between the start of each press. These timings apply
to the emulated controller with the DSP mask ROM.

### Power return

When the handset switches off, the real-time clock can continue on
battery power. An alarm starts both boards with the Power key
released. U301 starts its serial link again and loads U101. The
emulator keeps the NAND contents and the positions of the plug
contacts through this sequence.

With NPM-5 v3.50 and MU4 R060, the 07:44 alarm test reached Snooze
in the headless, SDL and browser runners. The firmware first cleared
the alarm and second indications, then the minute indication. See
[Clock validity and power-on cause](board-profiles.md#clock-validity-and-power-on-cause).

An alarm can also fall during shutdown while the supply is still
on. In this case NPM-5 v3.50 A acknowledged the minute and alarm
together and requested a software restart with reason 14. The
emulated baseband and U301 then started their clocks together.
The PA2 interrupt mask survived the reset. The first write that
enabled reception started the serial receiver. U301 repeated its
initial message after the first attempt passed unheard.

The 5510 shutdown-alarm test used the same 07:43 clock setting
and 07:44 alarm with MU4 R060. It delayed the menu sequence until
the alarm fell between release of Power and the end of shutdown.
The headless, SDL and browser runners each reached Snooze with
one software restart and continuous power. The browser test also
checked for sound after the restart.

### Controller and DSP

The [classic MSP430 interpreter](../src/lib/msp430/) implements the 27
instructions of the 16-bit core, including packed decimal addition. It
decodes the first word without reading the extension words or touching
peripherals. The [F135 device](../src/hw/msp430/) schedules interrupts,
timers, watchdog and UART progress while the CPU sleeps. The board supplies
a nominal 7.8336 MHz clock inferred from the UART divider and a 32,768 Hz
crystal. The model does not reproduce oscillator drift or analog startup.
It covers the peripherals needed by this controller. The 16 KiB image
contains the main program region only. Running it does not establish the
exact silicon variant or the provenance of the dump.

U301 can start sending before the baseband serial receiver is enabled.
The receiver ignores traffic until the first receive enable. If a frame
is missed, U301 sends its own retry. Later interrupt masking leaves a
transfer in progress.

For the serial startup path, U301 sends a 528-byte boot table with two
records. The first-stage program reads the starting row from NAND and
loads the resident code one page at a time. The NAND interface continues
within a 32-page block and accepts a new read at the next block boundary.
With the mask ROM absent, the board decodes the same table and hands
execution to the loaded DSP program.

The [high-level controller](../src/dsp/c54x/mu4/hle.c) answers the
handset's plug query locally. It waits 30 ms for a stable switch reading,
based on measurements of 29–34 ms with the firmware controller. The
headphone mute follows the contact immediately. The reply reports the
audio mode, mono, stereo, line and USB states, followed by two media
bytes. USB remains disconnected.

### Input selection

The plug contacts tell the handset which accessories are present.
Two separate signals from U301 select the analogue source that U602
passes to the codec. In particular, plugging in a line cable leaves
the current input selected until the handset requests a change.

| P6.1 (ADC_SEL2) | P6.0 (ADC_SEL1) | Codec input |
| --- | --- | --- |
| 0 | 0 | Line socket |
| 0 | 1 | FM tuner |
| 1 | 0 | Handset earpiece signal on both channels |
| 1 | 1 | Invalid selection, modelled as silence |

At startup U301 selects the handset. The fallback follows the same
switch sequence. On command `2B`, mode 0 selects the handset, mode 1
uses the last media status and mode 2 disconnects the input. U301
acknowledges modes 0 and 1 locally and forwards the change to U101.
Mode 2 waits for the DSP result. With argument 1, commands `39` and
`3A` select FM. With argument 0, `39` selects line-in and `3A`
disconnects it. Commands `40` and `42` select line-in until the DSP
returns `68` or `6A`, respectively.

U101 appends a trailing sync byte on McBSP2. Controller transmissions
end with the checksum or the two-word acknowledgement. The fallback
models these different frame lengths. Its retry timing and recovery
from a cancelled fade remain approximations.

## Checks

`make msp430-test mu4-controller-test` uses generated instructions and
synthetic hardware inputs. `make msp430-exhaustive` checks every valid
pair of packed decimal words with both carry inputs. The optional
`make mu4-msp430-test` target uses the same image search in the selected
revision directory and its parent. To use a different set of files, pass
the paths explicitly.

```sh
make mu4-msp430-test MU4_TEST_DIR=firmware/5510/NPM-5/dsp/mu4/R061 \
    MU4_MSP430=/path/to/U301_MSP430.bin MU4_MASKROM=/path/to/maskrom.bin
```

The test creates a temporary volume with separate left and right test
tones. It checks all 56 matrix positions, a Shift combination, socket
changes, command replies and 44,100 stereo frames from each of the
player and the line input. A separate run starts from an empty factory
volume, records 426 Hz on the left and 787 Hz on the right, and saves
the track. A fresh board reopens the volume without a line source.
Both frequencies returned on their original channels with R060 and R061
using U301 and the fallback. The test prints host CPU seconds per
emulated second for the board alone. The measurement excludes the
handset and display.
