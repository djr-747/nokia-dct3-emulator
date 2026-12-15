# Music on the Nokia 5510

For **NPM-5 v3.50** with **MU4 R061** (default) or R060.

## First boot

Install your own handset firmware and build the native GUI as described
in the [README](../README.md). For the music board, use these two files
from the **flash** directory of your Nokia 5510 DSP Repair Tool.

| File | Purpose |
| --- | --- |
| `initdisk_R060.a00` | Original installer for both music board revisions |
| `InitData_R061.a00` | R061 music DSP boot code and overlays |

Put both files in `firmware/5510/NPM-5/dsp/mu4/` and launch the phone.

```sh
./run 5510 gui
```

The launcher checks the local files, runs the original installer and
creates a library with [four Creative Commons recordings](../assets/5510/CREDITS.md).
The first launch can take a minute. Subsequent launches reopen the save.
This works offline with the native build tools and Python 3. The included
tracks need no audio encoder. Nokia service files, generated NAND and
personal music stay on your computer.

**Press Ctrl+F10** to plug in the stereo headphones. Open **Music → Music
player** to play, or **Music → Track list** to pick a song. Plain **F10**
selects a mono accessory. Use **=** and **−** for volume and **Backspace**
for C/Back.

If the service files are already elsewhere, you can skip copying them.
Give the launcher the path to the folder that contains the two files.

```sh
./run 5510 music "/path/to/flash"
./run 5510 music --verify
./run 5510 gui cosim=1
```

The normal GUI uses HLE v2 for the GSM DSP. `cosim=1` runs the GSM DSP
firmware with your ROM6 images. Both modes run the music DSP firmware.

The native player starts with 80 ms of stereo audio buffered. For the
first 30 seconds it aims to keep 180 ms in reserve. During longer songs
that target rises by 1 ms per second to 290 ms to cover brief host
slowdowns. You may hear a short delay after a track change. Unplugging
the headphones clears the queue immediately.

## Browser setup

The stock 5510 needs its music board to stay on, even for calls or SMS.
Run the setup above once, then open the emulator over HTTPS or localhost.
In **Firmware → 5510 music board**, select **both** of these files from
`firmware/5510/NPM-5/dsp/mu4/R061/` in one selection.

- `ResidentBoot.bin`
- `FactoryNAND.pages.bin`

Choose the 5510 handset image. If the 5510 was already selected, it
restarts when the pair passes SHA-256 and SHA-1 verification. The files
stay in the tab and are reused on reboot. Reloading the page clears them.
R060 works with its own matching factory image.

### Browser music libraries

The hosted Retro Phone interface provides **Add MP3s** and **Demo mix**
under the 5510. Music is scoped to the current tab. Adding tracks restarts
the phone, inserts the stereo headphones and presses the Music player key
after registration. Use **Player** or F7 and the phone's own options to
control playback. The track count opens the library and free-space view.

For a custom host, call `DCT3Mu4.readTrack(file)` on each selected MP3,
await `DCT3Mu4.setTracks(dct3.mod, tracks)`, then call `dct3.reboot()`
and `dct3.setStereoHeadphones(true)`. Enable Sound from a user gesture.
An empty array restores the verified factory volume. Reading and rebuilding
the library uses local File objects. No music is sent to a server.
The source distribution contains no phone firmware or MU4 service files.

Use MPEG-1 Layer III audio, preferably 44.1 kHz stereo at 128 kbps.
The importer removes container tags, preserves the compressed frames and
writes NPM-5 track metadata, both FAT12 tables and the directory on a
copy of the verified R060 or R061 factory volume. A file named
`Artist - Title.mp3` overrides the title and artist tags. One allocation
unit and one directory entry are reserved for the phone's track list.
Use the native importer for conversion from other formats or a persistent
library. Keep saved music NANDs separate from the factory files.

The emulated U101 and stereo codec drive the browser's 44.1 kHz output.
On a slow browser, the output queue can extend matching sections of stereo
audio to avoid gaps while retaining pitch. The emulated clocks stay fixed.
A slow device may still struggle to play continuously.

## Existing library

Your save lives under `$XDG_STATE_HOME/nokia-dct3-emu/5510/R061/`, or
`~/.local/state/nokia-dct3-emu/5510/R061/` by default. The launcher
preserves an existing library, even one with no tracks. To hear the
included songs without changing that library, use `./run 5510 gui music=mix`.

| Launch option | Writable file |
| --- | --- |
| Default | `music-nand.pages.bin` |
| `music=mix` | `four-tracks.pages.bin` in the same profile |
| `music=demo` | `stereo-demo-fat12.pages.bin` with a two-second stereo tone, requires LAME |
| `MU4_STATE=/path/to/save` | Your chosen checkpoint |

A replay or explicit checkpoint skips automatic library creation. Keep
a separate save per revision. To import music, provide a **new** file
name and your own tracks in playback order. The importer needs
`libsndfile.so.1` and `libmp3lame.so.0`.

```sh
python3 tools/dsp/mu4_music.py "$HOME/my-5510.pages.bin" "Artist - Song.mp3"
./run 5510 gui MU4_STATE="$HOME/my-5510.pages.bin"
```

## Firmware checks and troubleshooting

- `./run 5510 music --verify` checks installed immutable files against
  [stock SHA-1 and SHA-256 values](../tools/dsp/mu4_hashes.json) and verifies
  all four MP3s. It leaves the writable save alone. A checksum failure
  means you should check the named file against the original service set.
- The launcher can also use the decoded `InitDisk_R060.bin` in the MU4
  folder with `R061/InitData.bin` or the seven original sections listed
  in the digest file. A verified `R061/ResidentBoot.bin` and
  `R061/FactoryNAND.pages.bin` pair is enough for a prepared installation.
  The factory seed must remain unchanged.
- For R060 use `InitData_R060.a00` with the same installer. Run
  `./run 5510 music "/path/to/flash" --release R060` and launch with
  `./run 5510 gui MU4_DIR=firmware/5510/NPM-5/dsp/mu4/R060`.
- `./run 5510 gui MU4_DIR=` disconnects the music DSP for diagnostics.
  The handset can briefly register before it shuts down.
