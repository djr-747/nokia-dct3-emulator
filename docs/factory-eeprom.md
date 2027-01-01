# Handset factory settings

The reference builds include the 3210 NSE-8 v6.00, 3310 and 3315 NHM-5
v5.79, 5510 NPM-5 v3.50 and 8250 NSM-3D v6.02. See the
[30-model manifest](../tools/factory_eeprom.json) for each product,
firmware version, storage type, byte count and SHA-256 digest. The 3310
and 3315 use the same code image and separate settings.

The native [6090 NME-3 5.13 A](6090.md) uses an 8 KiB I²C EEPROM at
D601. Its installer prepares the chip separately from the 30 handheld
profiles in the manifest. Use `EE5110=` to load a working copy and
`EE5110SAVE=` to save changes to a different file.

## Boot a phone

Use the usual launcher, for example `./run 3210 gui`. Ten handsets use
a serial I²C EEPROM. Their defaults are compiled into both the native
emulator and the browser. No separate chip file is needed to boot them.

| Chip size | Handsets |
| --- | --- |
| 2 KiB | 5110, 5130 |
| 4 KiB | 5110i |
| 8 KiB | 5190, 6110, 6130, 6190 |
| 16 KiB | 3210, 6150 |
| 32 KiB | 8810 |

The other 20 handsets use flash partitions. The 3390 NPB-1 uses
192 KiB and the 3395 NPB-1BB uses 704 KiB. Keep the saves separate.
For curated firmware, `./run` looks for
`firmware/<model>/<product>/nvram/factory-default.bin`
and checks both the settings and the matching firmware before loading
it. A bad pair stops the launch. Without an installed factory partition,
the original firmware and model-specific startup rules still apply.
The public source tree excludes the phone firmware and complete flash
partitions. Keep your own images and saves separate from factory inputs.

An explicit `FW=`, `VER=` or `EEPROM=` skips automatic selection of
the new flash defaults. Use `EEPROM=/path/to/partition.bin` for an
existing flash save, or `EE5110=/path/to/chip.bin` for an external chip.
`EE5110SAVE=/path/to/output.bin` writes the actual chip length. Choose
a new path to keep your original. Older native chip captures padded to
the emulator buffer size remain readable.

## Install or verify an archived set

With a matching set of local files named `<model>.eeprom.bin` or
`<model>.bin`, run the following from the source root.

```sh
python3 tools/factory_eeprom.py --storage flash --install /path/to/settings
python3 tools/factory_eeprom.py --storage flash --check
```

The installer verifies every required image before creating files and
never overwrites an existing file. Use `--storage i2c` for the ten
external chips or omit the storage filter for a complete archive.
The generator reads verified chip files from the same canonical tree.
It writes the arrays in `src/models/eeprom_blobs.c` and declarations and
lengths in `src/models/eeprom_blobs.h`.

```sh
python3 tools/gen_ext_eeprom_blobs.py --check
make factory-eeprom-test
```

The first command needs installed chip files. The second checks the
compiled arrays and storage tooling without any phone firmware.

## What the defaults contain

The stock settings menu accepted Restore factory settings on 26 builds.
The 5190 NSB-1 v6.71 and 6190 NSB-3 v6.13 initialise blank user
records on first boot because their menus lack that command. The
settings reset can leave a welcome note, startup picture or operator
logo behind. The prepared images clear those fields separately and
start on ordinary standby. Where a Net Monitor page was visible, entering
test 00 in the firmware hid it across restarts. The feature remains
available on firmware that offers it.

To inspect a disposable chip through the actual firmware, run the
navigation harness against a built web module. Use an empty output
directory and supply the path to your own flash.

```sh
node tools/nav.mjs /path/to/3210.fls --model 3210 --out ./review \
  --eeprom-initial ./before.bin --eeprom-out ./after.bin \
  --sim 1 --settle 960 -- menu
```

The two snapshots are created exclusively and refuse to overwrite
existing files. `--eeprom PATH` supplies a starting image. A serial
chip requires its exact physical length. `--model 3315` selects the
variant after recognising NHM-5. Optional `--identity-hints PATH`
accepts a JSON map from model names to serial hints. The identity
service validates the hints against the loaded image.

## Existing browser saves

The browser gives personal saves priority. A host can supply
`DCT3_FACTORY_PREVIOUS` with the SHA-256 digests of its old untouched
templates, keyed by model and firmware. An exact match starts from
the new template. For a used save, the emulator recognises individual
old welcome fields, graphics and diagnostic display settings before
instruction one. Personal edits are preserved. The migration skips
ambiguous or damaged flash records.

On the 5190 NSB-1 v6.71, a full save covers 8 KiB. The original
factory image supplies the lower 4 KiB. The upper half starts
erased unless a saved chip supplies those bytes. Both browsers
also accept earlier 2 KiB saves on the 5110i, 5190 and 6190.
A short save replaces only the matching prefix of the initial
chip. The native reader accepts older captures padded to the
emulator buffer size. See [serial EEPROM capacity](board-profiles.md#serial-eeprom-capacity).

Phone settings, SIM cards and 5510 music storage are independent.
Changing phone defaults does not clear a saved SIM or replace music.
