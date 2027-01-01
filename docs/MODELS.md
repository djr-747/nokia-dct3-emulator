# Model profiles and verification scope

Model recognition, boot, network registration and usable call audio are separate
results. A registered screen does not prove speech, SMS delivery, persistent
state or realtime performance. HLE observations do not qualify the native DSP
backend, and a native build does not validate arbitrary firmware versions.

The model registry is `src/models/model.c`; hardware facts and image matching
rules live in `src/models/<model>/profile.c`. Firmware, PPM, DSP images and
persistent calibration must match the selected device. This repository supplies
no handset or DSP images.

## Hardware and firmware identification

Key survey entries by the physical Nokia type code and show the
marketed model as the label. Record the PCB revision when wiring or
fitted components differ. Record the flash ID, MCU build, PPM and
EEPROM or flash-backed product profile separately for each replay.
The flash ID can be shared across physical types. A Nokia sales product
code can identify the regional configuration.

| Nokia hardware type | Marketed model | Flash ID on the emulator reference | Hardware and configuration evidence |
| --- | --- | --- | --- |
| NSE-8 | 3210 | NSE-8 v6.00 | The pinned external EEPROM and hardware profile represent the stock handset without a vibration motor. Nokia offered a motor retrofit that also changed the software configuration. [NSE-8 service bulletin](https://www.eserviceinfo.com/downloadsm/247652/NOKIA_NSE8-047.html) |
| NSE-9 | 3210 | No separate NSE-9 reference qualified | Factory motor fitted. Nokia documents the baseband alongside NSE-8, and the WinTesla package has separate market Product Profile files for the NSE-8 MCU image. [NSE-8/9 system module](https://manualmachine.com/nokia/3210/8179317-service-manual/) |
| NHM-5 | 3310 | NHM-5 v5.79 | Pinned launcher input. Emulator input |
| NHM-5NX | 3310 | See NHM-5 reference | Nokia's hardware drawings identify the UB4 board revision for wiring comparisons. [UB4v08 schematic](https://www.edn.com/wp-content/uploads/2008/06/nokia3310-schematics-layouts-ub4_08.pdf) |
| NHM-5NY | 3315 | NHM-5 v5.79 | The emulator pairs the shared MCU image with a distinct 3315 EEPROM sidecar. [Nokia declaration](https://manualzz.com/doc/2079046/nokia-3315-mobile-phone-user-s-guide), emulator input |

## Native co-simulation

All 31 native profiles registered from a cold start with zero resets.
The original 28 ran with A5/1 enabled in native ROM4 or ROM6
co-simulation at firmware-programmed DSP clocks. The 3390 registered
with both ROM5 and ROM6 on each of the three firmware versions below.
The 3395 registered with ROM6 on NPB-1BB v4.03 A. The 6090 registered
with ROM4 on NME-3 5.13 A after a cold start and again after a reload
of its 8 KiB D601 EEPROM.

The 3310 and 5110 have the most extensive automated call, SMS and audio
checks. Registration alone does not establish speech quality.

| Model / input | Backend and persistent storage | Verified scope and remaining limits |
| --- | --- | --- |
| 2100 NAM-2 v5.84 | ROM6 C54x with 64 KiB flash-backed NVRAM | Built-in ROM6 identity provisioning. Verified registration and incoming speech through the car kit and handset during unplug. |
| 3310 NHM-5 v5.79 | ROM6 C54x; flash-backed NVRAM | Native incoming and outgoing calls, deterministic speech and PCM checks, SMS delivery and recovery, and call/SMS coexistence. |
| 3390 NPB-1 v7.13, v7.14 and v7.16 | ROM5 or ROM6 C54x with 192 KiB of flash-backed settings | Each version registered and reached standby on PCS 1900 channel 586 with both DSP ROMs and with HLE v2. All nine runs finished without a reset. |
| 3395 NPB-1BB v4.03 A | ROM6 C54x with 704 KiB of flash-backed settings | Native ROM6 and HLE v2 registered on PCS 1900 channel 586 and held standby. Browser tests covered registration, digit entry and Clear. The 3395 tests did not cover calls or SMS. |
| 5110 NSE-1 v5.30 | ROM4 C54x; external I²C EEPROM | Native registration, incoming and outgoing calls and SMS, and earpiece reference audio in both directions. |
| 5210 NSM-5 v5.40 | ROM6 C54x; flash-backed NVRAM | Erased audio records 0301/0302 are initialized from verified same-model defaults. Original-image downlink tone test passes; sustained speech and Internet-call qualification remain separate checks. Populated calibration is preserved. |
| 8855 NSM-4 v5.13 | ROM6 C54x; flash-backed NVRAM | The tested image has erased audio records and unusable call audio. No matching audio-default baseline has been qualified; automatic repair is not enabled. It is not an I²C EEPROM model. |
| 5510 NPM-5 v3.50 | ROM6 C54x plus the MU4 music DSP and persistent NAND | [MU4 R060 and R061 controller startup](5510-controller.md), [music library](5510-music.md), stereo recording and playback, FM, incoming and outgoing calls during playback, headset hook and charger-only startup. [External FBUS identification](fbus-uart.md) runs alongside MU4. |
| [6090 NME-3 v5.13 A](6090.md) | ROM4 C54x and HLE v2 with external I²C EEPROM | Native only. The GM8B radio and RTE-2HJ handset each take a SIM. One registers at a time. Tests cover calls, SMS, serial data and outgoing fax on the local network. |
| 5110i NSE-2 v5.53 | ROM4 C54x with external EEPROM | Charger insertion at standby needs an intact MCU assembly. Earlier assemblies could register with the last 20 bytes missing but failed to start charging on insertion. |
| 7110 NSE-5 v5.01 | ROM4 C54x with flash-backed NVRAM | A5/1 registration, slide, hot insertion and charger-only startup. Connecting during the initial search can trigger a longer two-band scan. |
| 8250 NSM-3D v6.02 | ROM6 C54x with flash-backed NVRAM | Firmware-derived profile defaults on first boot. HDC-5 hook answering and PPH-1 audio switching verified with ROM6 and HLE v2. |

The 5130 NSK-1 v5.30 and 6130 NSK-3 v5.61 select the older DCS 1800
SIM directory (`7F21`) for authentication. The 5190 and 6190 select
`7F20`. Both directories use the same card key and PIN checks. They keep
separate location records. See [GSM 09.91 §5.1](https://www.etsi.org/deliver/etsi_etr/100_199/174/01_60/etr_174e01p.pdf#page=8)
for the two ways to support older DCS handsets.

Registration, call handling and audio depend on the firmware and persistent
data selected for each model. Other profiles have different levels of
automated coverage from the reference configurations above.

Native co-simulation supports WAP over circuit-switched data. Stock
7110 v5.01 (ROM4) and 3330 v4.50 (ROM6) have rendered pages through that
path. The 7110 test used A5/1 radio ciphering. The ROM6 high-level DSP
backend also supports WAP on firmware with a WAP browser.

## Profiles present

The native registry contains **31 profiles**. The browser includes the 30
handheld profiles. The 6090 uses a dedicated handset panel in SDL.

2100, 3210, 3310, 3315, 3330, 3350, 3390, 3395, 3410, 3610, 5110, 5110i, 5130,
5190, 5210, 5510, 6090, 6110, 6130, 6150, 6190, 6210, 6250, 7110, 8210, 8250,
8290, 8810, 8850, 8855 and 8890.

SDL and the browser use **28 vector shells**. The 3390 and 3395 share
the 3310 shell. Each PCS 1900 profile selects its own firmware and
save files.

Some specialized builds select a smaller registry. The 3315 shares an MCU
family with 3310 and requires its own persistent configuration; recognition
alone does not turn one into the other.

See the battery catalog for period pack variants
and the handset profiles with verified ADC calibration.

## Checking your input

Follow the README firmware setup before running a model. Native C54x selection
uses `DSP54_COSIM=1`; startup must report the selected model and C54x backend.
A normal unconfigured run may use HLE instead. Missing/mismatched DSP inputs
must be resolved before interpreting boot or audio results.

Use bounded runs and keep one emulator/build at a time. For example, on the
Linux systemd workflow:

```sh
tools/safe_run.sh --kind run -- tools/cap.sh /tmp/my-model-boot.log -- \
  env -i HOME="$HOME" PATH="$PATH" LANG=C.UTF-8 DSP54_COSIM=1 \
  build/dct3_boot_trace '/absolute/path/to/your-full-flash.fls' 60000000
```

Supply matching DSP images at the documented paths or set explicit image/DROM
overrides inside the bounded command. A step budget is not a boot verdict.
Read the post-mortem after a halt/reset, then verify network and media behavior
separately. Preserve a known-good provisioned image and any existing calibration.
