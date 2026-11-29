# Model profiles and verification scope

Model recognition, boot, network registration and usable call audio are separate
results. A registered screen does not prove speech, SMS delivery, persistent
state or realtime performance. HLE observations do not qualify the native DSP
backend, and a native build does not validate arbitrary firmware versions.

The model registry is `src/models/model.c`; hardware facts and image matching
rules live in `src/models/<model>/profile.c`. Firmware, PPM, DSP images and
persistent calibration must match the selected device. This repository supplies
no handset or DSP images.

## Native co-simulation

Native ROM4 and ROM6 co-simulation supports registration and calls across nearly
the entire model roster with matching images and provisioned handset data. The
8250 and 8290 remain known registration exceptions. The 3310 and 5110 have
the most extensive automated call, SMS and audio checks.

| Model / input | Backend and persistent storage | Verified scope and remaining limits |
| --- | --- | --- |
| 2100 NAM-2 v5.84 | ROM6 C54x; 64 KiB flash-backed NVRAM | Uses the emulator's built-in ROM6 identity provisioning. |
| 3310 NHM-5 v5.79 | ROM6 C54x; flash-backed NVRAM | Native incoming and outgoing calls, deterministic speech and PCM checks, SMS delivery and recovery, and call/SMS coexistence. |
| 5110 NSE-1 v5.30 | ROM4 C54x; external I²C EEPROM | Native registration, incoming and outgoing calls and SMS, and earpiece reference audio in both directions. |
| 5210 NSM-5 v5.40 | ROM6 C54x; flash-backed NVRAM | Erased audio records 0301/0302 are initialized from verified same-model defaults. Original-image downlink tone test passes; sustained speech and Internet-call qualification remain separate checks. Populated calibration is preserved. |
| 8855 NSM-4 v5.13 | ROM6 C54x; flash-backed NVRAM | The tested image has erased audio records and unusable call audio. No matching audio-default baseline has been qualified; automatic repair is not enabled. It is not an I²C EEPROM model. |
| 5510 NPM-5 | Profile with experimental daughterboard support | The J301/Maverick interaction includes an explicitly unfaithful diagnostic shim. Do not describe it as verified hardware behavior or a complete music-phone model. |

Registration, call handling and audio depend on the firmware and persistent
data selected for each model. Other profiles have different levels of
automated coverage from the reference configurations above.

Native co-simulation supports WAP over circuit-switched data. Stock
7110 v5.01 (ROM4) and 3330 v4.50 (ROM6) have rendered pages through that
path. The 7110 test used A5/1 radio ciphering. The ROM6 high-level DSP
backend also supports WAP on firmware with a WAP browser.

## Profiles present

The full registry contains these 28 profiles:

2100, 3210, 3310, 3315, 3330, 3350, 3410, 3610, 5110, 5110i, 5130, 5190,
5210, 5510, 6110, 6130, 6150, 6190, 6210, 6250, 7110, 8210, 8250, 8290,
8810, 8850, 8855 and 8890.

Some specialized builds select a smaller registry. The 3315 shares an MCU
family with 3310 and requires its own persistent configuration; recognition
alone does not turn one into the other.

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
