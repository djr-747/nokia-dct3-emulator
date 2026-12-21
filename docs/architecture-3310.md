# DCT3 emulator — architecture & fidelity (what's real vs HLE)

How the emulator is built, and an honest map of where it's silicon-accurate vs where it
takes high-level shortcuts. Read this first to understand *what kind* of emulator this is.

## Shape

A **from-the-silicon, full-system emulator** of a Nokia DCT3 phone (MAD2 ASIC = ARM7 MCU +
TI C54x DSP), running the **stock Nokia flash firmware**, compiled to **WASM and executing
in the browser**, all the way to a **drawn, interactive UI** on the PCD8544 LCD.

```
  stock firmware (.fls)  ──runs on──>  [ ARM7 core ] + [ MAD2 hardware model ]  ──draws──> canvas
                                        (mGBA, BE)       (ours, from scratch)
```

## The CPU core — real hardware accuracy (not HLE, not poked)

The ARM7 is **mGBA's ARM7TDMI core** (`third_party/mgba-arm/`: `isa-arm.c`, `isa-thumb.c`,
the decoders, `arm.c`) — a genuine instruction-accurate ARMv4T interpreter (full ARM+Thumb
semantics, barrel shifter, multiply timing, `LDM`/`STM`, banked registers, CPSR/SPSR,
exception/IRQ/FIQ vectors, PC+8/PC+4 prefetch). mGBA is one of the most accurate GBA
emulators in existence. This is why stock firmware stays in lockstep for **billions** of
instructions (verified stable past **3.7 billion cycles ≈ 1.37 B instructions**).

**We forked it to big-endian** (GBA is little-endian; DCT3 runs the ARM7 in BE). The flash
stays byte-exact; the core was adapted.

**Caveat — cycle *timing* is approximate, semantics are exact.** Per-access cycle counts
come from mGBA's memory-timing model (tuned for GBA waitstates), not measured DCT3 silicon.
We calibrated the clock (13 MHz) and the effective ~2.7 cycles/instruction empirically so the
firmware's *relative* timing (timers ↔ IRQs ↔ scheduler) holds. So: **instruction semantics
= silicon-accurate; absolute cycle timing = faithful-relative, approximate-absolute.**

## Reset and execution

On power-up and warm reset the ARM7TDMI fetches its first instruction
at address zero. The internal boot ROM presents one 256-byte page
throughout the first 64 KiB. Two boards with different DSP revisions
returned the same page. The first 138 bytes agree with **AlexD**’s
[ARM boot ROM disassembly](https://web.archive.org/web/20160119id_/http://nokix.sourceforge.net/help/blacksphere/sub_100hardware/sub_arm/sub_bootrom.htm),
which **wumpus** annotated for Project Blacksphere. It records two paths.
With a programmer present, the ARM receives a secondary bootloader into
API RAM and starts it in Thumb state. On a normal start the ARM reads
the configuration byte at `0x00200001` and writes it to `0x00040002`.

The external flash image starts at `0x00200000`. Its first 64 bytes
contain configuration and identification data. The ARM program at
`0x00200040` reverses the first four bytes and writes the resulting
word to the bus controller at `0x00040000`. For NHM-5 v5.79 the bytes
`20 65 0F 59` give the word `0x590F6520`.

The byte write to `0x00040002` switches the mapping at zero from ROM
to RAM. The last two instructions have already entered the pipeline.
They complete the address calculation and enter external flash in ARM
state. A snapshot preserves the mapping and both prefetched instructions.
A snapshot taken while the page is mapped requires the same page on
restore.

### Choosing the reset program

At cold start the emulator checks `firmware/bootrom/bootrom.bin` for
one nonblank 256-byte page. Without a usable file it runs the
[project reset program](../src/core/mad_reset.S). Each emulated CPU
keeps its own copy across warm resets. The handset profile and the
GSM DSP image are selected separately.

A local web build with a preloaded handset image also loads the
optional page into the virtual filesystem. `WEB_FW=` leaves both
out of the package. On Android, the same relative path starts at
the directory containing `firmware.fls`.

In the emulator, both programs take 26 instructions and 75 cycles to
enter flash with an idle PUP input and a programmed configuration
byte. These counts describe the interpreter. They do not measure
silicon timing. The offline serial test supplies a 956-byte pattern
and checks every write to API RAM and the final Thumb entry.

## The MAD2 hardware model — a spectrum (faithful → HLE)

Built from scratch (`src/mad2/mad2.c`). The whole "faithful vs poke" theme of the project is
about moving boxes from the right column to the left:

**Faithful hardware models:** CCONT (power/RTC chip, GENSIO bus), PCD8544 LCD, keypad matrix,
Timer0/Timer1 + FIQ/IRQ controller, flash/CFI + EEPROM/NVRAM (persisted), SIM/SIMI (ATR, T=0,
CHV1/PIN), buzzer/vibra, charger + battery ADC, and — as of the DSP milestone — the **DSP
mailbox + self-test handshake** (,).

**Still HLE / shortcut (shrinking):** the SIM-manager scheduling and
FAID checks (the `Bypass SIM` / `FAID Pass` toggles); **RF/HAGAR + the GSM stack + COBBA audio
path are unmodeled.**

## Counters — no practical overflow

`g_step` (`int64_t`), `g_cycles64` / `rtc_mono` (`uint64_t`) → ~45,000 years at 13 MHz. The
core's `cpu->cycles` is 32-bit but **auto-rebased every `0x20000000` (~41 s)**; the 64-bit
accumulators undo each rebase. Only the JS-reported counts (doubles) lose exact precision past
2^53 (~22 yr), cosmetically. **Leave it running indefinitely.**

## Web layer

`src/web/main.c` (the WASM exports + boot + real-time cycle-paced run loop), `web/main.js`
(UI wiring, LCD canvas, audio, diagnostics), `web/index.html` + `web/style.css` (3-panel UI,
phone-model selector, line keys). Default firmware: `flash/My 3310 NR1 v5.79.fls` (Makefile
`WEB_FW`). Boot defaults are now organic (no verdict spike) thanks to the DSP responder.
