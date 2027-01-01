# Selecting a receiving board

The receiving board supplies the processor revision, DSP mask, radio
connections, display, keypad and memory devices. The MCU starts from the
contents of the fitted NOR. At startup the MCU identifies the DSP and
transfers a program for that mask. One MCU release can carry several such
programs. A board keeps its fitted components when the MCU image changes.

Earlier sets use a separate serial EEPROM for settings. Later designs also
store settings in a partition of the NOR. A flat NOR image identifies
neither the manufacturer of the memory device nor the printed issue of the
board. Keep the serial EEPROM with its own handset when transferring a
saved configuration.

## How the MCU identifies itself

The boot directory contains a big-endian word at flash offset `0x3C`.
That word gives the CPU address of a second big-endian word. The second
gives the CPU address of the MCU version record. Subtract the flash base
`0x200000` at each step to index a flat image. The record contains the
version, date and product type on separate lines. The symbol tools
fingerprint its 32 bytes, including the padding.

For example, the 3310 NHM-5 v5.79 record is at CPU address `0x2001FC`
and the 5110 NSE-1 v5.30 record is at `0x294070`. A language pack can
carry a different version. If the pointer or record is missing, automatic
selection stops. Supply `MODEL` or `BOARD` to inspect an unlabelled image
in the native emulator. Selecting a board does not restore missing code.

Two 6110 NSE-3 images both carry v5.48. In the image dated
3 September 1999 (S060), the pointer leads to file offset
`0x0A72F4` and the MCU supplies the ROM4 list P25. The image
dated 8 September (S061) points to `0x0A55E0`. Its MCU supplies
P26, attributed to ROM3, and its language pack still says
3 September. Matching the pack would start the wrong receiver.
Ordinary startup rejects the unsupported ROM3 configuration.

## Native startup

Run from the repository root with the local firmware and DSP files in place.
These examples use the same NSM-3 v5.31 A image and the default test cell.

```sh
./run 8210 boot COSIM=1 BOARD=8210-r5-sharp 60000000
./run 8210 boot COSIM=1 BOARD=8210-r6-intel 60000000
./run 8210 boot COSIM=1 BOARD=8210-legacy 60000000
```

| Board | DSP | ASIC | NOR manufacturer and device | IO2 held and released |
| --- | --- | --- | --- | --- |
| `8210-r5-sharp` | ROM5 | A1 | 00B0 0048 | 40 and 41 |
| `8210-r6-intel` | ROM6 | A1 | 0089 88C2 | 50 and 51 |
| `8210-legacy` | ROM6 | A2 | 0089 8890 | Original register model |

The two measured specimens ran NSM-3 v5.21 and v5.31 respectively and
used BusC 590F6520. Their printed board issues are unknown. The emulator
test with v5.31 A and its embedded settings registered on all three
configurations with matching standby displays. With v5.21 A the startup
test checks the three ROM5 upload replies. Registration on an original
backup also depends on that handset's persistent state.

## Reloading a handset

The 2100 NAM-2 v5.84 A preset carries a locked factory record
in its Sharp NOR. A linear array save does not include those
one-time programmable words. On this fit the MCU reads them
when answering service command 66h. See the [two service
replays](#service-record-and-fitted-identity-on-the-2100).

Keep the board preset, NOR ID, external EEPROM, SIM and handset-specific
register settings with the backup. The NOR contains no copy of the
physical COBBA register bank. An ordinary start can set up the virtual
handset before execution. A raw start uses the supplied storage unchanged.
Use the same `DSP54_COBBA_REG5` and `DSP54_COBBA_REG6` settings for both
runs if the original virtual handset has a specific register pair.

In the v5.31 A Sharp test the saved NOR with the default register pair
displayed “SIM card not accepted”. Using the original register pair with
the identical saved NOR restored standby and registration. No change
to the saved bytes was necessary.

### Serial EEPROM capacity

The address counter wraps at the end of the installed chip. The
MCU sets a separate limit for requests from its own software.
A service station can transfer less than either limit. A backup
must keep all the bytes on the chip, including unused addresses.

The board catalogue compares 40 program records in the Volume 02
serial store register with the assembly parts lists. Seven products
have an order number in that register. The remaining three use the
previous capacities while the physical fitting is unresolved. The
6090 entry uses the GM8B parts lists and the whole D601 chip image.

| Handset | Parts list | MCU range | Emulated chip | Service catalogue e32747ed |
| --- | --- | --- | --- | --- |
| 5110 | D240 4343280 | 2 KiB | 2 KiB | 2 KiB |
| 5130 | Unresolved | 2 KiB | 2 KiB | 2 KiB |
| 5110i | Unresolved | 8 KiB | 4 KiB | 4 KiB |
| 5190 | D230 4342264 | 8 KiB | 8 KiB | 4 KiB |
| 6090 | D601 4342264 | Unverified | 8 KiB | Unverified |
| 6110, 6130 | D230 4342264 | 8 KiB | 8 KiB | 8 KiB |
| 6190 | Unresolved | 8 KiB | 8 KiB | 8 KiB |
| 3210 | D303 4340357 | 16 KiB | 16 KiB | 16 KiB |
| 6150 | D230 4340357 | 16 KiB | 16 KiB | 16 KiB |
| 8810 | D240 4340527 | 32 KiB | 32 KiB | 32 KiB |

On UR4U assembly 0200962 the NSB-1 parts list gives D230 as
4342264. The circuit on sheet 5 identifies an AT24C64N-10SI.
NSB-1 v6.71 addresses through 1FFFh. Its original 4096-byte
template covers 0000h–0FFFh. The rest of a fresh chip reads FFh.
A full 8192-byte image supplies both halves. The 5110i NSE-2
v5.51 and v5.53 have the same software limit. Their chip order
remains unknown.

### Addressing and programming the serial chip

MAD2 drives the clock and shares the data line with the memory.
The transmitter releases the line after eight bits. The receiver
can then pull it low for the ninth clock to acknowledge the byte.
A read at a specified location starts with the write address and
the location, followed by another START and the read address.
The memory advances the address after each byte it sends. This
includes the last byte, which the reader leaves unacknowledged.

The small device uses three bits of the control byte to select a
256-byte block. Larger devices take a second address byte. Their
selection inputs are low on the documented boards. For example,
to read 0534h, the MCU sends AAh, 34h and then ABh on the 2 KiB
device. On the 8 KiB device it sends A0h, 05h, 34h and then A1h.

The chip collects a write in one page. A byte past the end replaces
the first byte of that page. For a 32-byte page, a write beginning
at 003Dh reaches 0020h on the fourth byte. To continue at 0040h the
MCU must send STOP after the third byte and wait for programming to
finish. A repeated START abandons the unprogrammed data. Reads can
continue across page boundaries and wrap at the end of the chip.

| Board and position | Part or comparison family | Page | Control in the emulator |
| --- | --- | ---: | --- |
| UP8R and UP8S D240 | [CAT24LC16ZJ](https://bitsavers.trailing-edge.com/components/catalystSemiconductor/_dataBooks/1992_Catalyst_Semiconductor_Data_Book.pdf#page=108) | 16 bytes | Pin 7 is a test input |
| UR4U on NSB-1 and UP8T D230 | [AT24C64N](https://bit.kuas.edu.tw/~csshieh/teach/114A/mc/datasheet/AT24C64.pdf) | 32 bytes | IO3 protects 1800h–1FFFh |
| GF7 D303 and UG3 D230 | [M24128-W](https://k1.spdns.de/Develop/Hardware/K1-Bus/24256.pdf#page=3) | 64 bytes | IO4 on GF7 and IO3 on UG3 inhibit all writes |
| US8 D240 | [AT24C256](https://www.rxelectronics.cz/datasheet/06/AT24C256W-10SI.pdf#page=3) | 64 bytes | IO3 protects the whole array |

The assembly parts list takes precedence. Where a list is missing,
the emulator uses the product default. The three provisional parts
use 16-byte pages for the 5130 and 32-byte pages for the 5110i and
6190. Their protection wiring and that of the 6130 remain unassigned.
The two GM8B lists give D601, order 4342264. Both CPU drawings use
IO0 for data, IO2 for the clock and IO3 for write protection.
The [native 6090 profile](6090.md) uses an 8 KiB AT24C64N with
32-byte pages. D601 holds the reader priority and vehicle settings.

On [GF7](https://archive.org/download/nokia-535314/ch2a3.pdf#page=3),
R302 holds write control low when IO4 is an input. The ST comparison
part acknowledges the addresses and refuses the data when write
control is high during addressing. The emulator samples the Atmel
protection input at STOP. The precise chip revisions, protection
timing and the equivalent GD7 wiring still need handset checks.
NSE-8 v6.00 and NSM-1 v5.23 send up to 32 bytes in each group.

After STOP the chip leaves address polls unacknowledged until the
page reaches the array. The emulator uses a nominal 5 ms, or 65,000
reference clocks. This interval is an estimate. A warm reset leaves
the chip powered and preserves the remaining time. A raw chip export
contains completed writes. A machine snapshot also saves a partial
transfer or a write in progress.

Use `I2CLOG=1` on the native tracer to see the physical selection,
control line, addressed pages and completion clocks. `fit` gives
the parts-list record when one is available. A product default
prints `product` and an unidentified chip prints `provisional`.
The page mask identifies byte positions within the addressed page.
An `address alias` line gives the requested and effective address
when the chip ignores an upper address bit. A held or incomplete
write cannot explain a changed byte in a raw export.

The native C54x startup comparison covered NSE-1 v5.30, NSK-1
v5.30, NSE-2 v5.53, NSB-1 v6.71, NSB-3 v6.13, NSE-3 v5.48,
NSK-3 v5.61, NSE-8 v6.00, NSM-1 v5.23 and NSE-6 v6.02. In
110 million steps per image, the firmware programmed 877 pages
and made 39,367 address polls while a chip was busy. All ten
phones registered without a reset. The exported chips and displays
agreed byte for byte with the earlier immediate-write implementation.
The test counts each programming cycle, including repeated uses of
the same page. It does not measure physical programming speed.

Run `tests/board_boot.py --serial` with a native tracer and the stock
images to check cold starts. Each of the ten handheld chip files was read back
unchanged in a fresh process and booted successfully with automatic
provisioning disabled. On NSM-1 v5.23 the firmware made 1,274 busy
polls. It registered 177,092 CPU steps later than in the original
comparison. Both monitor settings delivered the location update on
the same radio frame and produced the same acknowledgement.

The serial cold-start test also covers the 6090 NME-3 5.13 A. The
radio completed 85 page writes and registered on the local network.
A fresh process read the 8 KiB D601 image back byte for byte and the
radio registered again.

`python3 tests/mbus_boot.py --serial` checks startup on all eleven serial
EEPROM products over local pseudo-terminals. Each radio must acknowledge
both requests and return distinct replies. The monitor also checks
the page masks, the write interval and the integrity of the combined
MBUS and EEPROM trace. These two service requests do not ask the
handset to write settings. The firmware can still update the chip
as part of normal startup.

On the 6090 NME-3 5.13 A, the radio numbers service replies (address
`10h`) and RTE-2HJ handset commands (address `34h`) in a single
sequence. Each acknowledgement echoes the sender’s number.
The service port waits for the idle interval after the last handset byte.
Both status reads completed with the handset attached and configured.

### Music board and saved settings

The music DSP answers MCU requests during startup and while the
phone is in service. A disconnected music board can allow the phone
to register briefly and then lose service. For 5510 NPM-5 v3.50 A
use the complete NOR or all 720,896 bytes at CPU addresses
`550000–5FFFFF`. Keep the first block. It contains runtime data that
the firmware created on the preceding boot.

With the R061 resident and factory NAND files installed,
`./run 5510 boot` attaches the music board in memory. It leaves the
GUI music save alone. Use `MU4_DIR=` to disconnect the board or
`MU4_DIR=path` to supply a different pair explicitly. Set the directory
yourself when calling the native binary directly. See
[the music board manual](5510-music.md) for the input files.

Allow 104 million instructions when testing a saved phone. A saved
partition can take about 75 million instructions to register. Keep
the DSP clock under firmware control. A fixed `DSP54_RATIO` or
`DSP54_RATIO_NUM` and `DSP54_RATIO_DEN` override changes startup
timing. With one saved partition, forcing 7/2 caused power-off before
51 million instructions. The same partition registered and retained
service with the firmware clock.

The receiver contributes background noise when the synthesiser
selects an empty channel. The MCU uses the low byte of the DSP
power reading as a signed value. With a silent receiver the low
byte can wrap into the positive range, so the phone will try
vacant channels after missing the first synchronisation burst.
In the v3.50 A test the handset selected the single transmitted
carrier from the scan. The same test with exact-zero samples
selected another 69 vacant channels.

### Replaying a 5210 save

NSM-5 v5.40 A stores its settings in the final 512 KiB at CPU
addresses 580000h–5FFFFFh. Retain the journal end exactly as
saved. The receiver starts its search shortly after the MCU has
read those records. Changing the length of the journal can shift
the first receive window by enough to miss a synchronisation
burst.

Use the firmware clock. Both presets measure receiver noise on
vacant channels. In each of the following tests the MCU selected
only the transmitted carrier. The counts give the first registered
state in ARM instructions after reloading a new handset save.

| NSM-5 v5.40 A preset | Save from factory settings | Save from embedded settings |
| --- | ---: | ---: |
| `5210-legacy` | 55,340,509 | 50,182,911 |
| `5210-r6-intel` | 55,322,303 | 55,354,632 |

Each full backup and its settings-only counterpart gave the same
registration step, final flash and display. All eight reloads held
service through 80 million instructions without a reset.

With both original NSM-5 settings sources installed, run
`tests/nsm5_reload.py` with Python 3. Pass `--settings` to
compare a full save or partition from the same test handset.
Each comparison checks the bytes before execution, then compares
the registration step, display and complete flash after two
independent boots.

### DSP clock selection

On the native C54x backend, ROM4, ROM5 and ROM6 use the firmware's
clock commands by default. Explicit integer or rational DSP clock
overrides are diagnostic settings. The native trace reports them
when the DSP starts. Even an explicit 7/2 disables the normal PLL
timing. A reset that recreates the core on the same board keeps the
selected clock source. A new handset reads its own configuration.

The current machine snapshot format is 23. The C54x section uses
D54SNAP version 79. Recreate older snapshots from the original
handset data. A restore requires the original clock source and
ratio. Logging settings and trace counts stay with the receiving
process. A whole NOR image and a partition backup do not contain
the DSP scheduler state.

## Reset and exception vectors

At reset the CPU fetches the first instruction at zero. The 256-byte
boot program repeats throughout the low 64 KiB and again at 80000h.
The first control byte at 40002h selects external SRAM for the exception
vectors. Both low windows then address the same bytes as the beginning
of the RAMSelX bank at 100000h. The CPU finishes the two instructions
it has already fetched. Later instruction and data accesses use the
new selection, including when the external NOR is returning status
or device identification.

The control word on entry was 7F0F00C3h on the two measured 8210s
and the 6110. Only those presets supply that reset value. The test
read five pages before changing the control byte, then used two
different values at 2800h. Each value appeared at 82800h and 102800h.
Restoring the original word restored all three views. The limits of
the windows follow the MAD2 memory map in NSE-5 table 15. The test
does not establish the contents of uninitialised SRAM or the effect
of writing data with the temporary station setting 60h.

A machine snapshot contains one copy of the physical SRAM and the
pipeline contents. Recreate snapshots made with independent low
memory from the saved flash and external EEPROM, where fitted.

## Memory timing

The CPU fetches instructions and transfers data through different bus
cycles. A taken branch refills both pipeline slots. A load adds the data
transfers and one internal cycle. The board selects the transfer times
once the firmware programs BusC at 40000h. The initial byte write that
releases the boot ROM leaves the reset timing in place. Changing the
control word to an unmeasured value restores the uniform timing.

The following costs are in periods of the nominal 13 MHz reference.
The three numbers in each load column apply to SRAM, the DSP host port
and NOR in that order. The empty loop contains four additions, a
decrement and a taken branch. Each data loop adds four loads.

| Board and image | BusC | Mode | Empty loop | Byte | Halfword | Word |
| --- | --- | --- | ---: | --- | --- | --- |
| Both 8210s | 590F6520 | Thumb | 16 | 5 / 5 / 5 | 5 / 5 / 5 | 7 / 7 / 7 |
| Both 8210s | 590F6520 | ARM | 32 | 7 / 7 / 7 | 7 / 7 / 7 | 9 / 9 / 9 |
| 6110 NSE-3 v5.48 | 6A0F6120 | Thumb | 48 | 10 / 9 / 10 | 13 / 9 / 10 | 19 / 11 / 13 |
| 6110 NSE-3 v5.48 | 6A0F6120 | ARM | 96 | 16 / 15 / 16 | 19 / 15 / 16 | 25 / 17 / 19 |

The 8210 measurements cover NSM-3 v5.21 on `8210-r5-sharp` and
v5.31 on `8210-r6-intel`. The 6110 uses `6110-r4-intel`. The
measurements used SRAM code with the DSP held. The replays matched
the rounded load costs at both sequential and eight-byte strides
on all three starts. On the two 8210s the same short routine in
SRAM and NOR took about 34 periods including the call and loop.

The timer ports transfer one byte at a time. On both 8210s the
sleep counter loop takes 19 periods. The corresponding byte loop
at the divider takes 17. Each iteration includes seven Thumb fetch
beats and one load interlock. The remaining four and two periods
give a transfer time of two periods per byte. The 6110 counter
loop is consistent with this interval and its longer SRAM fetch
time. The model applies this rate to the 256-byte peripheral window.

Each loop measures the combined cost of a memory access and the
interruption of the instruction stream. The emulator applies the
measured rates to code in SRAM on all three boards. The 8210
comparison also supports the same rates for code in NOR. The 6110
lacks that comparison. When its processor runs from NOR it keeps
the previous memory timing. Its peripheral port still transfers
one byte at a time.

Store timing currently uses the read transfer rates. The separate
cost of stores, individual BusC fields and contention with a running
DSP remain unmeasured. All other presets retain the existing timing.

### Timer register accesses

The CPU reads Timer0 and the sleep counter one byte at a time. A
halfword load samples the high byte first and the low byte two clock
periods later. If the count changes from 06FFh to 0700h between
samples, the CPU reads 0600h. A second read returns 0700h. This
depends on the phase of the instruction relative to the counter.

On the three measured boards the emulator applies a Timer0 destination
halfword at the end of the store. A clock edge during the instruction
still samples the previous destination. The new destination acknowledges
FIQ4 and arms the comparator. After an actual acknowledgement the
comparator must sample a mismatch before it can signal equality again.
The 8210 Intel rearm measurements constrain this order. They do not
locate the exact strobe within the final bus cycle.

The NSM-3 v5.31 and v5.21 and NSE-3 v5.48 controls all showed mixed
Timer0 reads at a carry. The two NSM-3 boards also showed the effect
on the sleep counter. The NSE-3 sleep port uses the same bus model.
The checks include all 32 divider phases and the four loads following
each carry. Snapshot version 15 includes any pending destination write.

Run `tests/board_boot.py --register` with Python 3 for a native
standby comparison. `tests/board_signalling.py` uses the SDL build
with a local radio peer. It checks incoming and outgoing calls,
speech decoding, release, outgoing SMS, loopback and a separate
incoming message on the three fitted boards. The test uses a fresh
SIM and a separate storage directory for each run.

## Interrupt control

The ARM controller has separate master gates for normal and fast
interrupts. A peripheral can signal a request while either the source
mask or the master gate blocks delivery. A pending request survives
until the firmware acknowledges it. Repeated assertions of the same
source share one pending bit.

The low nibble of 2000Ch contains two enable and disable pairs.
For FIQ, 01h enables and 02h disables. For IRQ, 04h enables and
08h disables. Omitting both bits of a pair retains its previous
state. For example, the NSM-3 v5.31 and v5.21 and NSE-3 v5.48 tests
wrote 4Ah, then 48h. The controller still read 4Ah and held FIQ4
pending. Writing 49h released it once. Acknowledging it while blocked
prevented delivery. The matching rule for an omitted IRQ pair follows
the register layout. Only the FIQ hold was measured independently.

On those three boards, firmware can read back the new command
before the processor takes a pending FIQ. In the test, a Thumb
store enabled FIQ and the next instruction set the zero flag.
All three handsets saved the flag set and Thumb state active on
exception entry. The emulator accepts the request at the first
instruction boundary consistent with this result, after the
instruction following the store. The observation does not fix
the delay in clock periods. Source masking and the processor's own
interrupt controls retain their separate behaviour.

## GENSIO and CCONT

MAD selects CCONT, transmits a register number and takes the reply
on the same data line. Bit 2 of the command selects a read. The
serial controller clocks the transfer, latches the returned byte
and holds it until the processor reads the receive port. Polling
the status does not advance a transfer. An idle port returns 03h.

The board selects the register layout independently of the external
EEPROM. The 3210 NSE-8 v6.00, for instance, uses the later ports and
a separate I²C EEPROM. Addresses below are byte offsets from 20000h.

| Layout | Configure | Command | Status | Receive | Byte available | After reading |
| --- | --- | --- | --- | --- | --- | --- |
| Earlier | 28h | 2Ah | 29h | 2Dh | 35h | 31h then 03h |
| Later | 2Dh | 2Ch | 6Dh | 6Ch | 07h | 03h |

The timing comes from reads of CCONT register 3 at configuration
25h on the 6110 NSE-3 v5.48 and the Sharp and Intel 8210 NSM-3
v5.21 and v5.31. The transmit status 11h was present through
clock 85. The receive status 21h appeared by 112 and persisted
through 193. The earliest sample with data available was at 219.
On the earlier port the select was still active nine clocks after
the read and released by eighteen.

The model uses two 108-clock intervals and a 12-clock release on
the earlier port. Each interval allows eight data periods and one
additional period at the serial clock of 13 MHz divided by 12.
These values fit the sample bounds. A probe of the clock and select
lines would locate the edges more precisely. Only the three measured
presets with the matching bus control word have a calibrated ratio
between CPU instructions and the serial clock.

The general read routines on both measured products normally use
22h. The receive latch and the two port layouts also apply there.
Other settings and unmeasured boards complete reads immediately. The
measurements cover reads. They leave CCONT writes and display
transfers untimed.

### Clock validity and power-on cause

The real-time clock keeps running with the main battery connected
while the processor is off. At the programmed minute the clock can
start the handset. The processor then reads the cause of the start
and checks the saved time before presenting the alarm.

CCONT register 0Eh supplies both pieces of information. Bit 0 reports
ready. Bit 1 records a press of Power on boards wired to PWRONX.
Bit 7 records the alarm. Writing a one clears the corresponding
cause. The ready indication remains available after acknowledgement
and does not generate an interrupt.

One group of clock routines compares the interrupt mask, wake time
and clock control with the stored record. Another group also checks
the ready indication. A missing indication sets bit 3 of its
comparison result. On the 6150, for example, this led the firmware to
discard a valid alarm and switch off again. The board profile now
supplies ready independently of the switch. An alarm can therefore
start the processor with Power released.

The tests used factory settings and an emulated main battery.
On each of the 29 configurations that reached standby, the test
set the clock to 07:43 and switched the handset off for at least
one minute. Pressing Power brought back the standby display at
07:44. A separate run switched off with an alarm set for 07:44.
The tests checked the wake time, acknowledgement, alarm keys and
sound on HLE v2 and C54x after a completed shutdown. Measurements
of the supply and tests with a separate backup cell are outside
this check.

The first group checks the ready indication in the clock routine.
These profiles report bit 0 at startup and after an alarm.

| Product | Type and software | Power-key restart and alarm |
| --- | --- | --- |
| 3390 | NPB-1 v7.16 | Register test only. The factory image requests a security code. |
| 5110, 5110i, 5130, 5190 | NSE-1 v5.30, NSE-2 v5.53, NSK-1 v5.30, NSB-1 v6.71 | Single Snooze key |
| 5210 | NSM-5 v5.40 | Stop and Snooze |
| 6110, 6130, 6150, 6190 | NSE-3 v5.48, NSK-3 v5.61, NSM-1 v5.23, NSB-3 v6.13 | Stop and Snooze |
| 6210, 6250, 7110 | NPE-3 v5.56, NHM-3 v5.00, NSE-5 v5.01 | Stop and Snooze |
| 8210, 8250, 8290 | NSM-3 v5.31, NSM-3D v6.02, NSB-7 v5.22 | Stop and Snooze |
| 8810, 8850, 8855, 8890 | NSE-6 v6.02, NSM-2 v5.31, NSM-4 v5.13, NSB-6 v12.16 | Stop and Snooze |

The 3390 profile uses the keypad for Power and supplies bit 0 alone
on a cold start. On the 8855 the standby digits give way to an
analogue clock. Both displays showed 07:44 during the restart test.

The remaining clock routines compare three fields. The 3210 checks
ready separately at startup. Register 0Eh read B1h on alarm wake
there and B0h on the other products below. Both values have bit 1
clear. On the 2100, 3350, 3410 and 3610 the date editor started
blank. The replay entered 1 January 2002 and selected **Alarm once**.

| Product | Type and software | Power input | Alarm |
| --- | --- | --- | --- |
| 2100, 3610 | NAM-2 v5.84, NAM-1 v5.11 | PWRONX | Stop and Snooze |
| 3210 | NSE-8 v6.00 | PWRONX | Single Snooze key |
| 3310, 3315, 3330 | NHM-5 v5.79 for both variants, NHM-6 v4.50 | Keypad | Single Snooze key |
| 3350, 3410 | NHM-9 v5.22, NHM-2 v5.46 | Keypad | Stop and Snooze |
| 3395 | NPB-1BB v4.03 | Keypad | Single Snooze key |
| 5510 | NPM-5 v3.50 | PWRONX | Single Snooze key |

On the 5510, firmware acknowledged the alarm and second together
with 90h and then the minute with 20h. The other tested handsets cleared
the alarm and minute together.

### Analogue inputs

Bit 3 of a write to CCONT register 0 requests a conversion on the
channel in bits 6 to 4. For instance, the 3210 NSE-8 v6.00 measures
battery voltage on channel 1. The 3310 NHM-5 v5.79 measures it on
channel 2. The converter holds a ten-bit result. Register 2 reads
the low byte. The bottom two bits of register 3 supply the upper
bits of the same result alongside the CCONT revision. A change to
the voltage or to the channel selector alone leaves the result intact.

All 54 reads of register 3 in the serial timing test returned B0h
before a conversion. The model starts with a zero result and samples
the input at the conversion command. The initial low byte and the
delay from that command to a valid result have not been measured.

## DSP host port

The ARM and DSP exchange 16-bit words through the host port. A byte
load from an even address selects the high byte and an odd address
selects the low byte. A byte store drives the same byte on both
lanes of that word. For example, a store of 3D to either byte of
A55A changes it to 3D3D. The adjacent word stays intact. A byte
store to ordinary SRAM changes just the selected byte.

The lower window starts at 10000h. The 6110 NSE-3 v5.48 and the
Sharp 8210 NSM-3 v5.21 gave the same data through 10A20h and 11A20h
with the DSP held. The model uses a second view of the 4 KiB host
window on these boards. The scratch-word measurement covers those
addresses. The Intel 8210 NSM-3 v5.31 also passed the byte-load
checksum control. Its test did not include the four byte stores.

## Noise during channel search

A receiver tuned away from the test cell still supplies samples.
Every handset profile uses a deterministic noise floor during a
vacant-channel measurement. The serving carrier supplies its scheduled
bursts and idle fill. Receiver gain and ADC conversion apply before
the DSP estimates power. Setting `DSP54_RF_SYNTHDISC=0` selects the
older silent input for a diagnostic comparison.

The DSP reports 40 channel numbers and signed power readings. The
MCU decides which channels to try. A second entry in the search
list need not represent a second transmitter. The measured values
below are raw DSP results from a single emulated cell. A calibrated
RF source would be needed to determine the noise level at the antenna.

| Firmware | Strongest reading | Vacant readings | Entries in the first ranked list |
| --- | ---: | ---: | ---: |
| 3310 NHM-5 v5.79 | −37 | −113 to −110 | 1 |
| 8250 NSM-3D v6.02 | −36 | −107 to −104 | 2 |
| 6250 NHM-3 v5.00 | −30 | −105 to −103 | 32 |
| 8290 NSB-7 v5.22 | −68 | −133 to −131 | 40 |
| 8890 NSB-6 v12.16 | −67 | −134 to −131 | 30 |

In the NHM-5 and NPM-5 search routine the MCU compares the signed
low byte with −104. A reading of −104 remains eligible. A reading of
−105 ends the search through the sorted results. A reading of −133
has low byte 7Bh, which the MCU reads as +123. This comparison also
predicts the observed order and lengths above, with a 30-entry limit
in the NSB-6 test. It belongs to the firmware. The emulator supplies
the samples and leaves the choice to the handset.

## Receive block timing

COBBA supplies digitised samples to MAD. The DSP opens the receive
window with bit 0 of port 03h and programs the start count at port
09h. When the first 32 words are ready, MAD raises INT0. The DSP
reads the block at port 27h and acknowledges the interrupt. Further
blocks follow every 32 quarter-symbols, about 29.5 µs.

The interval between blocks stayed the same when the RF front end
changed from PLUSSA to HAGAR. The first block took slightly longer
and the output that releases COBBA reset moved from bit 5 to bit 4
of port 0Ch. Moving the serial command at port 0Ah alone did not
change the receive timing.

| Receive-only RAM test | Front end | First flag after target, in quarter-symbols | First count for target 4968 |
| --- | --- | ---: | ---: |
| 6110 NSE-3 v5.48, Intel, ROM4 | PLUSSA and CRFU | 110–111 | 78–79 |
| 8210 NSM-3 v5.21, Sharp, ROM5 | HAGAR | 113 | 81 |
| 8210 board running 8290 NSB-7 v5.22, Intel, ROM6 | HAGAR | 113 | 81 |

With port 0Eh set to 4999, the counter wraps at 5000. The recorded
values include the time to poll the flag and read the counter.
On the early board, closing the window at count 900 after a target
of 790 left one flag pending. Closing it earlier during the transfer
could prevent that first flag. Rewriting the target after the match
left the transfer running.

The emulator uses one block clock and selects the initial delay
from the board profile. It uses 110 counts for PLUSSA and CRFU
and 113 for HAGAR. Other assemblies with these front ends share
their respective timings by inference. SUMMA retains its earlier
schedule. A read before INT0 can show a partly filled block on the
handset. The emulator transfers complete blocks. The tests measure
the digital interface and leave antenna sensitivity, receiver gain
and the cause of the timing difference undetermined.

## Timed serial output and completion

The DSP prepares a serial command at ports 30h to 32h and sets a
compare at port 04h. When the counter reaches the target, the
emulator delivers the saved command to the receiver. A zero control
word at port 30h suppresses the transfer. The request path is
separate. A completion sets bit 12 at port 01h (PA1). The mask at
port 02h controls its interrupt and the DSP clears the request by
writing a one to PA1.12.

In the eight cold transfer tests on an Intel 8210 NSM-3 v5.31, port
0Ch stayed at zero. With or without the shift command, all 384
observations showed PA1 at 0409h with IFR.1 clear.
Ordinary NSM-3 v5.21 and v5.31 startup in the emulator schedules the
first command with bit 5 of port 0Ch clear, sets that bit before the
compare and then acknowledges PA1.12. Bit 5 can fall again before
the last comparison of a burst.

On layout 11 of the RM7L board, the CPU drawing connects D200
A5 (DSPGenOut5) to HAGAR reset and A4 (DSPGenOut4) to COBBA reset.
The RF drawing shows separate data, clock and enable inputs on
HAGAR. There is no serial acknowledgement wire on this connection.
See NSM-3 System Module, issue 1, December 1999, sheets A-4 and A-5.
The general pin list on page 32 numbers these outputs differently.
The NHM-5 UB4 V09/V10 drawing, 4 May 2001, sheet 3, has the same
two pad assignments as the RM7L CPU drawing.

On the Sharp assembly with NSM-3 v5.21, setting bit 7 of port 00h
also set PA1.12 with port 0Ch at zero. The program issued no serial
command in that test. PA1.12 alone does not confirm delivery.

On boards with HAGAR the ROM5 and ROM6 bridge models a provisional
condition for reporting completion. Bit 5 must have been set while
that command was pending. Replacing the compare starts a fresh
interval. A port write at the comparison time follows the old
transfer. This rule does not apply to SUMMA. The captured PA1 and
IFR values establish the cold result. An initialized handset trace
of the clock, chip enable and PA1 is still needed to distinguish a
request condition inside MAD2 from a coincident change of reset
level on the radio chip.

## Assembly and fitted part

The NSM-3 parts lists for RM7L layouts 16, 19 and 21 (pages 75, 91
and 99) give Nokia order number 4340747 for D210, a combined flash
and SRAM package. The manufacturer
and device words come from a command to the installed NOR. The CPU
reads them at byte offsets 0 and 2. The writer uses both words to
select the command sequence and erase map.

The following selections keep the same assembly and DSP. They exercise
two compatible 2 MiB parts in the emulator. The factory populations
of individual layout 16 sets remain unconfirmed.

```sh
./run 8210 boot COSIM=1 BOARD=8210-b017 FLASHCHIP=00B00048
./run 8210 boot COSIM=1 BOARD=8210-b017 FLASHCHIP=008988C2
```

## Selecting a NOR device

`FLASHCHIP` takes the eight hexadecimal digits of the two identification
words. The chip capacity must match the whole board window. A measured
preset already specifies the fitted device. For example, `3310-r6-st`
selects the M28W160T (`00200090`) and ASIC A1. On NHM-5 v5.79 the ST
and legacy Intel presets both registered without a reset and displayed
the same standby screen.

The catalogue in `src/core/dct3_flash_catalogue.h` lists the supported
parts and their erase regions in physical order. The array and backups
stay in CPU byte order. A chip can have its small boot blocks at either
end. Some older Intel parts have 4 KiB, 96 KiB or 112 KiB sectors.
Matching capacity does not guarantee that the selected
firmware contains a driver for that part.

The original D3FP/1 cable writes only the eight parts with a matching
linear ARM writer. The handset driver and service writer
have independent coverage. Several Sharp devices support the handset's
own program and erase commands even where the reference service tool
only reads. The timing model uses published 3 V values when available.
For the remaining parts it uses nominal Intel timings.

### Address order on 4 MiB boards

The CPU sees a contiguous window from 200000h to 5FFFFFh. Backups
always start at CPU address 200000h. On boards wired directly to A21,
the first byte in the file is at chip offset 200000h. CPU address
400000h selects chip offset zero. The chips use their physical sector
numbers for protection, erase and lock status.

| A21 connection | Products | Eight 8 KiB sectors on a top-boot C3 |
| --- | --- | --- |
| Direct | 3330, 3350, 3395, 3610, 5210, 5510, 7110, 8855 | 3F0000h–3FFFFFh |
| Inverted | 3410, 6210, 6250 | 5F0000h–5FFFFFh |

The connection applies to named hardware selections. Compatibility
presets ending in `-legacy` keep the original linear address map.
The native trace prints the selected connection and both NOR ID words
at startup. A snapshot made with a different sector map must be
recreated. The 7110 entry represents a single 4 MiB part. A second
chip select remains unverified. A D3FP/1 cable cannot write the
direct map.

### Parts with shared identification words

Add an optional die suffix when the package or parts list identifies
the revision. For example, `FLASHCHIP=001F00C0@16x4` selects the early
40-sector device. Startup reports the selection. A bare ID retains
the corresponding Atmel service catalogue layout.

Sharp prints `00B00060` for both `@lrs1319` (top boot) and `@lrs1321`
(bottom boot). Supply the suffix to use the erase map. The reported
Intel alternate word requires `80898896@28f320b3` for the B3 map.
The unsuffixed IDs support identification and array reads.

| Atmel ID pair | Suffix | Main and parameter organisation | Unlock words |
| --- | --- | --- | --- |
| 001F00C0 / 001F00C2 | `@16x4` | 30 × 64 KiB, 2 × 32 KiB, 8 × 8 KiB | 5555, 2AAA |
| 001F00C0 / 001F00C2 | `@16x4a` | 31 × 64 KiB, 8 × 8 KiB | 555, 2AA |
| 001F00A0 / 001F00A3 | `@8192` | 976 KiB, 3 × 16 KiB including boot | 5555, 2AAA |
| 001F00A0 / 001F00A3 | `@8192a` | 992 KiB, 2 × 8 KiB, 16 KiB boot | 5555, 2AAA |

The first ID in each pair has its boot sector at the bottom. The
[1604 and 1614](https://media.digikey.com/pdf/Data%20Sheets/Atmel%20PDFs/AT49BV1604%28T%29%2C1614%28T%29.pdf)
and the [A revisions](https://www.mouser.com/datasheet/2/268/atmel_AT49BV%2CLV1614A-1180424.pdf)
have different command address decoding. Selecting the original
[8192](https://datasheet4u.com/pdf-down/A/T/4/AT49BV8192-ATMEL.pdf)
also couples erase of the main and unlocked boot blocks. The
[8192A](https://datasheet4u.com/pdf/1152769/AT49BV8192AT.pdf) erases
them independently. The bare 8192 IDs use the service layout with
independent sectors. That combination is for testing the existing writer.

The AMD, Fujitsu, ST M29W and Atmel drivers use two unlock cycles to
enter ID mode or start a program or erase. The x16 bus converts each
word offset to a byte address. DQ7 shows the complement of the requested
bit while busy, DQ6 toggles on reads and a failed operation leaves DQ5
set until reset. Elapsed guest cycles complete the operation. See the
[Am29LV800B command and status tables](https://www.tvsat.com.pl/pdf/A/am29lv800b_amd.pdf#page=18).
These emulated command sequences cover the service writer. The chip
model has no factory fuse image for the JEDEC parts.

## Processor and mask

The DSP program ROM forms part of the MAD silicon. The MCU reads the
device at startup and chooses an upload. A later board may carry a
different MAD while running the same MCU release. The fitted MAD order
number identifies the part. The printed version can narrow it further.
The service manual lists the package separately. Both PR1 and WD1 occur
in µBGA144. V9 occurs in both families. WD1 spans ROM5 and ROM6.

Use a printed board and its population if known. With only a processor
order, use `<model>-mad<order>`. This leaves the other devices at the
product defaults unless configured separately. The `[mad]` line shows
the selected evidence. An unknown printed version stays unknown.

```sh
./run 5110 boot COSIM=1 BOARD=5110-up8p-01 90000000
./run 6150 boot COSIM=1 BOARD=6150-ug3-11 90000000
./run 3210 boot COSIM=1 BOARD=3210-mad4370591 90000000
./run 3210 boot COSIM=1 BOARD=3210-mad4370687 DSP54_RF_CELLS=1:-84 90000000
```

| Order | Family | Version and component marking where known | Package | DSP ROM | Evidence |
| --- | --- | --- | --- | --- | --- |
| 4370279 | MAD2 | F711604 C12 | TQFP176 | 3 | B001–B004, B007, B010 |
| 4370383 | MAD2 | F711512 C12 | µBGA176 | 4 | B011 |
| 4370385 | MAD2 | F711512 C12 | TQFP176 | 4 | NSM-1 SB-002 and SB-022 |
| 4370415 | MAD2 | V14 F721727 C10 | TQFP176 | 4 | B005, B008, B012–B013 |
| 4370421 | MAD2 | V14 F721727 C10 | µBGA176 | 4 | NSE-6 issue 2 p. 78 |
| 4370489 | MAD2PR1 | V5 F721558 C10 | µBGA144 | 4 inferred | B014, B015, B072, B103 and S012–S013, S076–S077 |
| 4370551 | MAD2 | V25 F731929E, V27 F731929H C07, V29 observed | TQFP | 4 | B006, B009, NME-3 parts lists, B101 and B102 |
| 4370591 | MAD2PR1 | V9 F731723 C07 | µBGA144 | 4 inferred | B104, B106, B107, NSE-8 system module amendment p. 152 and S012–S013 |
| 4370593 | MAD2WD1 | V9, V11 F731635A/B | µBGA144 | 5 | B016 with B078 and RM7L sheet A-4 (V9) |
| 4370677 | MAD2WD1 | V18 F741541G | µBGA144 | 5 | B017 |
| 4370687 | MAD2WD1 | V16 F741541, F741541F or F741541H | µBGA144 | 6 | B019, B105 and later lists |
| 4370803 | MAD2WD1 | V16A F741541H C05 | µBGA144 | 6 | B064 with B091 |

The [5210 DF7 list](https://electronicsandbooks.com/edt/manual/Hardware/N/Nokia/Phone/NOKIA%205210%20NSM-5/NOKIA%205210%20NSM-5%204.pdf#page=6)
and the [6250 SM4 list](https://electronicsandbooks.com/edt/manual/Hardware/N/Nokia/Phone/6250/System%20ModuleOriginal%20%5B50%5D.pdf#page=49)
give F741541F and F741541H respectively for 4370687. F741541H also
occurs on 4370803. Keep the order number with the component marking.

The B and S references are the Volume 01 board and upload registers.
The catalogue in `src/models/board_catalogue.h` includes two direct
observations and additional parts lists indexed in NGFXE e9b41eaf.
The latter are secondary evidence.
The catalogue generator checks a listing against the drawing for the
same position and layout before combining them. It rejects conflicting
masks for one order. ROM3 remains unsupported for normal startup.

The observed 5110 UP8P 01 (B101) carries 4370551 V29. An independent
[5110 teardown](https://www.eet-china.com/mp/a205233.html) records the
same order and version. The earlier parts list for UP8P 01 gives
4370415 V14, selectable as `5110-up8p-01-v14`.
The [service notes](https://files.elektroda.pl/44719%2Cnokia%2B5110_5130_6110_6130_v20.html)
describe the change from PLUSSA to SUMMA on UP8P. The 6150 UG3_11
sample (B102) carries 4370551 with the version still unknown. The
[6130 parts list](https://electronicsandbooks.com/edt/manual/Hardware/N/Nokia/Phone/6130/03sys%20%5B106%5D.pdf#page=79)
explicitly gives ROM4 for V27. The emulator applies that order's mask
to the later specimens. Neither observation includes a direct mask read.

The [3210 system module](https://archive.org/download/nokia-535314/ch2sys.pdf#page=100)
lists PR1 V5. The [repair notes](https://manualmachine.com/nokia/3210/8635878-repairhints/)
record the GD7 processor changes through V9 to V16 ROM6. Early
single-upload MCU releases support the ROM4 assignment for PR1.
A successful emulated boot checks compatibility only.

### Layout and hardware revision

A processor can change during production of one printed layout.
For GD7_21 the service change record identifies three populations.
Use the listed hardware revision or read D300 before selecting one.

| 3210 board | Hardware revision | D300 | DSP ROM | Preset |
| --- | --- | --- | --- | --- |
| GD7_21 | 55.45 | 4370489 PR1 V5 | 4 inferred | `3210-b103` |
| GD7_21 | 55.60 | 4370591 PR1 V9 | 4 inferred | `3210-b104` |
| GD7_21 | 55.91 | 4370687 WD1 V16 | 6 | `3210-b105` |
| GF7_18 | 4.15 | 4370591 PR1 V9 | 4 inferred | `3210-b106` |
| GF7_20 | 5.00 | 4370591 PR1 V9 | 4 inferred | `3210-b107` |

A board record and an existing preset for that population share
one save name. `5110-b101` selects `5110-up8p-01`, `6150-b102`
selects `6150-ug3-11` and `3210-b104` selects `3210-gd7-21`.
GD7_25 V16 remains a separate entry. In the 7110 UG8_22
bulletin (B108), the change at D300 has no part number. That
record cannot select a mask. The separate `7110-ug8-22` preset
uses the component list indexed in the supplement.

The stock NSE-8 v5.01 and v5.26 images contain a ROM4 upload
only. Both started on B103 and B104. The resolver rejected B105
before execution. The v5.36 image contains both uploads and
started on all three. These checks ran for 1,000 instructions
where supported.

`tests/board_boot.py --mad` checks registration and standby at 90 million
steps for the observed 5110 NSE-1 v5.30 and 6150 NSM-1 v5.23 populations.
On NSE-8 v6.00 it checks all three GD7_21 populations above and the
separate `3210-gd7-25-v16` preset. The six stock runs used the local
C54x backend and completed with zero resets.

## Selection rules

* Each supported product has a `<model>-legacy` preset. The `[board]`
  line identifies the choice, product code, BusC value, ASIC, DSP mask
  and reason. An ASIC value of 00 means the register has no measured
  override in this configuration.
* For an ordinary start, the emulator checks the product code and, where
  surveyed, the version and date in the MCU record.
  The observed NSM-3 v5.11 to v5.26 releases supply ROM5 only. The observed
  v5.27 to v5.31 releases supply both ROM5 and ROM6 and default to ROM6.
  NSM-3D and NSM-3 are distinct. The 3310 and 3315 share NHM-5 v5.79.
* A mask selection such as `3210-r6` or `8210-r5` uses the compatible
  board settings without claiming an individual NOR type. ROM5 and
  alternate DSP masks require the native C54x backend. An explicit
  `DSP54_IMAGE` must agree with the board and must have a compatible
  program and data ROM.
* A documented assembly can be selected by its record number, for example
  `8210-b017` for RM7L layout 16 or `8210-b020` for layout 21. The board
  catalogue in `src/models/board_catalogue.h` lists the applicable models,
  assembly and order numbers, issue and DSP mask. Records with unresolved
  masks or product assignments do not select a board. The standard native
  GUI selects the GM8B radio with `./run 6090 gui`.
* A raw full backup must fit the board. For example, use
  `./run fubu boot FW=backup.fls BOARD=8210-r6-intel COSIM=1`. An explicit
  receiving board permits an erased image or firmware from another
  product. The MCU may then fail to start. Reset rechecks the firmware
  routines and keeps the selected hardware.
* `MODEL`, `BOARD`, `FLASHASIC`, `FLASHCHIP` and the DSP program are checked
  together before starting the virtual cable. For a part substitution,
  start from a product or mask selection and specify a device of the
  correct capacity. A preset with a measured NOR or an explicit legacy
  preset fixes its NOR choice.

The assembly register describes component populations. Installed SRAM and
the working range of the service loader have separate entries. A missing
installed size means the available records do not establish the population.
A listed assembly does not imply that every peripheral on it has been
tested.
