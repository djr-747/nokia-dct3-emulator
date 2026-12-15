# HLE DSP v2 boot-to-idle scope

The first implementation covers two stock firmware and DSP pairs.

| Handset | Firmware | DSP | RR release reported at MCU step | Stable service at MCU step |
| --- | --- | --- | ---: | ---: |
| Nokia 5110 NSE-1 | v5.30 | ROM4 | 48,222,910 | 50,260,938 |
| Nokia 3310 NHM-5 | v5.79 | ROM6 | 50,910,202 | 54,000,411 |

Both reference runs used native co-simulation from cold boot, the same
software SIM and A5/1 BTS setup, threaded execution with a 64-tick
window, and JIT disabled. The 5110 used its default EEPROM fixture.
The 3310 used a matching Netmonitor-off NVRAM sidecar. Both handsets
decoded release, reached registered idle, and held it with zero resets
through MCU step 155,000,000. Both were registered throughout the same
130,000,000-cycle interval from RTC 260,100,000 through 390,100,000.

The synchronization observer's two complete idle bins start and end
within 22,000 cycles of the nominal RTC 260,000,000 and 390,000,000
boundaries. The counts describe the current co-sim worker. The
per-thread CPU figures count the entire trace and come from sampled
Linux CPU counters. They include observer overhead.

| Current co-sim measurement | 5110 ROM4 | 3310 ROM6 |
| --- | ---: | ---: |
| MCU bus-read wait calls in the idle bins | 1,001 | 1,171 |
| MCU bus-write wait calls in the idle bins | 1,276 | 1,752 |
| DSP window wait calls in the idle bins | 473,254 | 72,346 |
| Time in the window wait API in the idle bins | 1.840 s | 0.414 s |
| Owner CPU time over the full trace | 40.86 s | 32.62 s |
| Worker CPU time over the full trace | 43.69 s | 34.45 s |

## Shared worker and hardware interface

Native code will process hardware events and deadlines on one worker
per machine. The owner submits timestamped input events in guest
order. The worker sleeps between events and publishes completed
effects before advancing its completed frontier. The machine
scheduler uses the earliest observable deadline to decide how far to
advance guest time. Synchronous reads join all earlier work that can
affect their value.

| Boundary | Shared contract |
| --- | --- |
| Reset and lifecycle | Hold and release the DSP on the existing control surface. Join outstanding work before saving, restoring, resetting, or switching backends. Start a fresh event epoch on reset and preserve still-valid scheduled work on restore. |
| Ports and shared RAM | Use the existing hardware ports and HPI memory path. Preserve access widths, staged uploads, ring ownership, and consume-once acknowledgments. Publish an MDI payload before its producer cursor and interrupt. |
| Timers and interrupts | Preserve programmed deadlines and interrupt acknowledgment order in emulated time. Recompute deadlines from the device state that armed them. Use the existing interrupt delivery and acknowledgment seams. |
| Radio and codec | Use the existing RF and codec device interfaces. Keep receiver, capture, and transmit timing with their hardware owners. Publish the actual hardware result through the existing queues when they preserve its timestamp and order. |

`DspHostServices` and `DspOps` provide the current bus and hardware
boundary. The machine scheduler already exposes `next_wake` and
`advance_to`. Carry forward the co-sim worker's single ownership,
ordered input publication, and joined lifecycle boundaries. Replace tick
grants with explicit hardware events and wake deadlines. A new output
path is justified only where a recorded event cannot keep its timing or
order through the current publication interface.

## ROM4 and ROM6 profiles

Keep a separate state machine for each profile. Both traces begin with
the `05` setup writes and the `70`/`74` startup exchange. The 3310
repeats a `70 16` request and proceeds through `3C`, `21`, `22`,
and `20` audio setup. The 5110 proceeds into its own setup after
the `74 0D00` reply. Shared transport can carry both sequences while
each profile keeps its own ordering, deadlines, and skip conditions.

The separate bounded port captures also reached registered idle on
both models. Each recorded HPI doorbells, MDI cursor activity,
DSP-to-MCU interrupt requests, and CTSI frame events. The early trace
recorded 623,559 writes to port `0x0F` on ROM4 and 698 on ROM6, before
DSP step 10,000,000. That difference makes the timer and port state
machines part of the profile. Preserve the visible effects of the
writes, reads, and deadlines when replacing DSP execution with events.

The profile must respond to the same firmware-visible inputs on cold
boot, acquisition, channel activation, cipher command, release, and
registered idle. Derive each transition from the observed port, shared
RAM, RF, or timer event that owns it. Keep profiles free of interpreted
DSP instructions and periodic DSP ticks.

## Co-simulation console and service parity

Exercise the existing SDL console with HLE v2 and co-simulation. Bind
its RF status, RX and TX sample streams, event history, and audio meters
to the shared machine, COBBA, codec, and host services. Route console
actions through the same machine and live-peer interfaces. Publish
timestamped, ordered values after the worker completes the relevant work.
Provide backend-specific DSP inspection through a typed capability so the
console can present state appropriate to the selected backend.

Verify that the console opens, hides, reopens, and shows current activity
on both backends. Exercise its call, SMS, service settings, and audio
controls. Verify that reset and snapshot restore retire old subscriptions
and rebind the live owner. Compare firmware-visible results with the panel
enabled and disabled. Keep observation out of timer and interrupt decisions.

Qualify automatic registration, manual search and network selection,
3310 voice-tag recording, playback, matching, and dialling, MO and MT
SMS including multipart and binary payloads, CSD data and WAP, and MO
and MT calls individually in A5/0 and A5/1. Use matched stock co-sim
replays on both ROM families wherever the handset supports the service.
Acceptance details and handoff

## First implementation acceptance

1. Compare both profiles to the co-sim references for MCU-visible
   bring-up and upload order, port and mailbox effects, MDI cursors and
   payloads, and interrupt order. Match the hardware deadlines for
   effects whose timing changes firmware behavior.
2. Run both stock firmware replays through A5/1 registration and
   channel release. Hold the same registered-idle interval with the
   expected LCD, zero resets, and no fabricated firmware state.
3. Verify equivalent pending events and visible results across a
   snapshot round trip. Verify warm reset clears stale epochs.
4. Qualify the increment against the full repository guard and push
   it to private main after both reference profiles pass. A public
   release requires passing results for every known handset profile.
   Voice calls, SMS, and CSD/WAP are later increments with their own
   co-sim references and acceptance cases.
5. Halt on a complete MDI request with no matching state-machine
   behavior. Record the ROM version, RTC, opcode, length, and ring
   cursors. A partial publication waits for the rest of the request.

## Reference capture

Build the native trace tool with `make trace`. Run each handset from
cold boot with its matching DSP images and NVRAM. Use the shared software
SIM fixture, a clean environment, and a bounded log. These settings
select the reference worker and enable the synchronization summaries.

```sh
DSP54_COSIM=1 DSP54_EXEC=threaded DSP54_THREAD_SCHED=parallel \
DSP54_THREAD_WINDOW=64 DSP54_JIT=0 GSM_BTS_CIPHER=A5/1 \
DSP54_SYNC_STATS=1 MDILOG=1 SIM_PROFILE=default \
./build/dct3_boot_trace "$firmware" 155000000
```

Check the handset's `06 0D 00` channel release report, then
`REG-RESULT` through the idle interval. The observer reports the
current RTC at each bin boundary. Read per-thread CPU counters
separately from the main-owner wait API.

## Audio follow-up

Keep ROM4 and ROM6 audio command handling in their respective state
machines. The event backend already handles the ROM4 short-command
doorbell and the ROM6 COBBA control mailbox. These paths cover
acknowledgements and codec register changes. Sample transport is the
next boundary. The timestamped PCM publisher in
`src/machine/dsp_domain.c` currently binds only to C54x co-simulation.
Use the same codec-facing sample interface for event DSP output so
the frontend receives the same frame timestamps, rate, and samples.
The legacy HLE tone reader synthesizes from MCU memory and is outside
this comparison.

Compare raw codec words and host PCM separately. The co-simulation
bridge applies the COBBA DAC conversion and earpiece attenuation, and
sets the ROM6 polarity at the presentation boundary. Reuse those
device-side transforms and drain the event worker's output on the
existing audio owner. On capture, preserve the input callback's
distinction between an absent source and a valid silent sample.

Start with the ROM4 and ROM6 keypad tone traces. Record the MDI or
short-mailbox command, the DSP interrupt acknowledgement, codec
enable, first and last PCM frame, and interruption by the next key.
Advance the worker from the observed mailbox and codec frame events.
Use the stock 3310 recording, playback, and long-Soft1 replays for the
ROM6 voice-tag phase. Compare the `0x53`/`0x9E` exchange, microphone
window, result and playback against the co-simulation baseline.
Include a nonmatching input to verify the handset can reject a word.

The first keypad comparison is queued for the stock 5110 v5.30 and
3310 v5.79, with the same replay and EEPROM in each backend pair.
The local observer records the sample timestamp and rate at the host
audio interface. The co-simulation capture also records the held
McBSP output word at each codec frame. This lets the comparison
attribute audio to the codec or the host mixer.

The first four-run comparison completed with zero resets. Co-simulation
emitted 8 kHz codec-owned audio after each key on both handsets, while
the event worker emitted no host samples in those windows. The current
event worker clocks keypad tones from the COBBA mailbox. For raw
co-simulation comparisons, the voice frame trace reads the held transmit
word from the McBSP frame boundary. The generic diagnostic memory peek
returned zero for stock ROM4 even during audible output.
