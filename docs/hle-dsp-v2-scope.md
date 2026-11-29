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
4. Qualify the increment against the full repository guard and publish
   it after both profiles pass. Voice calls, SMS, and CSD/WAP are later
   increments with their own co-sim references and acceptance cases.

## Reference capture

Build the native trace tool with `make trace`. Run each handset from
cold boot with its matching DSP images and NVRAM. Use the shared software
SIM fixture, a clean environment, and a bounded log. These settings
select the reference worker and enable the synchronization summaries.

```sh
DSP54_COSIM=1 DSP54_EXEC=threaded DSP54_THREAD_SCHED=parallel \
DSP54_THREAD_WINDOW=64 DSP54_JIT=0 GSM_BTS_CIPHER=A5/1 \
DSP54_SYNC_STATS=1 MDILOG=1 SWSIM_FS=third_party/swsim/gsm.json \
./build/dct3_boot_trace "$firmware" 155000000
```

Check the handset's `06 0D 00` channel release report, then
`REG-RESULT` through the idle interval. The observer reports the
current RTC at each bin boundary. Read per-thread CPU counters
separately from the main-owner wait API.
