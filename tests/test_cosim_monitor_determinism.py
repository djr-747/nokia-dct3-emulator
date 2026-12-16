#!/usr/bin/env python3
"""Compare 5110 GUI-off/on runs under the same snapshot contract.

Host-only MCORE and RF fields are normalised. The DSP writer must zero
its own borrowed pointers and reserved slots. Compare all DSP bytes and
the complete architectural ARM, RAM, MAD2, RF and SIM components.
"""

from __future__ import annotations

import hashlib
import json
import os
from pathlib import Path
import re
import struct
import subprocess
import sys
import tempfile
from typing import Dict, Iterable, Mapping, MutableSequence, Sequence, Tuple


PROFILE_NAME = os.environ.get("COSIM_MONITOR_PROFILE", "5110").lower()
PROFILE_DEFAULTS = {
    # Snapshot before HAGAR's PA09 scheduler becomes active: the current
    # snapshot codec rejects that mode. Continue both observers through
    # the normal 100M setup budget and compare the complete native MDI
    # transcript as well. The separate setup-chain gate checks admission.
    "3310": {
        "firmware": "firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls",
        "step": 5000000,
        "budget": 100000000,
        "continue": True,
        "mdi_protocol": True,
        "canonical_scope": "pre-radio boot",
        "physical": False,
    },
    "5110": {
        "firmware": "firmware/5110/NSE-1/v5.30/Nokia 5110 NSE-1 v5.30 A.fls",
        "step": 5000000,
        "physical": False,
    },
    # The snapshot is taken before the keypad replay starts, while the
    # process-local peer is quiescent; SNAPSHOT_CONT keeps each A/B run alive
    # through the same six-key MO setup and its physical call admission.
    "5110-mo-call": {
        "firmware": "firmware/5110/NSE-1/v5.30/Nokia 5110 NSE-1 v5.30 A.fls",
        "step": 5000000,
        "budget": 600000000,
        "physical": False,
        "live_peer": True,
        "canonical_scope": "pre-replay idle",
        "replay_duration": 6500000,
        "replay": [
            {"key": "1", "cycle": 1550000000},
            {"key": "2", "cycle": 1570000000},
            {"key": "3", "cycle": 1590000000},
            {"key": "4", "cycle": 1610000000},
            {"key": "5", "cycle": 1630000000},
            {"key": "soft1", "cycle": 1660000000},
        ],
    },
    "6150": {
        "firmware": "firmware/6150/NSM-1/v5.23/Nokia 6150 NSM-1 v5.23 A.fls",
        "step": 60000000,
        "physical": True,
        # Serial-hold (3210 wedge fix, landed 2026-10-08) supersedes the F1
        # one-liner revert: ctsi_frame_serial_hold() keeps RX-closed long
        # ticks (L1 timekeeping the fw scheduler is calibrated on; withholding
        # them drifts RX phase 656 qs by 60M steps) and holds only the wedge
        # conjunction (long period + RX closed + McBSP0 codec transfer in
        # flight). The physical LU/ACK pair returns to its pre-F1 steps
        # (lu 51223461 -> 51226003, ack 51410279 -> 51412830; same LU fns
        # 2346/2349, same consume cursors 169->170/170->187 at steps
        # 51226004/51226301, same ACK payload). Off/on state remains
        # canonical-identical under the monitor A/B.
        # Retain the prior exact LU observation as the lower boundary for the
        # scheduler-side cursor-consume rows; MDILOG=2 does not expose payload.
        # The retained report pins 51413004. A newer off capture reached the
        # same payload at 51413615 (+611), as it passed this exact ACK check
        # before failing its consume-window check; paired on confirmation is
        # not retained, so keep the observed off step explicit pending rerun.
        # The synth-discriminator default-on (honest incoherent noise on
        # off-carrier dwells instead of exact zeros) moves the same payload
        # to 51412876 (-739, same LU fns/cursors): the DSP scan schedule
        # tightens by a fraction of a frame on honest input. The consume
        # pair moves with it (169->170/170->187 at 51225883/51226180,
        # both -121), so the lower edge keeps its historical consume-minus-
        # one position.
        # The FCCH-origin phase snap (hunt-completion origin resolves back
        # to the most recent FCCH frame so the +52-frame SCH schedule lands
        # on an SCH burst) moves the same payload to 51413615 (+739, same
        # LU fns/cursors, same ACK payload, off/on identical): the capture
        # schedule re-anchors to the previously observed off step. The
        # consume pair moves with it (169->170/170->187 at
        # 51226578/51226875, both +695), so the lower edge keeps its
        # historical consume-minus-one position.
        # Assigned SDCCH idle bursts now protect their TN1 leading samples
        # from overlapping TS0 receiver padding. This changes the exact ACK
        # by +17 instructions, with unchanged LU frames/payload. Narrow
        # counterfactuals restore the old pin only when that priority repair
        # is reverted; the diagnostic getter has no effect. Current off/on
        # canonical state and all protocol outcomes match. Consume starts
        # at51226595, so retain the consume-minus-one lower boundary.
        # The native receive-window changes advance the same ACK and both
        # consume rows. The matched monitor-off/on runs preserve frames,
        # payload and canonical state.
        # Preserving P10 at SCH handoff moves the first consume to
        # 51201570 and the ACK to 51385078. The common FCCH origin moves
        # those events to 51201658 and 51385178. Both monitor settings
        # agree on the physical LU frames, cursors, ACK and snapshot state.
        # With the NSM-1 HookDet pull-up the two monitor modes still
        # deliver the same physical frames and ACK payload. Consumption
        # now starts at 51181140 and the ACK is published at 51364782.
        # Elapsed DSP grants and guest CLKMD shift the MCU steps and
        # ring cursors. Monitor-off/on still agree on frames 2346/2349,
        # the ACK payload and all canonical snapshot sections.
        # Assigned SACCH sampling and the clean FIRE result advance the
        # consume pair to 51160293/51160590 and the ACK to 51343539.
        # Restoring the previous SACCH sampler and PA38 status reproduces
        # the prior exact pins with the same air frames and ACK payload.
        # NSM-1 v5.23 with the BLS-2 reads both records 10,136 steps
        # later. On the same executable VBATT=0x2C0 and BSI=0x150 restore
        # the previous pair and ACK. Air frames and payload stay identical.
        # Native C54x and SIM, NSM-1 v5.23. Both monitor settings retain
        # frames 2346/2349, the 297-step cursor interval and the full ACK.
        # The reads shift by 247 MCU instructions and the ACK by 266.
        # Factory NSM-1 has no saved-channel probe. With the P04 receive
        # lead the first SCH decodes on frame 1214. The location update
        # still uses 2346/2349 and the same ACK. The shorter boot changes
        # both ring cursors and the MCU timestamps. Keep the exact reads.
        "lu_consumes": [(169, 170, 51065923), (170, 187, 51066220)],
        "lu_block_fn": 2346,
        "lu_delivery_fn": 2349,
        "ack_step": 51248936,
        "ack_data": "00800321012B2B2B2B2B2B2B2B2B2B2B2B2B2B2B2B2B2B2B2B",
    },
}
if PROFILE_NAME not in PROFILE_DEFAULTS:
    raise ValueError(f"unsupported monitor determinism profile: {PROFILE_NAME}")
PROFILE = PROFILE_DEFAULTS[PROFILE_NAME]
REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_OUTDIR = REPO_ROOT / "tmp" / "cosim-monitor-determinism"
OUTDIR = Path(os.environ.get(
    "COSIM_MONITOR_OUT", str(DEFAULT_OUTDIR))) / PROFILE_NAME
KEEP_RAW = os.environ.get("COSIM_MONITOR_KEEP_RAW", "0") == "1"
STEP = int(os.environ.get("COSIM_MONITOR_STEP", str(PROFILE["step"])), 0)
BUDGET = int(os.environ.get(
    "COSIM_MONITOR_BUDGET", str(PROFILE.get("budget", STEP + 1000000))), 0)
FIRMWARE = Path(os.environ.get("COSIM_MONITOR_FIRMWARE", PROFILE["firmware"]))
OFF_BIN = Path(os.environ.get("COSIM_MONITOR_OFF_BIN", "build/dct3_boot_trace"))
ON_BIN = Path(os.environ.get("COSIM_MONITOR_ON_BIN", "build/dct3_boot_trace_gui"))
TIMEOUT = float(os.environ.get("COSIM_MONITOR_TIMEOUT", "300"))
LIVE_PEER_SCRIPT = OUTDIR / "live-peer-status.script"

# Current live-layout contracts, checked against the bytes written by the
# snapshot producers.  These are offsets in the payload, not file offsets.
# Flash protection geometry adds 24 bytes to the embedded Mad2 FlashState;
# fields after flash and sizeof(Dct3Machine) move together. The COBBA snapshot's
# internal fish pointer offset is independent of the machine payload layout.
# Persisted COBBA growth is 568 bytes: the production FCCH signal adds 448
# bytes, its physical-consumption ledger and reset generation add 56 bytes,
# and the per-FIFO-entry hidden-feed marker adds 64 bytes (RF_FIFO_WORDS).
# Snapshot tests round-trip the ledger/reset generation/marker; the RF field
# list serializes the full CobbaRfState, including the FCCH signal.
# 2026-10-26 re-pin (measured): +32 = capture image/frame tracking for the
# 5190 exhausted-image advance (cobba_latch.c) plus dirty-tree struct growth
# (RACH rearm cells, off-channel noise flag). 5130 control still camps at the
# identical step, so the growth is padding/fields, not behavior.
# 2026-10-29 re-pin (measured): -8. The Oct-26 constants never matched a
# clean checkout (overlay probe: clean pin state 498024, current clean HEAD
# 498032). The committed delta is CobbaRfCaptureImage + uint64 frame
# (5190 FCCH work), which propagates +8 through radio/state/machine; the
# sch_diff removal in radio.h is padding-absorbed (CobbaHandset unchanged).
# Dsp54BridgeCtx growth stays outside the MCORE payload.
# 2026-10-30 re-pin (measured): +16. FwAddrs gains origimei_slot (u32) +
# chunk_descs[4] (4xu32) for the OrigIMEI/self-test provisioners; Mad2
# embeds FwAddrs by value (mad2.h), so Mad2 241240 -> 241256 and the whole
# downstream MCORE map shifts +16. No DSP-ctx/coverage change (probe:
# ctx/core/fish offsets identical).
# 2026-11-08 re-pin (measured, uncommitted f-series tree): MCORE +24
# (mad2-region payload growth upstream of pcm_rate), DSP cache +40
# (495576 -> 495616; Dsp54BridgeCtx rom6_acq_* probe counters et al),
# fish pointer +8. Compiler-derived actuals; capture-compare stage below
# is the behavioural check.
# 2026-11-12: 8998eeff added shared_rx_next to the TX lane collector.
# Its uint16_t plus alignment expands the collector by8, shifting the fish
# pointer and downstream MCORE fields. Removing only that member from a
# temporary header reproduces all four former pins exactly.
# 2026-11-15 re-pin (measured): +8. Buzzer stale-carrier fix appends
# audio_last_codec_cyc (u64) after audio_last_cyc; everything downstream of
# 239752 shifts +8. No DSP-ctx/coverage change (probe: ctx/core/fish offsets
# identical); the new field joins the host-audio normalization mask.
# 2026-11-16 re-pin (measured): +8. W3 lean adds poll_enabled (int) to
# NativeD2mObserver next to supplied_valid (4+4, no padding); everything
# downstream of the observer shifts +8. Upstream Mad2/audio pins untouched
# (failure listed only the five downstream values); capture-compare below
# is the behavioural check.
# 2026-11-16 re-pin (measured): +8. T3 appends domain_rt (void*) at the
# very tail of Dct3Machine; nothing upstream moves — only mcore_len and
# the DSP-cache end (= len) shift. Runtime pointer is never serialized
# (snapshot pod forces it NULL), so only the size accounting changes.
# 2026-11-17 re-pin (measured): +128. RT9 spaces the worker-owned
# Mad2.dsp_steps away from both main-owned neighbours with two64-byte guards.
# All listed Mad2 fields follow those guards; every downstream MCORE pin
# moves by128. The normalized fields and their widths are unchanged.
# 2026-11-17 RT16 measured re-pin: +128. Two64-byte guards isolate
# dsp_hle_quiet from main-owned Timer0 fields. Every pin below follows it;
# normalized fields and widths remain unchanged.
# The frontend PWM sink follows domain_rt. Confirm its exact host pointer
# extent separately so the DSP cache mask cannot grow into guest state.
# 2026-11-22 compiler-probed re-pin: timed flash state adds 8688 bytes.
# Host-only spans retain their exact widths; new flash state stays compared.
# 2026-11-22 re-pin (measured): +8. The Internet handset-link production
# port adds one GsmLinkEndpoint* (link_port) to GsmBtsState; everything
# downstream of the BTS state shifts +8. The pointer is NULL-inert by
# default, detaches on snapshot restore, and never enters the image
# (identical-image save comparison covers bound/unbound).
# CSD transmit and receive state add 6168 bytes to the COBBA region.
# Cipher and receive-window state add 1496 more bytes. The authoritative
# COBBA comparison still includes all of the new state.
# Receive dwell, retune anchor and burst gain add 72 bytes to the radio.
# The serialized alternate-cell state adds 40 bytes inside the BTS region.
# Schema 13 skips the card and host reader. The remaining UART
# moves the later MCORE fields by 424 bytes on this ABI.
# The pre-mix codec callback follows the buzzer callback. The snapshot
# writer leaves both host bindings zero in the machine pod.
MCORE_LEN = 515288
MCORE_COBBA_RF = (254688, 506304)       # reserved; authoritative COBBA follows
# Exact host-only Mad2 audio fields that differ when the SDL sink is attached.
# Keep the surrounding mixer/RF/audio state in the comparison.
MCORE_AUDIO_HOST_FIELDS = [
    (248680, 248688),                    # pcm_rate (double)
    (248688, 248696),                    # audio_last_cyc
    (248696, 248704),                    # audio_last_codec_cyc (stale-carrier cursor)
    (248704, 248712),                    # audio_rf_last_cyc
    (248748, 248749),                    # pcm_codec_seen
]
MCORE_PCM_SOURCE = (250640, 250656)    # Mad2 host input callback/latch
MCORE_DSP_SELECT = (250656, 250664)    # DspOps host function-table pointer
MCORE_DSP_CACHE = (512792, 515272)      # derived DspHostServices cache/pointers
MCORE_BUZZER_SINK = (515272, 515280)
MCORE_CODEC_SINK = (515280, 515288)
COBBA_FISH_FRAMES_PTR = (112608, 112616)  # tch_audio.fish_frames host pointer

DSP_HEADER = 16
# v41 removes the bridge's RACH retry-backoff state; v42 persists the ROM6
# fine-counter rollover count; v43 appends the P0C readback latch; v44
# appends the P13 readback latch; v45 persists the mailbox post baseline;
# v46 gives ROM4 independent PA1/PA2 state without changing the layout;
# v48 persists the ROM4 receive IRQ owner and pending TS0 capture;
# v49 records a pending PA04 measurement in DSP clocks;
# v50 stores the native coded xCCH TX collector before the core blob;
# v51 persists the last ROM6 counter match.
# v52 stores P0F assignment history. v53 through v59 add AccIF serial
# state and the MU4 link, keys and controller. Compare all of that state
# and require the live-board pointer to be null in a saved context.
# v60 appends the borrowed service cable. Reject a live UART binding
# before comparing architectural state, just as for the MU4 board.
# v61 replaces the old nested interpreter dump with a pointer-free
# device image. v62 includes ROM4 PRAM. v63 removes retired host slots.
DSP_VERSION = 63
MCORE_RUNTIME_IDENTITY = (250668, 250687)  # current typed 19-byte member

# These host wiring fields must be zero in the image. Their offsets and
# widths are compiler-derived from production structures, not snapshots.
DSP_CTX_HOST_FIELDS = (
    'owner',
    'dsp',
    'p39.block_commit_cb',
    'p39.block_commit_opaque',
    'tick_svc.mem.base',
    'tick_svc.irq.raise_irq',
    'tick_svc.irq.raise_fiq',
    'tick_svc.irq.ctx',
    'tick_svc.radio.rf',
    'rach_service.bts',
    'rach_service.radio',
    'rach_service.handset',
    'rach_service.obs',
    'rach_service.bts_on',
    'rach_service.bts_phase_qs',
    'rach_service.ctsi_oracle',
    'rach_service.ctsi_bcch_sch',
    'rach_service.log_on',
    'rach_service.lcg',
    'rach_service.bts_locked',
    'rach_service.bts_emit_qs',
    'rach_service.ctsi_sync_pending',
    'rach_service.ctsi_release_resync',
    'rach_service.bts_lock_fn',
    'rach_service.bts_lock_read',
    'rach_service.tx_iq_observer',
)
DSP_CTX_ZERO_FIELDS = ('sem.rf_runtime', 'accessory.controller.board',
                       'accessory.external')
DSP_LAYOUT: Dict[str, int] = {}

# The MCORE pod omits the card and reader. The COBBA payload starts with
# CobbaRfState. Compile against current headers/serializer so layout drift
# cannot cause unrelated bytes to be normalized accidentally.
LAYOUT_HELPER_SOURCE = r'''
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#include "machine/machine.h"
#include "machine/cobba_snapshot.c"
#include "dsp/c54x/dsp54_bridge_internal.h"
#include "dsp/c54x/dsp54_device.h"

int main(void)
{
    /* Schema 13 packs MCORE around the separately serialized card and the
       host-only reader. Project offsets into that payload before comparing
       them to the reviewed host masks. Never skip any UART bytes. */
    const size_t sim_end = offsetof(Dct3Machine, mad2.sim) + sizeof(SimState);
    const size_t hole = sim_end - offsetof(Dct3Machine, mad2.sim.card);
#define CORE_AT(member) (offsetof(Dct3Machine, member) - \
        (offsetof(Dct3Machine, member) >= sim_end ? hole : 0))
    printf("mcore_len=%zu\n", sizeof(Dct3Machine) - hole);
    printf("cobba_start=%zu cobba_end=%zu\n",
           CORE_AT(cobba_rf),
           CORE_AT(cobba_rf) +
               sizeof(((Dct3Machine *)0)->cobba_rf));
    printf("pcm_rate=%zu pcm_rate_end=%zu audio_last=%zu audio_last_end=%zu "
           "audio_last_codec=%zu audio_last_codec_end=%zu "
           "audio_rf_last=%zu audio_rf_last_end=%zu codec=%zu codec_end=%zu\n",
           CORE_AT(mad2.pcm_rate),
           CORE_AT(mad2.pcm_rate) +
               sizeof(((Dct3Machine *)0)->mad2.pcm_rate),
           CORE_AT(mad2.audio_last_cyc),
           CORE_AT(mad2.audio_last_cyc) +
               sizeof(((Dct3Machine *)0)->mad2.audio_last_cyc),
           CORE_AT(mad2.audio_last_codec_cyc),
           CORE_AT(mad2.audio_last_codec_cyc) +
               sizeof(((Dct3Machine *)0)->mad2.audio_last_codec_cyc),
           CORE_AT(mad2.audio_rf_last_cyc),
           CORE_AT(mad2.audio_rf_last_cyc) +
               sizeof(((Dct3Machine *)0)->mad2.audio_rf_last_cyc),
           CORE_AT(mad2.pcm_codec_seen),
           CORE_AT(mad2.pcm_codec_seen) +
               sizeof(((Dct3Machine *)0)->mad2.pcm_codec_seen));
    /* The canonical mask includes tail padding before dsp_selected. */
    printf("pcm_source=%zu pcm_source_fields_end=%zu pcm_source_end=%zu\n",
           CORE_AT(mad2.pcm_source),
           CORE_AT(mad2.pcm_source_valid_mask) +
               sizeof(((Dct3Machine *)0)->mad2.pcm_source_valid_mask),
           CORE_AT(dsp_selected));
    printf("dsp_selected=%zu dsp_selected_end=%zu\n",
           CORE_AT(dsp_selected),
           CORE_AT(dsp_selected) +
               sizeof(((Dct3Machine *)0)->dsp_selected));
    printf("runtime_identity=%zu runtime_identity_end=%zu\n",
           CORE_AT(runtime_identity),
           CORE_AT(runtime_identity) +
               sizeof(((Dct3Machine *)0)->runtime_identity));
    printf("dsp_host_start=%zu\n", CORE_AT(dsp_svc_magic));
    printf("buzzer_sink=%zu buzzer_sink_end=%zu\n",
           CORE_AT(buzzer_control_sink),
           CORE_AT(buzzer_control_sink) +
               sizeof(((Dct3Machine *)0)->buzzer_control_sink));
    printf("codec_sink=%zu codec_sink_end=%zu\n",
           CORE_AT(codec_output_sink),
           CORE_AT(codec_output_sink) +
               sizeof(((Dct3Machine *)0)->codec_output_sink));
#undef CORE_AT
    /* These are comparison inputs, never host masks. The radio snapshot
       includes both the RF structure and the field table. Derive the
       duplicate cursor offset from the writer, in declaration order. */
    static CobbaRfState sample;
    CobbaRfState *st = &sample;
    size_t pos = sizeof sample, duplicate = 0;
    const size_t cursor = offsetof(CobbaRfState, radio.p1_stream.assignment_generation);
    _Static_assert(sizeof sample.radio.p1_stream.assignment_generation == 4, "P1 cursor");
    _Static_assert(sizeof sample.radio.p1_generation == 8, "P1 generation");
    _Static_assert(sizeof sample.radio.rx_assignment.valid == 1, "RX validity");
#define SCAN(f) do { \
    if ((void *)&(f) == (void *)&st->radio.p1_stream) \
        duplicate = pos + cursor - offsetof(CobbaRfState, radio.p1_stream); \
    pos += sizeof(f); \
} while (0);
    COBBA_RF_SNAPSHOT_FIELDS(SCAN)
#undef SCAN
    if (pos != cobba_rf_snapshot_size() || !duplicate) return 2;
    printf("p1_generation=%zu p1_assignment=%zu p1_duplicate=%zu rx_valid=%zu\n",
           offsetof(CobbaRfState, radio.p1_generation), cursor, duplicate,
           offsetof(CobbaRfState, radio.rx_assignment.valid));
#define UART_FIELD(f) _Static_assert(sizeof(((SimState *)0)->f) == 2 && \
        offsetof(SimState, f) + 2 <= offsetof(SimState, card), "UART index"); \
    printf("uart_" #f "=%zu\n", offsetof(SimState, f))
    UART_FIELD(rx_head);
    UART_FIELD(rx_tail);
    UART_FIELD(rx_stage_head);
    UART_FIELD(rx_stage_tail);
    UART_FIELD(tx_len);
    UART_FIELD(apdu_len);
#undef UART_FIELD
    const size_t fish = offsetof(CobbaRfState, radio.tch_audio.fish_frames);
    printf("fish_start=%zu fish_end=%zu snapshot_len=%zu\n",
           fish,
           fish +
               sizeof(((CobbaRfState *)0)->radio.tch_audio.fish_frames),
           cobba_rf_snapshot_size());
    printf("dsp_ctx_len=%zu dsp_tx_len=%zu device_len=%zu pointer_bytes=%zu "
           "little_endian=%u\n", sizeof(Dsp54BridgeCtx), sizeof(Dsp54CodedXcchTxRuntime),
           dsp54_device_state_size(), sizeof(void *),
           (unsigned)(*(const uint8_t *)&(const uint16_t){1}));
#define HOST_SLOT(type, label, member) do { \
    _Static_assert(sizeof(((type *)0)->member) == sizeof(void *), \
                   "reviewed host field is no longer pointer-sized"); \
    printf(label "=%zu " label "_end=%zu\n", offsetof(type, member), \
           offsetof(type, member) + sizeof(((type *)0)->member)); \
} while (0)
#define HOST_FIELD(type, label, member) do { \
    _Static_assert(__builtin_classify_type(((type *)0)->member) == 5, \
                   "reviewed host field is no longer a pointer"); \
    HOST_SLOT(type, label, member); \
} while (0)
    /* DSP_HOST_FIELDS */
#undef HOST_FIELD
#undef HOST_SLOT
    return 0;
}
'''


def dsp_layout_helper_source() -> str:
    fields = []
    for prefix, type_name, members in (
            ("ctx", "Dsp54BridgeCtx", DSP_CTX_HOST_FIELDS),
            ("zero", "Dsp54BridgeCtx", DSP_CTX_ZERO_FIELDS)):
        for member in members:
            label = prefix + "_" + member.replace(".", "_")
            fields.append(f'HOST_FIELD({type_name}, "{label}", {member});')
    return LAYOUT_HELPER_SOURCE.replace("/* DSP_HOST_FIELDS */",
                                        "\n    ".join(fields))


def current_dsp_writer_guard(root: Path) -> None:
    """Fail before capture if the private writer envelope changed.

    Sizes and host member locations are compiler-derived; these source checks
    recognize only the audited current writer envelope.
    """
    bridge = (root / "src/dsp/c54x/dsp54_bridge_snapshot.c").read_text()
    checks = (
        (bridge, rf"#define\s+DSP54_SNAP_VERSION\s+{DSP_VERSION}u\b"),
        (bridge, rf"#define\s+DSP54_SNAP_HDR\s+{DSP_HEADER}u\b"),
        (bridge, r'#define\s+DSP54_SNAP_MAGIC\s+"D54SNAP\\0"'),
        (bridge, r"return dsp54_device_save\(c->dsp,"),
    )
    if any(re.search(pattern, source) is None for source, pattern in checks):
        fail("DSP writer envelope changed; review the current reader contract")


def dsp_host_ranges(prefix: str, fields: Sequence[str]):
    return [(DSP_LAYOUT[prefix + "_" + member.replace(".", "_")],
             DSP_LAYOUT[prefix + "_" + member.replace(".", "_") + "_end"])
            for member in fields]


def fail(message: str) -> "NoReturn":
    raise RuntimeError(message)


def layout_guard() -> None:
    """Compile the production layouts before normalizing snapshot bytes."""
    root = Path(__file__).resolve().parents[1]
    current_dsp_writer_guard(root)
    mode = os.environ.get("COSIM_MONITOR_C54X_BUILD", "lean")
    if mode not in ("lean", "diag"):
        fail(f"unsupported monitor C54X build mode {mode!r}")
    compiler = os.environ.get("CC", "cc")
    with tempfile.TemporaryDirectory(prefix="cosim-layout-") as tmp:
        work = Path(tmp)
        source = work / "layout_guard.c"
        binary = work / "layout_guard"
        source.write_text(dsp_layout_helper_source(), encoding="utf-8")
        command = [compiler, "-std=gnu11", "-O0", "-Isrc",
                   "-Ithird_party/mgba-arm/include", "-Itools",
                   "-Isrc/dsp/c54x",
                   f"-DC54X_DIAGNOSTIC_BUILD={int(mode == 'diag')}",
                   "-ffunction-sections", "-fdata-sections",
                   str(source), "src/dsp/c54x/dsp54_device_state.c",
                   "-Wl,--gc-sections", "-o", str(binary)]
        try:
            built = subprocess.run(command, cwd=root, text=True,
                                   stdout=subprocess.PIPE,
                                   stderr=subprocess.PIPE, timeout=30)
        except (OSError, subprocess.TimeoutExpired) as exc:
            fail(f"layout guard compiler unavailable: {exc}")
        if built.returncode != 0:
            detail = built.stderr.strip()[-4000:]
            fail(f"layout guard compile failed: {detail}")
        try:
            probe = subprocess.run([str(binary)], cwd=root, text=True,
                                   stdout=subprocess.PIPE,
                                   stderr=subprocess.PIPE, timeout=10)
        except (OSError, subprocess.TimeoutExpired) as exc:
            fail(f"layout guard probe failed: {exc}")
        if probe.returncode != 0:
            fail(f"layout guard probe exited {probe.returncode}: "
                 f"{probe.stderr.strip()[-4000:]}")

    values: Dict[str, int] = {}
    try:
        for line in probe.stdout.splitlines():
            for item in line.split():
                name, value = item.split("=", 1)
                values[name] = int(value, 10)
    except (ValueError, TypeError) as exc:
        fail(f"layout guard output malformed: {exc}: {probe.stdout!r}")

    expected = {
        "pointer_bytes": 8,
        "little_endian": 1,
        "mcore_len": MCORE_LEN,
        "cobba_start": MCORE_COBBA_RF[0],
        "cobba_end": MCORE_COBBA_RF[1],
        "pcm_rate": MCORE_AUDIO_HOST_FIELDS[0][0],
        "pcm_rate_end": MCORE_AUDIO_HOST_FIELDS[0][1],
        "audio_last": MCORE_AUDIO_HOST_FIELDS[1][0],
        "audio_last_end": MCORE_AUDIO_HOST_FIELDS[1][1],
        "audio_last_codec": MCORE_AUDIO_HOST_FIELDS[2][0],
        "audio_last_codec_end": MCORE_AUDIO_HOST_FIELDS[2][1],
        "audio_rf_last": MCORE_AUDIO_HOST_FIELDS[3][0],
        "audio_rf_last_end": MCORE_AUDIO_HOST_FIELDS[3][1],
        "codec": MCORE_AUDIO_HOST_FIELDS[4][0],
        "codec_end": MCORE_AUDIO_HOST_FIELDS[4][1],
        "pcm_source": MCORE_PCM_SOURCE[0],
        "pcm_source_end": MCORE_PCM_SOURCE[1],
        "dsp_selected": MCORE_DSP_SELECT[0],
        "dsp_selected_end": MCORE_DSP_SELECT[1],
        "runtime_identity": MCORE_RUNTIME_IDENTITY[0],
        "runtime_identity_end": MCORE_RUNTIME_IDENTITY[1],
        "dsp_host_start": MCORE_DSP_CACHE[0],
        "buzzer_sink": MCORE_BUZZER_SINK[0],
        "buzzer_sink_end": MCORE_BUZZER_SINK[1],
        "codec_sink": MCORE_CODEC_SINK[0],
        "codec_sink_end": MCORE_CODEC_SINK[1],
        "fish_start": COBBA_FISH_FRAMES_PTR[0],
        "fish_end": COBBA_FISH_FRAMES_PTR[1],
    }
    missing = sorted(set(expected) - set(values))
    if missing:
        fail(f"layout guard omitted values: {', '.join(missing)}")
    mismatches = [f"{name}={values[name]} expected {want}"
                  for name, want in expected.items()
                  if values[name] != want]
    if MCORE_DSP_CACHE[1] != values.get("buzzer_sink"):
        mismatches.append(f"dsp_host_end={MCORE_DSP_CACHE[1]} "
                          f"expected buzzer_sink={values.get('buzzer_sink')}")
    if values.get("pcm_source_fields_end", 0) > values.get("pcm_source_end", 0):
        mismatches.append("PCM source fields extend past their mask boundary")
    for field, width in (("p1_generation", 8), ("p1_assignment", 4),
                         ("p1_duplicate", 4), ("rx_valid", 1)):
        if values.get(field, -1) < 0 or values[field] + width > values["snapshot_len"]:
            mismatches.append(f"invalid RF stream layout for {field}")
    if values.get("fish_end", 0) > values.get("snapshot_len", 0):
        mismatches.append("fish pointer range exceeds RF snapshot length")
    for prefix, fields, extent in (
            ("ctx", DSP_CTX_HOST_FIELDS, values.get("dsp_ctx_len", 0)),
            ("zero", DSP_CTX_ZERO_FIELDS, values.get("dsp_ctx_len", 0))):
        if extent <= 0:
            mismatches.append(f"layout guard omitted {prefix} extent")
        for member in fields:
            label = prefix + "_" + member.replace(".", "_")
            first = values.get(label, -1)
            last = values.get(label + "_end", -1)
            if first < 0 or last - first != 8 or last > extent:
                mismatches.append(f"invalid compiler-derived host member {label}")
    if mismatches:
        fail("layout guard mismatch: " + "; ".join(mismatches))
    DSP_LAYOUT.clear()
    DSP_LAYOUT.update(values)


def section_map(blob: bytes) -> Dict[str, Tuple[int, int, int]]:
    if len(blob) < 36 or blob[:8] != b"DCT3MACH":
        fail("bad machine snapshot header")
    version, nsec, flags = struct.unpack_from("<III", blob, 8)
    if version == 0 or flags != 0:
        fail(f"unsupported machine header version={version} flags={flags}")
    pos = 36
    out: Dict[str, Tuple[int, int, int]] = {}
    for _ in range(nsec):
        if pos + 16 > len(blob):
            fail("truncated machine section header")
        tag = blob[pos:pos + 8].rstrip(b"\0").decode("ascii", "replace")
        ver, length = struct.unpack_from("<II", blob, pos + 8)
        start = pos + 16
        end = start + length
        if end > len(blob) or tag in out:
            fail(f"bad or duplicate machine section {tag!r}")
        out[tag] = (start, length, ver)
        pos = end
    if pos != len(blob):
        fail("trailing machine snapshot bytes")
    return out


def nested_sections(blob: bytes, start: int, length: int) -> Dict[str, bytes]:
    pos = start
    end = start + length
    out: Dict[str, bytes] = {}
    while pos < end:
        if pos + 16 > end:
            fail("truncated MAD2 component header")
        tag = blob[pos:pos + 8].rstrip(b"\0").decode("ascii", "replace")
        _ver, n = struct.unpack_from("<II", blob, pos + 8)
        payload = pos + 16
        if payload + n > end or tag in out:
            fail(f"bad or duplicate MAD2 component {tag!r}")
        out[tag] = blob[payload:payload + n]
        pos = payload + n
    if pos != end:
        fail("trailing MAD2 component bytes")
    return out


def clear_ranges(buf: MutableSequence[int], ranges: Iterable[Tuple[int, int]], label: str) -> None:
    for lo, hi in ranges:
        if lo < 0 or hi < lo or hi > len(buf):
            fail(f"{label} normalization range {lo}:{hi} outside {len(buf)} bytes")
        buf[lo:hi] = b"\0" * (hi - lo)


def canonical_mad2(payload: bytes) -> bytes:
    comps = nested_sections(payload, 0, len(payload))
    if "MCORE" not in comps or len(comps["MCORE"]) != MCORE_LEN:
        fail(f"unexpected MCORE length {len(comps.get('MCORE', b''))}")
    core = bytearray(comps["MCORE"])
    for name, (start, end) in (("buzzer", MCORE_BUZZER_SINK),
                               ("codec", MCORE_CODEC_SINK)):
        if any(core[start:end]):
            fail(f"host {name} sink leaked into MCORE")
    # Normalize host-only fields. COBBA/DSP sections own the RF and DSP
    # image, and the machine edge reconstructs the runtime caches.
    clear_ranges(core, [
        *MCORE_AUDIO_HOST_FIELDS,
        MCORE_PCM_SOURCE,
        MCORE_DSP_SELECT,
        MCORE_COBBA_RF,
        MCORE_DSP_CACHE,
    ], "MCORE")
    out = bytearray()
    # Preserve component tags and payload lengths; canonicalize MCORE only.
    for tag, component in comps.items():
        chosen = bytes(core) if tag == "MCORE" else component
        out.extend(tag.encode("ascii") + b"\0" * (8 - len(tag)))
        out.extend(struct.pack("<II", 1, len(chosen)))
        out.extend(chosen)
    return bytes(out)


def canonical_cobba(payload: bytes) -> bytes:
    if len(payload) < COBBA_FISH_FRAMES_PTR[1]:
        fail(f"unexpected COBBA length {len(payload)}")
    out = bytearray(payload)
    # The COBBA section starts with a CobbaRfState copy. tch_audio is host-only
    # live-peer policy in gsm_radio_tch_audio_state.h.  The remaining RF/BTS
    # aggregate is retained byte-for-byte as the authoritative RF state.
    clear_ranges(out, [COBBA_FISH_FRAMES_PTR], "COBBA")
    return bytes(out)


def canonical_dsp(payload: bytes) -> bytes:
    if not DSP_LAYOUT:
        fail("DSP layout probe must run before reading snapshots")
    ctx_len = DSP_LAYOUT["dsp_ctx_len"]
    state_len = DSP_LAYOUT["device_len"]
    if state_len <= 0:
        fail("empty native device image")
    expected_len = DSP_HEADER + ctx_len + DSP_LAYOUT["dsp_tx_len"] + state_len
    if len(payload) != expected_len:
        fail(f"unexpected DSP payload length {len(payload)}, expected {expected_len}")
    if payload[:8] != b"D54SNAP\0":
        fail("bad D54SNAP magic")
    version, stored_ctx_len = struct.unpack_from("<II", payload, 8)
    if version != DSP_VERSION or stored_ctx_len != ctx_len:
        fail(f"unsupported D54SNAP version/context {version}/{stored_ctx_len}")
    # Encoders must clear process-local state before handing out the image.
    for prefix, members in (("zero", DSP_CTX_ZERO_FIELDS), ("ctx", DSP_CTX_HOST_FIELDS)):
        for member, (first, last) in zip(members, dsp_host_ranges(prefix, members)):
            if any(payload[DSP_HEADER + first:DSP_HEADER + last]):
                fail(f"DSP snapshot contains live host state in {member}")
    return payload


def canonical_sections(blob: bytes) -> Dict[str, bytes]:
    sections = section_map(blob)
    out: Dict[str, bytes] = {}
    for tag, (start, length, _ver) in sections.items():
        payload = blob[start:start + length]
        if tag == "MAD2":
            out[tag] = canonical_mad2(payload)
        elif tag == "COBBA":
            out[tag] = canonical_cobba(payload)
        elif tag == "DSP":
            out[tag] = canonical_dsp(payload)
        else:
            # ARM, RAM, and SIM are architectural or machine-owned
            # state and must remain identical; no RAM-only shortcut is used.
            out[tag] = payload
    return out


def hashes(sections: Mapping[str, bytes]) -> Dict[str, str]:
    return {tag: hashlib.sha256(data).hexdigest() for tag, data in sections.items()}


def raw_diff_count(a: bytes, b: bytes) -> int:
    return sum(x != y for x, y in zip(a, b))


def run_case(name: str, binary: Path, gui: bool, snapshot: Path, log: Path) -> int:
    if not binary.exists():
        fail(f"missing {name} binary: {binary}")
    env = os.environ.copy()
    env.update({
        "DSP54_COSIM": "1",
        # Keep the A/B knob explicit.  The GUI run deliberately exercises the
        # opt-in observer/panel; the headless run proves its disabled path.
        "GUICOSIM": "1" if gui else "0",
        # These are capture-only traces used by the established LU/ACK oracle;
        # they do not alter the BTS/DSP state machine or inject a probe.
        "MDILOG": "2",
        "DSP54_RFLOG": "1",
        "DSP54_RACH_TRACE": "1",
        "DSP54_AGCH_TRACE": "1",
        "DSP54_RF_UA_TRACE": "1",
        "SNAPSHOT_AT": str(STEP),
        "SNAPSHOT_OUT": str(snapshot),
    })
    if PROFILE.get("live_peer"):
        env.update({
            "GSM_LIVE_PEER": "1",
            "GSM_LIVE_PEER_SCRIPT": str(LIVE_PEER_SCRIPT),
            "REPLAY": json.dumps(PROFILE["replay"], separators=(",", ":")),
            "REPLAYDUR": str(PROFILE["replay_duration"]),
            "SNAPSHOT_CONT": "1",
        })
    else:
        # Keep the existing idle A/B boundary focused on GUI monitoring.  The
        # native peer is intentionally excluded from those whole-machine
        # snapshots because its coordinator state is process-local.
        env["GSM_LIVE_PEER"] = "0"
    if PROFILE.get("continue"):
        env["SNAPSHOT_CONT"] = "1"
    if gui:
        # The live profile continues after its pre-replay snapshot with the
        # explicit RF panel/observer opt-in enabled.  GUIREALTIME avoids a
        # wall-clock throttle during this bounded replay.
        continued = PROFILE.get("live_peer") or PROFILE.get("continue")
        quit_at = BUDGET if continued else STEP + 1000000
        gui_env = {"GUI": "1", "GUIQUITAT": str(quit_at),
                   "SDL_VIDEODRIVER": "dummy", "SDL_AUDIODRIVER": "dummy"}
        if continued:
            gui_env.update({"GUIREALTIME": "0"})
        env.update(gui_env)
    cmd = [str(binary), str(FIRMWARE), str(BUDGET)]
    proc = subprocess.run(cmd, cwd=Path.cwd(), env=env, text=True,
                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                          timeout=TIMEOUT)
    log.write_text(proc.stdout, encoding="utf-8")
    if proc.returncode != 0:
        detail = "\n".join(proc.stdout.splitlines()[-8:])
        fail(f"{name} run failed rc={proc.returncode}; see {log}\n{detail}")
    if not snapshot.exists():
        fail(f"{name} run produced no snapshot; see {log}")
    return proc.returncode


def cleanup_raw_artifacts() -> None:
    """Keep the durable report while bounding large per-run artifacts."""
    if KEEP_RAW:
        return
    for name in ("off.snap", "on.snap", "off.log", "on.log",
                 "live-peer-status.script"):
        try:
            (OUTDIR / name).unlink()
        except FileNotFoundError:
            pass

def mdi_origin_matches(suffix: str, producer: str) -> bool:
    """Accept legacy MCU rows or the exact reviewed MDI origin metadata."""
    if not suffix:
        return producer == "mcu"
    fields = {}
    for token in suffix.split():
        key, sep, value = token.partition("=")
        if not sep or key in fields or key not in ("backend", "model", "rom"):
            return False
        fields[key] = value
    return fields == {"backend": "cosim", "model": "6150", "rom": "rom4"}


def protocol_outcome(log: str, name: str) -> Dict[str, Sequence[str]]:
    lines = [line.rstrip() for line in log.splitlines()]
    arm = [line for line in lines if "[gsm-live-peer] native peer armed " in line]
    recovery = [line for line in lines if line.startswith("HARNESS: recovery ")]
    # The completion line shares the prefix; select the record carrying the
    # serialized section sizes and exact capture step.
    snap = [line for line in lines
            if line.startswith("[mach] SNAPSHOT OUT ")
            and f"@{STEP} (dsp=" in line]
    bad = [line for line in lines if re.search(
        r"(?i)(?:\[postmortem\]|\bfatal\b|\breset request\b|\brebooting\b|\brejected)",
        line)]
    if PROFILE.get("live_peer"):
        if len(arm) != 1:
            fail(f"{name}: expected one native live-peer arm marker, got {len(arm)}")
    elif arm:
        fail(f"{name}: live peer opt-out was ignored: {arm[0]!r}")
    if len(recovery) != 1:
        fail(f"{name}: expected one recovery policy marker, got {len(recovery)}")
    if len(snap) != 1 or f"@{STEP} " not in snap[0]:
        fail(f"{name}: missing exact-step snapshot marker")
    if bad:
        fail(f"{name}: fatal/reset/rejected marker {bad[0]!r}")
    live = []
    replay = []
    if PROFILE.get("live_peer"):
        for line in lines:
            if line.startswith("[gsm-live-script] peer cycle="):
                normalized = re.sub(r"^\[gsm-live-script\] peer cycle=\d+ ", "", line)
                live.append(normalized)
            if line.startswith("REPLAY: key DOWN "):
                replay.append(line)
        if len(replay) != len(PROFILE["replay"]):
            fail(f"{name}: replay key count {len(replay)} differs from "
                 f"expected {len(PROFILE['replay'])}")
        if not any("state=mo-call " in marker for marker in live):
            fail(f"{name}: live peer never reached model-neutral state=mo-call")
    physical = []
    if PROFILE["physical"]:
        lu = []
        consumed_by_event = {}
        ack_by_event = {}
        for index, line in enumerate(lines):
            if line.startswith("[rf] LU-TRACE COMPLETE "):
                match = re.search(
                    r"\bseq=(\d+) block_fn=(\d+) delivery_fn=(\d+) "
                    r"owner=BTS-TIMELINE d2m=0$", line)
                if match:
                    lu.append((index, tuple(map(int, match.groups())), line))
            if (line.startswith("[mdi] mcu   d2m rcv CONSUMED ") or
                    line.startswith("[mdi] cosim d2m rcv CONSUMED ")):
                match = re.search(
                    r"CONSUMED (\d+)->(\d+) step=(\d+)"
                    r"(?:\s+mcu=(\d+))?(?:\s+(.*))?$", line)
                if match:
                    producer = "cosim" if line.startswith("[mdi] cosim ") else "mcu"
                    mcu_step, suffix = match.group(4), match.group(5) or ""
                    if mcu_step is not None and suffix and not suffix.startswith("backend="):
                        continue
                    if mdi_origin_matches(suffix, producer):
                        event = (int(match.group(1)), int(match.group(2)),
                                 int(match.group(3)),
                                 int(mcu_step) if mcu_step is not None else None)
                        consumed_by_event.setdefault(
                            event, (index, event[:3], line))
            if (line.startswith("[mdi] cosim m2d snd op=1B len=25 ") or
                    line.startswith("[mdi] mcu   m2d snd op=1B len=25 ")):
                match = re.search(
                    r"\bword=\d+\s+step=(\d+)\s+mcu=(\d+)\s+"
                    r"data=([0-9A-Fa-f]+)(?:\s+(.*))?$", line)
                if match:
                    producer = "cosim" if line.startswith("[mdi] cosim ") else "mcu"
                    step, mcu_step = int(match.group(1)), int(match.group(2))
                    data, suffix = match.group(3).upper(), match.group(4) or ""
                    if (mdi_origin_matches(suffix, producer) and
                            mcu_step == step - 1 and
                            data == PROFILE["ack_data"]):
                        event = (step, mcu_step, data)
                        # The MCU and co-sim observers may print the same ring
                        # record; treat that as one ACK, not two messages.
                        previous = ack_by_event.get(event)
                        if previous is None or producer == "cosim":
                            ack_by_event[event] = (index, step, data, line)
        consumed = list(consumed_by_event.values())
        ack = list(ack_by_event.values())
        expected_lu = (1, PROFILE["lu_block_fn"], PROFILE["lu_delivery_fn"])
        if len(lu) != 1 or lu[0][1] != expected_lu:
            fail(f"{name}: expected one physical LU completion {expected_lu}, "
                 f"got {[row[1] for row in lu]}")
        if len(ack) != 1 or ack[0][1] != PROFILE["ack_step"]:
            fail(f"{name}: expected exact ACK at step {PROFILE['ack_step']}, "
                 f"got {[(row[1], row[2]) for row in ack]}")
        between = [row for row in consumed
                   if lu[0][0] < row[0] < ack[0][0]]
        # The cursor trace records which ring words the MCU consumed.
        # Verify both movements and steps independently of the ACK payload.
        reads = [row[1] for row in between]
        if reads != PROFILE["lu_consumes"]:
            fail(f"{name}: expected LU to ACK reads {PROFILE['lu_consumes']}, "
                 f"got {reads}")
        physical = [f"LU_ACCEPT block_fn={lu[0][1][1]} "
                    f"delivery_fn={lu[0][1][2]}"]
        physical.extend(f"MCU_D2M_CONSUMED cursor={row[1][0]}->{row[1][1]} "
                        f"step={row[1][2]}" for row in between)
        physical.append(f"HANDSET_ACK step={ack[0][1]} data={ack[0][2]}")
    # The output path is intentionally different for the two runs; compare
    # the serialized sizes/hash fields from the exact-step record instead.
    marker = f"@{STEP} "
    snapshot = [line[line.index(marker):] for line in snap]
    result = {"arm": arm, "recovery": recovery, "snapshot": snapshot,
              "physical": physical, "live": live,
              "replay": [f"keys={len(replay)}"] if replay else []}
    if PROFILE.get("mdi_protocol"):
        # Compare a common completed-step prefix: the SDL quit boundary can
        # finish its current frame beyond the requested instruction budget.
        mdi = []
        for line in lines:
            if not line.startswith("[mdi] ") or \
                    "backend=cosim model=3310 rom=rom6" not in line:
                continue
            step = re.search(r"\bstep=(\d+)\b", line)
            if step and int(step[1]) <= BUDGET:
                mdi.append(line)
        if not any("cosim m2d snd op=" in line for line in mdi) or \
                not any("cosim d2m rcv op=" in line for line in mdi):
            fail(f"{name}: missing native M2D/D2M protocol records")
        if not any(int(re.search(r"\bstep=(\d+)\b", line)[1]) > STEP
                   for line in mdi):
            fail(f"{name}: no native protocol after the boot snapshot")
        result["mdi_protocol"] = mdi
    return result


def main() -> int:
    layout_guard()
    OUTDIR.mkdir(parents=True, exist_ok=True)
    if not FIRMWARE.exists():
        fail(f"missing firmware fixture: {FIRMWARE}")
    if PROFILE.get("live_peer"):
        LIVE_PEER_SCRIPT.write_text("0 status\n", encoding="utf-8")
    off_snap = OUTDIR / "off.snap"
    on_snap = OUTDIR / "on.snap"
    off_log = OUTDIR / "off.log"
    on_log = OUTDIR / "on.log"
    if os.environ.get("COSIM_MONITOR_SKIP_RUN") != "1":
        run_case("off", OFF_BIN, False, off_snap, off_log)
        run_case("on", ON_BIN, True, on_snap, on_log)
    for path in (off_snap, on_snap, off_log, on_log):
        if not path.exists():
            fail(f"missing comparison artifact: {path}")

    off_blob = off_snap.read_bytes()
    on_blob = on_snap.read_bytes()
    off_raw = section_map(off_blob)
    on_raw = section_map(on_blob)
    if set(off_raw) != set(on_raw):
        fail(f"section sets differ: {sorted(off_raw)} vs {sorted(on_raw)}")
    off_can = canonical_sections(off_blob)
    on_can = canonical_sections(on_blob)
    mismatches = []
    for tag in sorted(off_can):
        if off_can[tag] != on_can[tag]:
            mismatches.append((tag, raw_diff_count(off_can[tag], on_can[tag])))
    if mismatches:
        fail(f"canonical emulated-state mismatch: {mismatches}; see {OUTDIR}")

    off_protocol = protocol_outcome(off_log.read_text(encoding="utf-8", errors="replace"), "off")
    on_protocol = protocol_outcome(on_log.read_text(encoding="utf-8", errors="replace"), "on")
    if off_protocol != on_protocol:
        fail(f"protocol outcomes differ: off={off_protocol!r} on={on_protocol!r}")

    off_hash = hashlib.sha256(off_blob).hexdigest()
    on_hash = hashlib.sha256(on_blob).hexdigest()
    off_ch = hashes(off_can)
    on_ch = hashes(on_can)
    report = OUTDIR / "canonical-report.txt"
    with report.open("w", encoding="utf-8") as f:
        f.write(f"profile={PROFILE_NAME} firmware={FIRMWARE} step={STEP} budget={BUDGET}\n")
        f.write("monitor_knob=off:GUICOSIM=0 on:GUICOSIM=1\n")
        f.write(f"off_snapshot_sha256={off_hash}\n")
        f.write(f"on_snapshot_sha256={on_hash}\n")
        f.write("raw_snapshot_equal=0 (expected: host pointers/audio/pod bytes)\n")
        f.write("canonical_state_equal=1\nprotocol_outcome_equal=1\n")
        if PROFILE.get("live_peer"):
            f.write("canonical_state_scope=pre-replay idle; active MO call is "
                    "protocol-only because the snapshot guard rejects host-owned "
                    "peer state\n")
        if PROFILE.get("mdi_protocol"):
            f.write(f"canonical_state_scope={PROFILE['canonical_scope']}; "
                    f"native_mdi_protocol_scope=completed steps <= {BUDGET}\n")
            mdi = off_protocol["mdi_protocol"]
            digest = hashlib.sha256("\n".join(mdi).encode()).hexdigest()
            f.write(f"native_mdi_records={len(mdi)} sha256={digest}\n")
        if off_protocol["physical"]:
            f.write("physical_protocol_equal=1\n")
        f.write(f"canonicalized=MCORE audio={MCORE_AUDIO_HOST_FIELDS} "
                f"pcm_source={MCORE_PCM_SOURCE} dsp_selected={MCORE_DSP_SELECT} "
                f"duplicated_cobba_rf={MCORE_COBBA_RF} dsp_cache={MCORE_DSP_CACHE} "
                f"assert_zero_buzzer={MCORE_BUZZER_SINK} "
                f"assert_zero_codec={MCORE_CODEC_SINK}; "
                f"COBBA fish_frames={COBBA_FISH_FRAMES_PTR}; "
                f"D54SNAP context_host_fields={DSP_CTX_HOST_FIELDS} "
                f"device_bytes={DSP_LAYOUT['device_len']} "
                f"assert_zero={DSP_CTX_ZERO_FIELDS}\n")
        f.write("canonical_sha256:\n")
        for tag in sorted(off_ch):
            f.write(f"  {tag} off={off_ch[tag]} on={on_ch[tag]}\n")
        f.write("protocol:\n")
        f.write("  arm=disabled by GSM_LIVE_PEER=0\n"
                if not off_protocol["arm"] else
                f"  arm={off_protocol['arm'][0]}\n")
        f.write("  monitor_off=RF panel/tap disabled; monitor_on=RF panel/tap enabled\n")
        f.write(f"  recovery={off_protocol['recovery'][0]}\n")
        f.write(f"  snapshot={off_protocol['snapshot'][0]}\n")
        if off_protocol["replay"]:
            f.write(f"  replay={off_protocol['replay'][0]}\n")
        if off_protocol["live"]:
            f.write(f"  live_peer_final={off_protocol['live'][-1]}\n")
        for marker in off_protocol["physical"]:
            f.write(f"  {marker}\n")
    cleanup_raw_artifacts()
    print("cosim monitor determinism: ok")
    if PROFILE.get("live_peer"):
        print(f"profile={PROFILE_NAME} step={STEP} GUICOSIM=0/1 "
              "raw_snapshots_differ=expected "
              "canonical_state_equal=1(pre-replay-idle) "
              "protocol_equal=1(MO-call)")
    else:
        print(f"profile={PROFILE_NAME} step={STEP} GUICOSIM=0/1 "
              "raw_snapshots_differ=expected "
              "canonical_state_equal=1 protocol_equal=1")
    print(f"artifact={report}")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, RuntimeError, subprocess.TimeoutExpired) as exc:
        print(f"cosim monitor determinism: FAIL: {exc}", file=sys.stderr)
        raise SystemExit(1)
