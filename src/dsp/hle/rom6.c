// mad2_dsp_rom6 — clean-room C rebuild of jmacato's reference DCT3 phone-side DSP.
//
// ===========================================================================================
// GSM network layer — CREDIT & ATTRIBUTION
// ---------------------------------------------------------------------------------------------
// The reactive-network model this module implements — the GSM 04.08 System-Information / paging /
// immediate-assignment / LAPDm block formats, the DSP<->MCU handshake sequencing, and (the crux)
// the REAL-FRAME-NUMBER scheduler that emits SCH/BCCH/CCCH at coherent GSM frame positions so a
// real DCT3 handset acquires and camps — was derived by studying the reference GSM-network and
// DCT3 DSP work published by github.com/jmacato. None of that project's source is used or copied
// here (it is C#; this is an independent clean-room C re-implementation for the DCT3 emulator).
// The protocol ground-truth and message-flow insight are theirs, and we gratefully credit it.
// ===========================================================================================
//
// When selected (ROM6NEW_REF=1 -> m->dsp_override) this engine IS the DSP: it OWNS read/write/tick.
// Boot/codeblock/SIML/self-test/keep-alive behaviour is a faithful mirror of the retired
// rom6_new scaffold (those
// already work); the NEW parts are the reference responder + the real-FN scheduler. STAGE 1 goal:
// get the firmware to ACQUIRE + SELECT our cell so MM leaves state 10. Registration is STAGE 2.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <limits.h>
#include <time.h>
#include "hw/mad2/mad2.h"   // Mad2 layout (public rom6_reset/queue_incoming only)
#include "models/model.h"
#include "dsp/hle/rom6.h"
#include "dsp/hle/rom6_csd_trace.h"
#include "dsp/host/dsp_services.h"   // DspHostServices: every hook's second parameter (10C flip)
#include "dsp/mdi/mdi.h"
#include "dsp/mdi/mdi_queue.h"
#include "mad2/cobba.h"
#include "gsm/bts/gsm_bts.h"
#include "gsm/bts/gsm_bts_hle.h"
#include "gsm/bts/gsm_bts_si.h"
#include "gsm/l1/gsm_pch.h"
#include "gsm/l2/gsm_ua.h"
#include "gsm/l3/gsm_mm.h"
#include "gsm/l3/gsm_mo_call.h"
#include "gsm/l3/gsm_mt_call.h"
#include "gsm/l3/gsm_sms.h"

// Single build/destroy point. Backend state is a Rom6Dsp owned by the dispatcher
// (DspOps.init allocates it, machine_dsp_ctx() roots it at Mad2.rom6); this zeroes
// one in place. The public rom6_reset() keeps the legacy Mad2* spelling for the
// machine boot path; the vtable reset hook below wraps the same init.
static void rom6_state_init(Rom6Dsp* r) {
    *r = (Rom6Dsp){0};
    r->nextBcchBroadcastCycle = UINT64_MAX;
    r->nextDedicatedCycle = UINT64_MAX;
    r->nextCsdDataCycle   = UINT64_MAX;
    r->nextDedicatedBlkReqCycle = UINT64_MAX;
    r->nextRachTxCycle = UINT64_MAX;
    r->nextIncomingPagingCycle = UINT64_MAX;
    r->wakeDeadline = UINT64_MAX;
    r->nextSmsReference = 0x40;
    // The SIM has not necessarily served EF_IMSI yet. Paging identity/group are
    // refreshed from the subscriber snapshot when an incoming service is actually
    // paged.
}

void rom6_reset(struct Mad2* m) {
    rom6_state_init(&m->rom6);
}

// ===========================================================================================
// Real-frame-number timing model — the big difference from a per-tick engine (the real fix).
// ===========================================================================================
// TIMING MODEL (2026-07-23 fix): the frame clock and every cadence are driven by the MCU's real
// monotonic cycle clock `m->rtc_mono` (DCT3_ARM_HZ = 13,000,000 cycles/s), NOT the per-instruction
// `m->dsp_steps` counter. dsp_steps advances once per emulated INSTRUCTION, so its rate vs real time
// jitters with cycles-per-instruction — the DSP frame numbers then drift against the firmware's own
// 13 MHz timers, and the cell-selection SM can measure the cell but never LOCK/SELECT it. Tying the
// frame clock to rtc_mono makes SCH/SI frame tags coherent with the firmware's clock, exactly like the
// reference (CurrentFrameNumber = cycles / CyclesPerTdmaFrame). CyclesPerFrame = 60000 → 13e6/60000 =
// 216.7 frames/s (real GSM rate); CyclesPerSecond = 60000*217 ≈ 13e6 = DCT3_ARM_HZ.
#define ROM6_CYCLES_PER_FRAME 60000ull
#define ROM6_HYPERFRAME       (26u * 51u * 2048u)   // 2,715,648

// The coherent time base: the MCU's monotonic 13 MHz cycle accumulator (what the firmware's timers use).
static uint64_t rom6_now(const Rom6Dsp* r) { return r->currentCycles; }
static uint32_t rom6_frame_at(uint64_t cycles) {
    return (uint32_t)((cycles / ROM6_CYCLES_PER_FRAME) % ROM6_HYPERFRAME);
}
static uint32_t rom6_current_fn(const Rom6Dsp* r) {
    return rom6_frame_at(rom6_now(r));
}

// Recompute the cached wake deadline (rom6_next_wake returns this; the
// scheduler polls it every ARM step, so the min-scan below must run ONLY at
// queue/flag mutations, never per step).  Every site that writes one of the
// engine's deadlines or the egress queues calls this; the body is the old
// per-step next_wake scan verbatim.
static void rom6_refresh_wake(Rom6Dsp* r) {
    uint64_t next = UINT64_MAX;
    if ((r->drv.cb_deadline_cyc) && (r->drv.cb_deadline_cyc) < next)
        next = (r->drv.cb_deadline_cyc);
    if ((r->drv.hb_next_cyc) && (r->drv.hb_next_cyc) < next)
        next = (r->drv.hb_next_cyc);   // idle telemetry heartbeat (deep-idle must wake for it)
    for (unsigned i = 0; i < MDI_DELAYED_N; ++i)
        if (r->q.delayed[i].used && r->q.delayed[i].due < next) next = r->q.delayed[i].due;
    if (r->q.p_head != r->q.p_tail) {
        uint64_t expiry = r->q.pending[r->q.p_head].enq + ROM6_CYCLES_PER_FRAME * 217u * 2u;
        if (expiry < next) next = expiry;
    }
    if (r->servingArfcn && r->nextBcchBroadcastCycle < next)
        next = r->nextBcchBroadcastCycle;
    if (r->nextRachTxCycle < next)
        next = r->nextRachTxCycle;
    if (r->incomingPagingActive && !r->incomingPagingAnswered &&
        r->nextIncomingPagingCycle < next)
        next = r->nextIncomingPagingCycle;
    if (r->dedicatedConfigured) {
        if (r->nextDedicatedCycle < next) next = r->nextDedicatedCycle;
        if (r->nextDedicatedBlkReqCycle < next) next = r->nextDedicatedBlkReqCycle;
    }
    if (r->nextCsdDataCycle < next) next = r->nextCsdDataCycle;
    r->wakeDeadline = next;
}

// LastSchFrameNumber: the most recent frame <= fn whose T3 (fn mod 51) is an SCH slot {1,11,21,31,41}.
static uint32_t rom6_last_sch_fn(uint32_t fn) {
    static const int slots[5] = { 1, 11, 21, 31, 41 };
    uint32_t r = fn % 51u, base = (fn / 51u) * 51u;
    int best = -1;
    for (int i = 0; i < 5; ++i) if (slots[i] <= (int)r && slots[i] > best) best = slots[i];
    if (best < 0) { base -= 51u; best = 41; }       // none this multiframe -> take the previous
    return (base + (uint32_t)best) % ROM6_HYPERFRAME;
}

// LastBcchFrameNumber(tc): the most recent frame <= fn with T3 (fn mod 51) == 2 AND (fn/51) mod 8 == tc
// (05.02 §3.3.2.3 BCCH-Normal schedule). Keeps each SI landing in its own TC slot so the RR knows
// which SI it is receiving — coherent, advancing, TC-correct FN is exactly what makes the firmware lock.
static uint32_t rom6_last_bcch_fn(uint32_t fn, uint32_t tc) {
    uint32_t mf = fn / 51u;
    int back = (int)(mf % 8u) - (int)(tc % 8u);
    if (back < 0) back += 8;
    uint32_t m = mf - (uint32_t)back;
    uint32_t out = m * 51u + 2u;
    if (out > fn) { m -= 8u; out = m * 51u + 2u; }  // T3==2 not yet reached this multiframe
    return out % ROM6_HYPERFRAME;
}

// ===========================================================================================
// Host invariants — radio parameters for the reference cell. Subscriber identity
// is not an invariant: paging derives it from the active SIM's EF_IMSI.
// ===========================================================================================
#define ROM6_BSIC        0x00u
#define ROM6_DEFAULT_RSSI 0xD0u   // strong served carrier (signed-dBm byte; gate (int8)lvl+104>=0)
// The carrier this engine models, reported when a blind (untargeted) band search asks the DSP what
// it can hear and no carrier has been captured yet. Same cell as mdi_gsm.c SERVING_ARFCN.
#define ROM6_SEARCH_ARFCN 586u    // 0x024A
// LAI 05 F5 10 00 01 (MCC 505 / MNC 01 / LAC 1) is inlined in the SI2/SI3/SI4 bodies below.
// The CCCH block-start calendar is GSM L1 knowledge owned by gsm_pch
// (GSM_PCH_CCCH_BLOCK_STARTS); this engine keeps only the selection logic
// (first block at/after the delivery frame, paging-group index), not a
// private copy of the table.

// --- GSM 04.08 L2 System-Information bodies (spec §BUILDER BYTES; LAI/CCD per host invariants) ---
// Structure + SI1/TC-schedule/ATT-bit aligned to bitplane/nokia-dct3-re (nokia_gsm_network.cpp
// SYSTEM_INFORMATION + radio_peer SI_BY_TC), which registers end-to-end. The
// PLMN bytes in SI3/SI4 are templates; rom6_enq_si_at replaces them from the
// active EF_IMSI/EF_AD before each block is queued.
// SI1 (23B): 55 06 19 + Cell-Channel-Description(16, bitmap-0) + RACH(3) + rest. Broadcast at TC=0.
// The BCCH-Norm schedule requires SI1 at TC0; the ROM "requires the real block when revalidating an
// already active serving channel" — the missing block that stalls our cell-selection finalisation.

// ===========================================================================================
// MDIRCV egress — single packet at a time (spec §RESPONDER).
// ===========================================================================================
// Two software queues front the one hardware ring: pendingMdiRcv (FIFO) + delayedMdiRcv
// (time-ordered). PumpMdiRcv posts a record via mdi_d2m_append when the ring has room,
// then RaiseFiq0. Stale unposted records (> 2s) are dropped.




// ---- d2m egress: thin wrappers over the shared queues (dsp/mdi/mdi_queue.c) -------------------
// The queue machinery itself is transport and is shared with ROM-4; only the cycle source, the
// keep-alive cadence and the ROM6_LOG narration are per-engine.
#define ROM6_KA_CYC 25000000u   // idle-telemetry cadence, ~5 s @ 4.93 MHz (see rom6_idle_heartbeat)

static int rom6_enqueue(Rom6Dsp* r, uint8_t op, const uint8_t* payload, uint8_t len) {
    int ok = mdi_queue_enqueue(&r->q, rom6_now(r), op, payload, len);
    rom6_refresh_wake(r);
    return ok;
}
static int rom6_enqueue_at(Rom6Dsp* r, uint64_t due,
                           uint8_t op, const uint8_t* payload, uint8_t len) {
    int ok = mdi_queue_enqueue_at(&r->q, rom6_now(r), due, op, payload, len);
    rom6_refresh_wake(r);
    return ok;
}
static void rom6_enqueue_after(Rom6Dsp* r, uint64_t delay,
                               uint8_t op, const uint8_t* payload, uint8_t len) {
    rom6_enqueue_at(r, rom6_now(r) + delay, op, payload, len);
}
static void rom6_pump_delayed(Rom6Dsp* r, uint64_t cycles) {
    mdi_queue_pump_delayed(&r->q, cycles);
}
static void rom6_expire_stale(Rom6Dsp* r, uint64_t cycles) {
    mdi_queue_expire_stale(&r->q, cycles, ROM6_CYCLES_PER_FRAME * 217u * 2u);   // 2 seconds
}
static void rom6_pump_mdircv(Rom6Dsp* r, const DspHostServices* svc) {
    const MdiRec* rec = mdi_queue_peek(&r->q);
    if (!rec) return;
    uint8_t op = rec->op, len = rec->len;
    uint8_t b[16];
    for (unsigned i = 0; i < sizeof b && i < len; ++i) b[i] = rec->bytes[i];
    if (!mdi_queue_post(svc, &r->q, ROM6_KA_CYC, &r->drv)) return;
    rom6_refresh_wake(r);   // a successful post re-paced hb_next_cyc
    if (getenv("ROM6_LOG") && op == 0x80 && len >= 13) {
        if (b[0] == 0x60 && b[12] == 0x3F)
            fprintf(stderr, "[rom6] Immediate Assignment posted FN=%u @step=%llu\n",
                    ((unsigned)b[3] << 16) | ((unsigned)b[4] << 8) | b[5],
                    (unsigned long long)svc->clock.dsp_steps);
        else if (b[0] == 0x80)
            fprintf(stderr, "[rom6] dedicated posted FN=%u addr=%02X ctrl=%02X li=%02X @step=%llu\n",
                    ((unsigned)b[3] << 16) | ((unsigned)b[4] << 8) | b[5], b[10], b[11], b[12],
                    (unsigned long long)svc->clock.dsp_steps);
    }
}

// ExpireStale: drop FIFO records that have waited unposted longer than 2s (Cps*2 cycles).

// PumpMdiRcv: post ONE record from the FIFO head into the (empty) hardware ring + RaiseFiq0.
#define ROM6_KA_CYC 25000000u   // idle-telemetry cadence, ~5 s @ 4.93 MHz (see rom6_idle_heartbeat)


// Perpetual idle MDI telemetry — the real DSP is NEVER silent. The firmware's 0xE4
// DSP-liveness watchdog (soft-timer slot 36) is perpetual and counter-driven: every ~19-21 s
// it demands >=1 non-0xE4 MDIRCV ring entry since the last tick or it stages reason-0x68
// (full RE essay: the keep-alive block in dsp/dsp_rom4.c — measured A/B: a silent DSP ALWAYS
// trips 0x68). The engine's own network stream satisfies this while the firmware drives L1
// (BCCH/CCCH cadence ≪ 5 s), but a model whose network task never engages the DSP (e.g. the
// 3410 at standby) would leave the engine mute -> organic warm-reboot at ~283M cycles. So,
// exactly like the real captured idle stream (v6.33 RAM read: perpetual group-0x03 telemetry),
// deposit one bare group-0x03 ring word per ~5 s of d2m silence (ROM6_KA_CYC, the measured
// real-HW idle report cadence). Same discipline as the engine's egress: only into an empty
// ring, only once protocol-ready, END->START wrap.
static void rom6_idle_heartbeat(Rom6Dsp* r, const DspHostServices* svc) {
    int protocol_ready = r->drv.running &&
        (r->drv.selftest_replied || svc->cfg.selftest_off);
    if (!protocol_ready) { r->drv.hb_next_cyc = 0; rom6_refresh_wake(r); return; }
    if (!r->drv.hb_next_cyc) { r->drv.hb_next_cyc = svc->clock.rtc_mono + ROM6_KA_CYC; rom6_refresh_wake(r); return; }
    if (svc->clock.rtc_mono < r->drv.hb_next_cyc) return;
    if (r->q.p_head != r->q.p_tail) return;      // engine has real traffic in flight: it will re-pace
    uint32_t hp = svc->fw.mdircv_head & svc->mem.mask;
    uint32_t tp = svc->fw.mdircv_tail & svc->mem.mask;
    uint16_t head = (uint16_t)((svc->mem.base[hp] << 8) | svc->mem.base[hp + 1]);
    uint16_t tail = (uint16_t)((svc->mem.base[tp] << 8) | svc->mem.base[tp + 1]);
    if (head != tail || head < 0x80) return; // never tramples a live ring entry; retry next tick
    uint32_t q   = svc->fw.mdircv_q & svc->mem.mask;
    uint32_t off = (uint32_t)(tail - 0x80) * 2u;
    svc->mem.base[q + off]      = 0x03;             // BE even byte = DSP->MCU group 0x03 (telemetry)
    svc->mem.base[q + off + 1u] = 0x00;             // odd byte = id/sub (content past the group is moot)
    uint16_t nt = (uint16_t)(tail + 1u);     // 1 word, no payload
    if (nt >= 0xE4) nt = 0x80;               // ring END (idx 0xE4) -> START (idx 0x80), as the
                                             // firmware's own MDIRCV_DEQUEUE wraps its head
    svc->mem.base[tp] = (uint8_t)(nt >> 8); svc->mem.base[tp + 1u] = (uint8_t)nt;
    svc->irq.raise_fiq(svc->irq.ctx, 0);     // FIQ0: DSP signalled MDIRCV
    r->drv.hb_last = svc->clock.rtc_mono;
    r->drv.hb_next_cyc = svc->clock.rtc_mono + ROM6_KA_CYC;
    r->drv.hb_pulses++;
    rom6_refresh_wake(r);
}

// Once the handset retunes to an SDCCH, queued BCCH/CCCH blocks from the old
// idle receive context are no longer receivable.  Keeping them in the software
// FIFO lets stale paging blocks reach the firmware after the dedicated channel
// is active; the firmware then retunes back to CCCH between UA and the first
// network I-frame.  Real RF naturally discards those bursts at the retune edge.
static void rom6_drop_idle_radio_backlog(Rom6Dsp* r) {
    MdiRec keep[MDI_PENDING_N];
    uint8_t count = 0;
    for (uint8_t i = r->q.p_head; i != r->q.p_tail;
         i = (uint8_t)((i + 1u) % MDI_PENDING_N)) {
        MdiRec* rec = &r->q.pending[i];
        int idle_radio = rec->op == 0x80u && rec->len != 0u &&
                         (rec->bytes[0] == 0x50u || rec->bytes[0] == 0x60u);
        if (!idle_radio && count + 1u < MDI_PENDING_N)
            keep[count++] = *rec;
    }
    r->q.p_head = 0;
    r->q.p_tail = count;
    for (uint8_t i = 0; i < count; ++i) r->q.pending[i] = keep[i];
    for (unsigned i = 0; i < MDI_DELAYED_N; ++i) {
        MdiRec* rec = &r->q.delayed[i];
        if (rec->used && rec->op == 0x80u && rec->len != 0u &&
            (rec->bytes[0] == 0x50u || rec->bytes[0] == 0x60u)) {
            rec->used = 0;
            r->q.delayed_mask &= ~(UINT64_C(1) << i);
        }
    }
    rom6_refresh_wake(r);
}

// ===========================================================================================
// Builders (exact bytes from spec §BUILDER BYTES). Each fills pl[] = the payload that FOLLOWS the
// {len,op} frame word, and returns its length; the caller enqueues {op, pl, len}.
// ===========================================================================================

// ReceivedBlock (op 0x80): pl = [logch][bsic][00][fn>>16][fn>>8][fn][arfcn>>8][arfcn][00][00][L2...].
// len = 10 + |L2|.
static uint8_t rom6_b_received_block(uint8_t* pl, uint8_t logch, uint8_t bsic, uint16_t arfcn,
                                       uint32_t fn, const uint8_t* L2, uint8_t l2len) {
    pl[0] = logch; pl[1] = bsic; pl[2] = 0x00;
    pl[3] = (uint8_t)(fn >> 16); pl[4] = (uint8_t)(fn >> 8); pl[5] = (uint8_t)fn;
    pl[6] = (uint8_t)(arfcn >> 8); pl[7] = (uint8_t)arfcn; pl[8] = 0x00; pl[9] = 0x00;
    for (uint8_t i = 0; i < l2len; ++i) pl[10 + i] = L2[i];
    return (uint8_t)(10 + l2len);
}

// SCH Information (04.08 §9.1.30): 4-byte L2 carried by a ReceivedBlock on logch 0x40.
static uint8_t rom6_b_sch_info(uint8_t* L2, uint8_t bsic, uint32_t fn) {
    uint32_t t1 = (fn / 1326u) % 2048u, t2 = fn % 26u;
    uint32_t t3p = (uint32_t)(((int32_t)(fn % 51u) - 1) / 10);
    L2[0] = (uint8_t)((bsic << 2) | (t1 >> 9));
    L2[1] = (uint8_t)(t1 >> 1);
    L2[2] = (uint8_t)(((t1 & 1u) << 7) | (t2 << 2) | (t3p >> 1));
    L2[3] = (uint8_t)((t3p & 1u) << 7);
    return 4;
}

// PagingRequestType1 (23B L2): 31 06 21 [(chNeeded&3)<<4] 08 <mobid×8> 2B×10.
static uint8_t rom6_b_paging_req1(uint8_t* L2, uint8_t chNeeded,
                                    const uint8_t mobid[8]) {
    L2[0] = 0x31; L2[1] = 0x06; L2[2] = 0x21; L2[3] = (uint8_t)((chNeeded & 3u) << 4); L2[4] = 0x08;
    for (int i = 0; i < 8; ++i) L2[5 + i] = mobid[i];
    for (int i = 13; i < 23; ++i) L2[i] = 0x2B;
    return 23;
}
// PagingFill / no-identity (23B L2): 15 06 21 00 01 F0 2B×17.
static uint8_t rom6_b_paging_fill(uint8_t* L2) {
    L2[0] = 0x15; L2[1] = 0x06; L2[2] = 0x21; L2[3] = 0x00; L2[4] = 0x01; L2[5] = 0xF0;
    for (int i = 6; i < 23; ++i) L2[i] = 0x2B;
    return 23;
}

// RA_INFO (d2m 0x84) — the DSP's report of the random-access burst it has just transmitted:
// payload = [RA][fn>>16][fn>>8][fn], i.e. the CHANNEL REQUEST octet plus the ABSOLUTE GSM frame
// number the burst went out on. Same wire shape as the ROM-4 engine's RA_INFO
// (dsp/dsp_rom4.c, bitplane's census "d2m 0x84 RA_INFO").
//
// This is the message that makes the firmware record its own outstanding request reference — it
// is what retired the old MCU-RAM poke (docs/archive/CAMPAIGN-retire-rach-ram-poke.md). Verified on
// 3310 v5.79, statically end to end:
//
//   TASK_4_MDI_RECEIVER 0x2EDB04 -> d2m jump table 0x2EDB48 idx (op-0x83)
//     op 0x84 -> 0x2EDBC4 -> bl 0x2C3C9C: gated on [0x110FE0] (GU2_DSP_MEAS_OPER_GATE) == 1,
//        forwards the broker buffer to task 10 via TASK_SEND_TYPED, else HEAP_FREEs it
//   task 10 (0x22E650) -> bl 0x22FB7E -> RA_INFO handler 0x2DB904:
//        fn  = (buf[5]<<16)|(buf[6]<<8)|buf[7]      <- payload[1..3], absolute frame
//        RA  = buf[4]                               <- payload[0]
//        builds a 12-byte broker message id 0x803 with
//        [5]=(fn/1326)&0x1F (T1'), [6]=fn%51 (T3), [7]=fn%26 (T2), [8]=RA
//        and TASK_SEND_TYPEDs it to task 13 (RR)
//   RR (task 13, entry 0x251228) writer at 0x2A67FE:
//        idx = (state[2]+1) % 3; e = 0x111584 + idx*8
//        e[0]=1 (valid) e[1]=RA e[2]=T1' e[3]=T3 e[4]=T2 e[5]=0 (matched)
//   the RR matcher 0x27AF80 later walks those 3 entries against the received Immediate
//   Assignment's Request Reference IE and sets e[5]=1 on a full match.
//
// So the firmware derives T1'/T3/T2 itself from the frame WE report here; the IA built by
// rom6_b_imm_assign() must therefore quote the SAME frame number (it does — both use
// rachRequestFn), or the matcher rejects the grant and RR re-RACHes.
static uint8_t rom6_b_ra_info(uint8_t* pl, uint8_t ra, uint32_t fn) {
    pl[0] = ra;
    pl[1] = (uint8_t)(fn >> 16);
    pl[2] = (uint8_t)(fn >> 8);
    pl[3] = (uint8_t)fn;
    for (int i = 4; i < 8; ++i) pl[i] = 0x00;       // ROM-4 pads the report to 8 octets
    return 8;
}

// ImmediateAssignment (23B L2): 2D 06 3F 00 41 [(tsc<<5)|(arfcn>>8)] [arfcn] [RA]
//   [(t1<<3)|(t3>>3)] [((t3&7)<<5)|t2] 00 00 2B×11. (tsc=0.)
static uint8_t rom6_b_imm_assign(uint8_t* L2, uint16_t arfcn, uint8_t bsic, uint8_t ra, uint32_t fn) {
    fn %= 42432u;                                   // DecodeRequestReferenceFrame modulus (51*26*32)
    uint32_t t3 = fn % 51u, t2 = fn % 26u, t1 = (fn / 1326u) & 0x1Fu;
    uint8_t tsc = bsic & 0x07u;
    arfcn &= 0x03FFu;
    L2[0] = 0x2D; L2[1] = 0x06; L2[2] = 0x3F; L2[3] = 0x00; L2[4] = 0x41;
    L2[5] = (uint8_t)((tsc << 5) | (arfcn >> 8));   // TSC | H0 | spare | ARFCN[9:8]
    L2[6] = (uint8_t)arfcn;
    L2[7] = ra;
    L2[8] = (uint8_t)((t1 << 3) | (t3 >> 3));
    L2[9] = (uint8_t)(((t3 & 7u) << 5) | (t2 & 0x1Fu));
    L2[10] = 0x00; L2[11] = 0x00;
    for (int i = 12; i < 23; ++i) L2[i] = 0x2B;
    return 23;
}

// 0x83 RSSI_RESULTS (6B payload): [arfcn_hi 01 lvl lvl arfcn_hi arfcn_lo].
static uint8_t rom6_b_rssi83(uint8_t* pl, uint16_t arfcn, uint8_t lvl) {
    pl[0] = (uint8_t)(arfcn >> 8); pl[1] = 0x01; pl[2] = lvl; pl[3] = lvl;
    pl[4] = (uint8_t)(arfcn >> 8); pl[5] = (uint8_t)arfcn;
    return 6;
}
// 0x8B ALL_RSSI (162B payload): [00 00 arfcn_hi arfcn_lo 00 D0] then 39×[00 00 00 80].
static uint8_t rom6_b_rssi8b(uint8_t* pl, uint16_t arfcn) {
    pl[0] = 0x00; pl[1] = 0x00; pl[2] = (uint8_t)(arfcn >> 8); pl[3] = (uint8_t)arfcn;
    pl[4] = 0x00; pl[5] = ROM6_DEFAULT_RSSI;
    for (int k = 0; k < 39; ++k) { pl[6+4*k]=0x00; pl[7+4*k]=0x00; pl[8+4*k]=0x00; pl[9+4*k]=0x80; }
    return (uint8_t)162;
}
// 0x88 neighbour-timing-offset (10B payload): [01 fn>>16 fn>>8 fn arfcn_hi arfcn_lo 00 00 00 01].
static uint8_t rom6_b_nbrtim(uint8_t* pl, uint16_t arfcn, uint32_t fn) {
    pl[0] = 0x01; pl[1] = (uint8_t)(fn >> 16); pl[2] = (uint8_t)(fn >> 8); pl[3] = (uint8_t)fn;
    pl[4] = (uint8_t)(arfcn >> 8); pl[5] = (uint8_t)arfcn;
    pl[6] = 0x00; pl[7] = 0x00; pl[8] = 0x00; pl[9] = 0x01;
    return 10;
}

// --- Composite enqueues used by dispatch + scheduler ---

// EnqueueServingCellSchBlock: SCH sync (logch 0x40) at the last SCH frame.
static void rom6_enq_sch_at(Rom6Dsp* r, uint64_t eventCycles) {
    uint8_t pl[64], L2[4];
    uint32_t fn = rom6_last_sch_fn(rom6_frame_at(eventCycles));
    uint8_t l2 = rom6_b_sch_info(L2, r->servingBsic, fn);
    uint8_t len = rom6_b_received_block(pl, 0x40, r->servingBsic, r->servingArfcn, fn, L2, l2);
    rom6_enqueue(r, 0x80, pl, len);
}
static void rom6_enq_sch(Rom6Dsp* r) {
    rom6_enq_sch_at(r, rom6_now(r));
}

// EnqueueOneSystemInformation: one SI (logch 0x50) at the BCCH frame for its TC slot.
static void rom6_enq_si_at(Rom6Dsp* r, const CobbaRfState* rf,
                             const uint8_t* si, uint8_t silen,
                             uint32_t tc, uint64_t eventCycles) {
    uint8_t pl[64], active[23];
    const uint8_t* air = si;
    if (silen == sizeof active && si[1] == 0x06u &&
        (si[2] == 0x1Bu || si[2] == 0x1Cu)) {
        memcpy(active, si, sizeof active);
        memcpy(active + (si[2] == 0x1Bu ? 5u : 3u),
               rf->bts.cfg.plmn, 3u);
        air = active;
    }
    uint32_t fn = rom6_last_bcch_fn(rom6_frame_at(eventCycles), tc);
    uint8_t len = rom6_b_received_block(pl, 0x50, r->servingBsic, r->servingArfcn,
                                          fn, air, silen);
    rom6_enqueue(r, 0x80, pl, len);
}
// ROM6 serving-cell identity as data (refactor Phase 7.4): laboratory
// values (LAC/CID 1, ARFCN 1, ATT) with the LAI PLMN following the
// INSTALLED cell config — not the live SIM (refactor Phase 7.7: the cell
// advertises its configured identity; a swapped card does not rewrite
// the cell). NOTE the baked-in template inconsistency this preserves: SI2 carries
// RACH {0x40,0,0} at [20..22] while SI4 carries zeros at [10..12]. The
// per-SI config below reproduces both byte-exactly; do not "fix" one
// without re-validating the 3310 boot LCD.
static void rom6_si_config(const CobbaRfState *rf, unsigned si, GsmBtsConfig *cfg) {
    /* Same BTS the physical path uses (refactor Phase 8.3). */
    cobba_rf_bts_config_snapshot(&rf->bts, cfg);
    if (si == 1u)
        cfg->rach[0] = 0x40u;
}

static void rom6_enq_si_built(Rom6Dsp *r, const CobbaRfState *rf, unsigned si, uint32_t tc, uint64_t eventCycles) {
    GsmBtsConfig cell;
    uint8_t l2[23];
    rom6_si_config(rf, si, &cell);
    if (si == 0u) gsm_bts_si1_l2(&cell, l2);
    else if (si == 1u) gsm_bts_si2_l2(&cell, l2);
    else if (si == 2u) gsm_bts_si3_l2(&cell, l2);
    else gsm_bts_si4_l2(&cell, l2);
    rom6_enq_si_at(r, rf, l2, sizeof l2, tc, eventCycles);
}

// EnqueueServingCellSystemInformation: burst SI1(TC0)+SI2(TC1)+SI3(TC2)+SI4(TC3) on capture/config.
static void rom6_enq_si_burst(Rom6Dsp *r, const CobbaRfState *rf) {
    rom6_enq_si_built(r, rf, 0u, 0u, rom6_now(r));
    rom6_enq_si_built(r, rf, 1u, 1u, rom6_now(r));
    rom6_enq_si_built(r, rf, 2u, 2u, rom6_now(r));
    rom6_enq_si_built(r, rf, 3u, 3u, rom6_now(r));
}

// EnqueueImmediateAssignment: delayed Cps/10, logch 0x60. The IA's Request Reference MUST echo the
// frame the handset RACHed on (reqfn, from the 0x0C payload) — NOT current_fn — or the firmware rejects
// the grant and re-RACHes (reference EnqueueImmediateAssignment). The block's own FN is a fresh CCCH frame.
static void rom6_enq_imm_assign_at(Rom6Dsp* r, uint8_t ra, uint32_t reqfn,
                                   uint64_t rachEventCycles) {
    uint8_t pl[64], L2[23];
    // Block FN = the next real CCCH/AGCH block frame at/after delivery (reference NextCcchBlockFrameNumber).
    // The firmware validates the block FN against its control-channel schedule (0x32E8D8); a mis-aligned FN
    // is routed to the paging-drop path -> the IA is never accepted -> no dedicated SDCCH -> no LU. Using
    // current_fn (unaligned) was the camp->LU blocker.
    uint64_t delay = (ROM6_CYCLES_PER_FRAME * 217u) / 10u;
    uint64_t due = rachEventCycles + delay;
    uint32_t afn = rom6_frame_at(due);
    uint32_t mframe = afn / 51u, t3 = afn % 51u, blkfn; int found = 0;
    for (int i = 0; i < 9 && !found; ++i)
        if (GSM_PCH_CCCH_BLOCK_STARTS[i] >= t3) { blkfn = mframe * 51u + GSM_PCH_CCCH_BLOCK_STARTS[i]; found = 1; }
    if (!found) blkfn = (mframe + 1u) * 51u + GSM_PCH_CCCH_BLOCK_STARTS[0];
    blkfn %= ROM6_HYPERFRAME;
    uint8_t l2 = rom6_b_imm_assign(L2, r->servingArfcn, r->servingBsic, ra, reqfn);   // reqfn -> Request Reference (T1'/T2/T3)
    uint8_t len = rom6_b_received_block(pl, 0x60, r->servingBsic, r->servingArfcn, blkfn, L2, l2);
    /* Keep the delayed MDIRCV observation; native BTS receive processing owns
     * activation of the corresponding live RF assignment. */
    (void)rom6_enqueue_at(r, due, 0x80u, pl, len);
    if (getenv("ROM6_LOG"))
        fprintf(stderr, "[rom6] Immediate Assignment scheduled blockFN=%u reqFN=%u RA=0x%02X due=%llu\n",
                blkfn, reqfn, ra, (unsigned long long)due);
}

// EnqueuePaging: one CCCH block (logch 0x60) at one CCCH offset of the last complete multiframe.
static void rom6_enq_paging_at(Rom6Dsp* r, uint32_t offset, int imsi,
                                 uint64_t eventCycles) {
    uint8_t pl[64], L2[23];
    uint32_t cur = rom6_frame_at(eventCycles);
    uint32_t base = (cur / 51u) * 51u;
    uint32_t fn = base + (offset % 51u);
    if (fn > cur) { if (base >= 51u) base -= 51u; fn = base + (offset % 51u); }
    // Identity paging requests an SDCCH; periodic non-identity broadcast fill
    // does not request a channel.
    uint8_t l2 = imsi ? rom6_b_paging_req1(L2, 1u, r->pagingMobid)
                      : rom6_b_paging_fill(L2);
    uint8_t len = rom6_b_received_block(pl, 0x60, r->ccchBsic ? r->ccchBsic : r->servingBsic,
                                          r->ccchArfcn ? r->ccchArfcn : r->servingArfcn, fn, L2, l2);
    rom6_enqueue(r, 0x80, pl, len);
}

// ===========================================================================================
// STAGE 2 — SDCCH dedicated channel + LAPDm SAPI-0 link + Location-Update state machine.
// ===========================================================================================
// CREDIT: the LAPDm framing (SABM/UA/DISC/I/RR), the pending-downlink-ack model, and the minimal
// GSM 04.08 Location-Update network side (LU-Accept -> MM-Information + Channel-Release, accepted
// unconditionally with no auth/cipher/TMSI) were derived clean-room from the reference GSM-network
// work published by github.com/jmacato. None of that C# is copied — this is an independent C
// re-implementation. The protocol ground-truth and message-flow insight are gratefully credited.
//
// The MS transmits its LU-Request in the SABM information field (04.08 contention resolution). We
// answer UA immediately, then drive downlink I-frames whose acknowledgements (the MS's N(R))
// advance the network FSM: LU-Accept -> (MS acks) -> MM-Information + Channel-Release -> (MS acks
// Channel-Release) -> Released == REGISTERED. We NEVER advance the FSM before the MS acks a frame.
//
// LU-Accept uses the same active-SIM PLMN as SI3/SI4 and LAC 1. A hardcoded
// test-network LAI here makes a card/IMSI switch fail after otherwise valid camp.

// Network states. Capture of a new dedicated channel resets this connection
// state to IDLE, while the DSP-level registered/paging state survives.
enum {
    REG_IDLE = 0,
    REG_AWAIT_LU_ACK,
    REG_AWAIT_REL_ACK,
    REG_RELEASED,
    REG_AWAIT_CIPHER_ACK,
    REG_AWAIT_CIPHER_COMPLETE,
    REG_MM_ACTIVE
};

enum {
    SVC_NONE = 0,
    SVC_MO_CALL = 1,
    SVC_EMERGENCY = 2,
    SVC_SMS = 4,
    SVC_MT_CALL = 5,
    SVC_MT_SMS = 6
};

// Pending-downlink acknowledgement kinds. KIND_SEGMENT deliberately has no
// network transition; only the final segment owns the L3 message event.
enum {
    KIND_SEGMENT = 1,
    KIND_LU_ACCEPT,
    KIND_MM_INFO,
    KIND_CHAN_REL,
    KIND_CIPHER_COMMAND,
    KIND_MT_CALL_SETUP,
    KIND_SAPI3_ESTABLISH,
    KIND_MT_SMS_CP_DATA,
    KIND_CP_ACK,
    KIND_RP_ACK,
    KIND_CALL_PROCEEDING,
    KIND_ALERTING,
    KIND_CONNECT,
    KIND_CONNECT_ACK,
    KIND_RELEASE,
    KIND_ASSIGNMENT_CMD
};

enum { INCOMING_CALL = 1, INCOMING_SMS = 2 };

// Network time is sampled when the MM-Information protocol event is created, as in
// Noks' injected networkLocalTimeProvider. It is never compiled into a radio frame.
// UTC keeps the portable C backend deterministic with respect to host timezone rules;
// the final NITZ octet therefore truthfully advertises a zero quarter-hour offset.
// Sampling stays in the adapter (clock/environment); the wire layout is owned by
// gsm_mm (Phase 8.6a).
static void rom6_sample_network_time(GsmMmNetworkTime *t) {
    time_t stamp = time(NULL);
    struct tm utc = {0};
#if defined(_WIN32)
    gmtime_s(&utc, &stamp);
#else
    {
        struct tm* value = gmtime(&stamp);
        if (value) utc = *value;
    }
#endif
    t->year2 = (uint8_t)(((unsigned)utc.tm_year + 1900u) % 100u);
    t->month = (uint8_t)((unsigned)utc.tm_mon + 1u);
    t->day = (uint8_t)(unsigned)utc.tm_mday;
    t->hour = (uint8_t)(unsigned)utc.tm_hour;
    t->min = (uint8_t)(unsigned)utc.tm_min;
    t->sec = (uint8_t)(unsigned)utc.tm_sec;
}

static int rom6_log_enabled(void) {
    return getenv("ROM6_LOG") != 0;
}

static uint64_t rom6_next_paging_group_cycle(const Rom6Dsp* r, uint64_t cycles);
static void rom6_refresh_paging_identity(Rom6Dsp* r, const char* imsi);

static void rom6_copy_digits(char out[21], const char* value) {
    unsigned n = 0;
    if (value) {
        while (*value && n < 20) {
            if (*value >= '0' && *value <= '9') out[n++] = *value;
            value++;
        }
    }
    if (!n) {
        memcpy(out, "12345", 6);
        return;
    }
    out[n] = 0;
}

static void rom6_copy_sms(char out[121], const char* value) {
    unsigned n = 0;
    if (value) {
        while (*value && n < 120) {
            unsigned char c = (unsigned char)*value++;
            out[n++] = (c >= 0x20 && c <= 0x7E) ? (char)c : ' ';
        }
    }
    if (!n) {
        memcpy(out, "Hello from Noks", 16);
        return;
    }
    out[n] = 0;
}

// A queued MT service needs the phone paged before it can be delivered.
static void rom6_arm_incoming_paging(Rom6Dsp* r, const char* imsi) {
    if (r->suppressImsiPaging && !r->dedicatedConfigured && !r->incomingPagingActive) {
        rom6_refresh_paging_identity(r, imsi);
        r->incomingPagingActive = 1;
        r->incomingPagingAnswered = 0;
        r->incomingPagingBursts = 0;
        r->incomingPagingCycles = 0;
        r->nextIncomingPagingCycle = rom6_next_paging_group_cycle(r, rom6_now(r));
        rom6_refresh_wake(r);
    }
}

static int rom6_queue_incoming(Rom6Dsp* r, uint8_t kind,
                                 const char* address, const char* text,
                                 const char* imsi) {
    uint8_t next = (uint8_t)((r->incomingTail + 1u) % ROM6_INCOMING_N);
    if (next == r->incomingHead) return 0;
    Rom6IncomingService* service = &r->incoming[r->incomingTail];
    memset(service, 0, sizeof *service);
    service->kind = kind;
    rom6_copy_digits(service->address, address);
    if (kind == INCOMING_SMS) rom6_copy_sms(service->text, text);
    r->incomingTail = next;
    rom6_arm_incoming_paging(r, imsi);
    if (rom6_log_enabled())
        fprintf(stderr, "[rom6] incoming %s queued from %s%s%s\n",
                kind == INCOMING_CALL ? "call" : "SMS", service->address,
                kind == INCOMING_SMS ? " text=\"" : "",
                kind == INCOMING_SMS ? service->text : "");
    return 1;
}

// Subscriber identity crosses the public boundary by value: the web/gui front
// ends hold Mad2*, so they resolve the current IMSI here and hand the string
// down. Hook paths pass svc->sim.imsi the same way (see rom6_arm_incoming_paging).
static const char* rom6_public_imsi(struct Mad2* m, char out[16]) {
    mad2_sim_current_imsi(m, out);
    return out;
}

int rom6_queue_incoming_call(struct Mad2* m, const DspOps *dsp, const char* calling_number) {
    char imsi[16];
    return m && dsp == &mad2_dsp_rom6
        ? rom6_queue_incoming(&m->rom6, INCOMING_CALL, calling_number, 0,
                              rom6_public_imsi(m, imsi)) : 0;
}

int rom6_queue_incoming_sms(struct Mad2* m, const DspOps *dsp, const char* originator, const char* text) {
    char imsi[16];
    return m && dsp == &mad2_dsp_rom6
        ? rom6_queue_incoming(&m->rom6, INCOMING_SMS, originator, text,
                              rom6_public_imsi(m, imsi)) : 0;
}

// A binary SMS addressed to an application port — the envelope operator
// settings, ringtones and logos arrived in. The phone routes it by destination
// port rather than showing it as text.
int rom6_queue_incoming_sms_bin(struct Mad2* m, const DspOps *dsp, const char* originator,
                                  const uint8_t* data, unsigned len,
                                  uint16_t destPort, uint16_t srcPort) {
    if (!m || dsp != &mad2_dsp_rom6 || !data || !len) return 0;
    Rom6Dsp* r = &m->rom6;
    char imsi[16];
    rom6_public_imsi(m, imsi);
    // One SMS carries 140 octets of user data including the header, so a
    // payload larger than that is split and reassembled by the phone. Settings
    // messages routinely need this.
    const unsigned onePart = 140u - 7u;             // port IE only
    const unsigned partCap = 140u - 12u;            // port IE + SAR IE
    unsigned parts = len <= onePart ? 1u : (len + partCap - 1u) / partCap;
    if (parts > 255u) return 0;
    uint8_t ref = ++r->nextSmsReference;
    unsigned off = 0;
    for (unsigned i = 0; i < parts; ++i) {
        uint8_t next = (uint8_t)((r->incomingTail + 1u) % ROM6_INCOMING_N);
        if (next == r->incomingHead) return 0;      // queue full: deliver nothing further
        Rom6IncomingService* service = &r->incoming[r->incomingTail];
        memset(service, 0, sizeof *service);
        service->kind = INCOMING_SMS;
        rom6_copy_digits(service->address, originator);
        unsigned chunk = len - off;
        unsigned cap = parts > 1u ? partCap : onePart;
        if (chunk > cap) chunk = cap;
        memcpy(service->bin, data + off, chunk);
        service->binLen = (uint8_t)chunk;
        service->destPort = destPort;
        service->srcPort = srcPort;
        if (parts > 1u) {
            service->sarRef = ref;
            service->sarTotal = (uint8_t)parts;
            service->sarSeq = (uint8_t)(i + 1u);
        }
        off += chunk;
        r->incomingTail = next;
    }
    rom6_arm_incoming_paging(r, imsi);
    if (rom6_log_enabled())
        fprintf(stderr, "[rom6] queued binary SMS from %s: %u bytes -> port %u (%u part%s)\n",
                originator, len, destPort, parts, parts == 1u ? "" : "s");
    return 1;
}

// Dedicated logical channels seen on DCT3: 0x80 = SDCCH, 0xB0 = FACCH (signalling associated
// with a traffic channel), 0xD9 = the traffic channel itself as named by channel-configure.
// Anything at or above 0xA0 therefore belongs to a traffic channel and runs on FACCH timing
// rather than the SDCCH's 51-frame control multiframe.
static int rom6_logch_is_traffic(uint8_t l) { return l >= 0xA0u; }

// ROM MDI logch vocabulary to air channel for uplink intents (Phase 8.5).
// Stays in the adapter: the logch byte is ROM vocabulary, not GSM.
// Uplink LAPDm only traverses DCCHs here (SDCCH/FACCH/TCH); CCCH never
// appears on this path, so anything else labels SDCCH.
static GsmAirChannel rom6_uplink_channel(uint8_t logch) {
    if (logch == 0xB0u)
        return GSM_AIR_FACCH;
    if (rom6_logch_is_traffic(logch))
        return GSM_AIR_TCH;
    return GSM_AIR_SDCCH;
}

// Wrap a 23-byte LAPDm L2 block as an 0x80 RECEIVED_BLOCK on the dedicated channel (logch 0x80)
// and enqueue it on the FIFO (single-packet egress paces delivery).
static void rom6_dl_lapdm_at(Rom6Dsp* r, const uint8_t* L2, uint64_t eventCycles) {
    uint8_t pl[64];
    uint32_t fn = rom6_frame_at(eventCycles);
    // Tag the block with whatever dedicated channel is currently in force: SDCCH before an
    // assignment, the assigned traffic channel (FACCH) after one. Falls back to SDCCH so any
    // path that never latched a channel behaves exactly as it did before traffic channels existed.
    uint8_t logch = r->dedicatedLogch ? r->dedicatedLogch : 0x80u;
    uint8_t len = rom6_b_received_block(pl, logch, r->dedicatedBsic, r->dedicatedArfcn, fn, L2, 23);
    rom6_enqueue(r, 0x80, pl, len);
}

// LAPDm generation is asynchronous. Network/L2 handlers enqueue a raw frame; the
// dedicated-channel scheduler stamps and emits it only when an SDCCH downlink slot fires.
static void rom6_queue_lapdm(Rom6Dsp* r, const uint8_t* L2) {
    uint8_t next = (uint8_t)((r->dedicatedTail + 1u) % ROM6_DEDICATED_N);
    if (next == r->dedicatedHead) return;
    memcpy(r->dedicatedFrames[r->dedicatedTail], L2, 23);
    r->dedicatedTail = next;
}

// Build + queue a downlink I-frame carrying L3 `info`, advance V(S), and register a pending ack
// (its N(R) key = the new V(S), i.e. the sequence the MS will send once it has received the frame).
static Rom6LapdmLink* rom6_link(Rom6Dsp* r, uint8_t sapi) {
    return &r->lapdm[sapi & 7u];
}

static void rom6_link_reset(Rom6LapdmLink* link) {
    memset(link, 0, sizeof *link);
}

static void rom6_reset_links(Rom6Dsp* r) {
    for (unsigned sapi = 0; sapi < ROM6_LAPDM_SAPIS; ++sapi)
        rom6_link_reset(&r->lapdm[sapi]);
}

static void rom6_record_ack(Rom6LapdmLink* link, uint8_t kind) {
    if (link->ack_count >= ROM6_LAPDM_ACK_N) return;
    uint8_t idx = (uint8_t)((link->ack_head + link->ack_count) % ROM6_LAPDM_ACK_N);
    link->ack_rs[idx] = link->vs;
    link->ack_kind[idx] = kind;
    link->ack_count++;
}

static void rom6_send_iframes(Rom6Dsp* r, uint8_t sapi,
                                const uint8_t* info, uint16_t infolen,
                                uint8_t nr, uint8_t final_kind) {
    Rom6LapdmLink* link = rom6_link(r, sapi);
    uint16_t offset = 0;
    do {
        uint16_t remaining = infolen - offset;
        uint8_t count = (uint8_t)(remaining > 20u ? 20u : remaining);
        int more = remaining > 20u;
        uint8_t L2[23];
        memset(L2, 0x2B, sizeof L2);
        L2[0] = (uint8_t)((sapi << 2) | 0x03u);
        L2[1] = (uint8_t)(((nr & 7u) << 5) | ((link->vs & 7u) << 1));
        L2[2] = (uint8_t)((count << 2) | (more ? 0x03u : 0x01u));
        if (count) memcpy(L2 + 3, info + offset, count);
        rom6_queue_lapdm(r, L2);
        link->vs = (uint8_t)((link->vs + 1u) & 7u);
        rom6_record_ack(link, more ? KIND_SEGMENT : final_kind);
        offset = (uint16_t)(offset + count);
    } while (offset < infolen);
}

static void rom6_send_sabm(Rom6Dsp* r, uint8_t sapi, uint8_t ack_kind) {
    Rom6LapdmLink* link = rom6_link(r, sapi);
    uint8_t L2[23];
    memset(L2, 0x2B, sizeof L2);
    rom6_link_reset(link);
    L2[0] = (uint8_t)((sapi << 2) | 0x03u);
    L2[1] = 0x3Fu;
    L2[2] = 0x01u;
    link->pending_ua_kind = ack_kind;
    rom6_queue_lapdm(r, L2);
}

static uint8_t rom6_encode_digits(uint8_t* out, const char* digits) {
    uint8_t count = 0;
    while (digits[count] && count < 20u) count++;
    uint8_t bytes = (uint8_t)((count + 1u) / 2u);
    memset(out, 0, bytes);
    for (uint8_t i = 0; i < count; ++i) {
        uint8_t digit = (uint8_t)(digits[i] - '0');
        if (i & 1u) out[i / 2u] |= (uint8_t)(digit << 4);
        else out[i / 2u] = digit;
    }
    if (count & 1u) out[bytes - 1u] |= 0xF0u;
    return bytes;
}

static int rom6_decode_digits(char out[21], const uint8_t* encoded,
                                unsigned bytes, unsigned digits) {
    if (!digits || digits > 20 || bytes < (digits + 1u) / 2u) return 0;
    for (unsigned i = 0; i < digits; ++i) {
        uint8_t nibble = (i & 1u) ? encoded[i / 2u] >> 4 : encoded[i / 2u] & 0x0Fu;
        // GSM semi-octet strings use F in the final high nibble when the
        // address has an odd number of digits.  The IE length counts octets,
        // not digits, so stop at that terminal filler.
        if (nibble == 0x0Fu && i + 1u == digits) {
            out[i] = 0;
            return i != 0u;
        }
        if (nibble > 9u) return 0;
        out[i] = (char)('0' + nibble);
    }
    out[digits] = 0;
    return 1;
}

static uint8_t rom6_pack_gsm7(uint8_t* out, unsigned cap, const char* text) {
    uint8_t septets = (uint8_t)strlen(text);
    if (septets > 120u) septets = 120u;
    unsigned bytes = ((unsigned)septets * 7u + 7u) / 8u;
    if (bytes > cap) return 0;
    memset(out, 0, bytes);
    for (unsigned i = 0; i < septets; ++i) {
        uint8_t septet = (uint8_t)text[i] & 0x7Fu;
        unsigned bit = i * 7u, byte = bit / 8u, shift = bit % 8u;
        out[byte] |= (uint8_t)(septet << shift);
        if (shift > 1u && byte + 1u < bytes)
            out[byte + 1u] |= (uint8_t)(septet >> (8u - shift));
    }
    return septets;
}

static void rom6_unpack_gsm7(char out[161], const uint8_t* packed,
                               unsigned packed_len, unsigned septets) {
    if (septets > 160u) septets = 160u;
    unsigned n = 0;
    for (; n < septets; ++n) {
        unsigned bit = n * 7u, byte = bit / 8u, shift = bit % 8u;
        if (byte >= packed_len) break;
        unsigned value = packed[byte] >> shift;
        if (shift > 1u && byte + 1u < packed_len)
            value |= (unsigned)packed[byte + 1u] << (8u - shift);
        value &= 0x7Fu;
        out[n] = (value >= 0x20u && value <= 0x7Eu) ? (char)value : ' ';
    }
    out[n] = 0;
}

static uint16_t rom6_build_mt_call_setup(uint8_t out[64], const char* number) {
    /* SETUP layout owned by gsm_mt_call (Phase 8.6d); digit-string
     * sanitizing stays adapter-side. rom6_encode_digits caps at 10 BCD
     * octets, so the helper's overflow gate never fires here. */
    uint8_t digits[10];
    uint8_t bytes = rom6_encode_digits(digits, number);
    return (uint16_t)gsm_mt_call_setup_info(out, digits, bytes);
}

// Build the SMS-DELIVER. Two shapes, chosen by `svc`:
//   text   — GSM 7-bit, no header. The ordinary message path.
//   binary — 8-bit data with a port-addressing User Data Header (GSM 03.40
//            §9.2.3.24.4). This is the envelope every "smart message" of the
//            era travelled in: operator settings, ringtones, logos, vCards.
//            TP-UDHI (bit 6 of the first octet) says a header is present, and
//            TP-DCS 0xF5 means 8-bit data, class 1 — what Nokia's own OTA
//            settings messages used.
static uint16_t rom6_build_mt_sms(uint8_t out[ROM6_L3_MAX],
                                    const char* originator, const char* text,
                                    uint8_t reference,
                                    const Rom6IncomingService* svc) {
    uint8_t tpdu[180], rpdu[220], user[120], digits[10], sca[6];
    uint8_t origin_digits = (uint8_t)strlen(originator);
    if (origin_digits > 20u) origin_digits = 20u;
    uint8_t origin_bytes = rom6_encode_digits(digits, originator);
    int binary = svc && svc->binLen;
    uint8_t septets = binary ? 0u : rom6_pack_gsm7(user, sizeof user, text);
    unsigned user_bytes = binary ? 0u : ((unsigned)septets * 7u + 7u) / 8u;
    unsigned t = 0;
    tpdu[t++] = binary ? 0x44u : 0x04u;          // TP-UDHI set for the header
    tpdu[t++] = origin_digits; tpdu[t++] = 0x81;
    memcpy(tpdu + t, digits, origin_bytes); t += origin_bytes;
    tpdu[t++] = 0x00;                            // TP-PID
    tpdu[t++] = binary ? 0xF5u : 0x00u;          // TP-DCS: 8-bit class 1 / GSM7
    {
        GsmMmNetworkTime scts;
        rom6_sample_network_time(&scts);
        gsm_mm_scts_encode(tpdu + t, &scts, 0x00u);
        t += GSM_MM_SCTS_BYTES;
    }
    if (binary) {
        // TP-UDL counts the header as well as the data, since both live in the
        // 140-octet user-data field. A concatenated part carries the SAR IE
        // after the port IE — exactly the "0B0504C34FC0020003040201" the OTA
        // settings spec shows.
        int concat = svc->sarTotal > 1u;
        const uint8_t udhLen = concat ? 11u : 6u;
        unsigned n = svc->binLen;
        if (n > sizeof svc->bin) n = sizeof svc->bin;
        if (n > 140u - (udhLen + 1u)) n = 140u - (udhLen + 1u);
        tpdu[t++] = (uint8_t)(udhLen + 1u + n);  // TP-UDL
        tpdu[t++] = udhLen;                      // UDHL
        tpdu[t++] = 0x05;                        // IEI: 16-bit port addressing
        tpdu[t++] = 0x04;                        // IEDL
        tpdu[t++] = (uint8_t)(svc->destPort >> 8); tpdu[t++] = (uint8_t)svc->destPort;
        tpdu[t++] = (uint8_t)(svc->srcPort >> 8);  tpdu[t++] = (uint8_t)svc->srcPort;
        if (concat) {
            tpdu[t++] = 0x00;                    // IEI: 8-bit concatenation
            tpdu[t++] = 0x03;                    // IEDL
            tpdu[t++] = svc->sarRef;
            tpdu[t++] = svc->sarTotal;
            tpdu[t++] = svc->sarSeq;
        }
        memcpy(tpdu + t, svc->bin, n); t += n;
    } else {
        tpdu[t++] = septets;
        memcpy(tpdu + t, user, user_bytes); t += user_bytes;
    }

    /* RP + CP envelope owned by gsm_sms (Phase 8.6e). The TPDU above stays
     * ROM-local: the pure DELIVER encoder rejects UDHI and non-zero DCS,
     * which the binary/OTA path requires. Shape cross-check: mti 0x01
     * (network RP-DATA) carries the SCA as OA with an empty DA, and the
     * CP TI is 0 — byte-identical to the hand assembly it replaces. */
    GsmSmsRpData rp;
    size_t rp_len = 0, cp_len = 0;
    sca[0] = 0x91;
    uint8_t sca_bytes = rom6_encode_digits(sca + 1, "1234567890");
    memset(&rp, 0, sizeof rp);
    rp.mti = 0x01u;
    rp.mr = reference;
    rp.oa_len = (uint8_t)(sca_bytes + 1u);
    memcpy(rp.oa, sca, rp.oa_len);
    if (t > GSM_SMS_MAX_RP_USER_DATA_BYTES)
        return 0u;
    rp.ud_len = (uint8_t)t;
    memcpy(rp.ud, tpdu, t);
    if (gsm_sms_rp_data_encode(&rp, rpdu, sizeof rpdu, &rp_len) != GSM_SMS_OK)
        return 0u;
    if (gsm_sms_cp_data_encode(0u, rpdu, rp_len, out, ROM6_L3_MAX,
                               &cp_len) != GSM_SMS_OK)
        return 0u;
    return (uint16_t)cp_len;
}

static int rom6_get_rpdu(const uint8_t* info, uint16_t len,
                           const uint8_t** rpdu, uint16_t* rpdu_len) {
    if (len < 4u) return 0;
    unsigned offset = (len >= 5u && info[2] == 0x01u) ? 4u : 3u;
    unsigned count = info[offset - 1u];
    if (!count || offset + count > len) return 0;
    *rpdu = info + offset;
    *rpdu_len = (uint16_t)count;
    return 1;
}

// Decode the SETUP's Bearer Capability IE (GSM 04.08 §10.5.4.5) into the call's
// bearer + transfer mode. IE layout in a SETUP: IEI 0x04, length, then octet 3 =
//   bit 8   extension
//   bits7-6 radio channel requirement
//   bit 5   coding standard
//   bit 4   transfer mode      0 = circuit, 1 = packet
//   bits3-1 information transfer capability  000 speech / 001 UDI (CSD) / 010 3.1k / 011 fax
// Verified live on the 3410 v5.46 WAP dial (tools/macros/3410-wap-csd-connect.md): the
// browser's SETUP carries 04 07 A1 … -> octet 3 = 0xA1 = circuit mode + UDI, i.e. CSD.
// A voice dial from the same firmware carries speech (000) in the same position, so this
// IE — not the CM service type, which is 1 for both — is what tells the two apart.
// Absent/short IE leaves the call speech, matching the pre-CSD behaviour exactly.
static void rom6_decode_bearer(Rom6Dsp* r, const uint8_t* info, uint16_t len) {
    r->callBearer = ROM6_BEARER_SPEECH;
    r->callTransferMode = 0;
    // Bearer Capability is the first IE of a SETUP (mandatory), right after PD/TI + type.
    if (len < 5u || info[2] != 0x04u) return;
    uint8_t ie_len = info[3];
    if (!ie_len || (unsigned)4u + ie_len > len) return;
    uint8_t octet3 = info[4];
    r->callBearer = (uint8_t)(octet3 & 0x07u);
    r->callTransferMode = (uint8_t)((octet3 >> 3) & 0x01u);
    // Keep the offered octets verbatim so CALL PROCEEDING can confirm the bearer unchanged.
    r->callBcapLen = (uint8_t)(ie_len > sizeof r->callBcap ? sizeof r->callBcap : ie_len);
    memcpy(r->callBcap, info + 4, r->callBcapLen);
}

static void rom6_decode_mo_call(Rom6Dsp* r, const uint8_t* info, uint16_t len) {
    r->remoteNumber[0] = 0;
    rom6_decode_bearer(r, info, len);
    for (unsigned i = 2; i + 2u < len; ++i) {
        if (info[i] != 0x5Eu) continue;
        unsigned count = info[i + 1u];
        if (count < 2u || i + 2u + count > len) continue;
        if (rom6_decode_digits(r->remoteNumber, info + i + 3u,
                                 count - 1u, (count - 1u) * 2u)) {
            size_t n = strlen(r->remoteNumber);
            if (n && r->remoteNumber[n - 1u] == '0' &&
                ((info[i + 2u + count - 1u] >> 4) & 0x0Fu) == 0x0Fu)
                r->remoteNumber[n - 1u] = 0;
            return;
        }
    }
    memcpy(r->remoteNumber, "unknown", 8);
}

static uint8_t rom6_decode_mo_sms(Rom6Dsp* r, const uint8_t* info, uint16_t len) {
    const uint8_t* rpdu; uint16_t rpdu_len;
    if (!rom6_get_rpdu(info, len, &rpdu, &rpdu_len) ||
        rpdu_len < 2u || (rpdu[0] & 7u) != 0u) return 0;
    uint8_t reference = rpdu[1];
    unsigned offset = 2;
    for (int field = 0; field < 2; ++field) {
        if (offset >= rpdu_len) return reference;
        unsigned count = rpdu[offset++];
        if (offset + count > rpdu_len) return reference;
        offset += count;
    }
    if (offset >= rpdu_len) return reference;
    unsigned tpdu_len = rpdu[offset++];
    if (tpdu_len < 7u || offset + tpdu_len > rpdu_len) return reference;
    const uint8_t* tpdu = rpdu + offset;
    unsigned digits = tpdu[2], digit_bytes = (digits + 1u) / 2u;
    if (digits && digits <= 20u && 4u + digit_bytes + 3u <= tpdu_len)
        rom6_decode_digits(r->remoteNumber, tpdu + 4, digit_bytes, digits);
    offset = 4u + digit_bytes;
    if (offset + 3u > tpdu_len) return reference;
    offset += 2u; // PID + DCS
    switch ((tpdu[0] >> 3) & 3u) {
    case 2: offset += 1u; break;
    case 1: case 3: offset += 7u; break;
    default: break;
    }
    if (offset >= tpdu_len) return reference;
    unsigned septets = tpdu[offset++];
    rom6_unpack_gsm7(r->lastSmsText, tpdu + offset,
                       tpdu_len - offset, septets);
    return reference;
}

// Queue a UA response (addr=(sapi<<2)|1, ctrl=0x63|P) echoing the command's length + information.
static void rom6_send_ua(Rom6Dsp* r, uint8_t sapi, uint8_t pbit, uint8_t li,
                           const uint8_t* info, uint8_t infolen) {
    uint8_t L2[23];
    for (int i = 0; i < 23; ++i) L2[i] = 0x2B;
    L2[0] = (uint8_t)((sapi << 2) | 0x01u);
    L2[1] = (uint8_t)(0x63u | (pbit & 0x10u));
    L2[2] = li;
    for (uint8_t i = 0; i < infolen && i < 20; ++i) L2[3 + i] = info[i];
    rom6_queue_lapdm(r, L2);
}

// Queue an RR supervisory response. S-frame layout owned by gsm_ua
// (Phase 8.6g); the send/egress stays DSP-local.
static void rom6_send_rr(Rom6Dsp* r, uint8_t sapi, uint8_t nr, int final) {
    uint8_t L2[23];
    gsm_ua_build_rr_supervisory(L2, sapi, nr, final);
    rom6_queue_lapdm(r, L2);
}

static void rom6_queue_channel_release(Rom6Dsp* r) {
    static const uint8_t channel_release[3] = { 0x06, 0x0D, 0x00 };
    r->regState = REG_AWAIT_REL_ACK;
    rom6_send_iframes(r, 0, channel_release, sizeof channel_release,
                        rom6_link(r, 0)->vr, KIND_CHAN_REL);
}

static uint64_t rom6_next_paging_group_cycle(const Rom6Dsp* r, uint64_t cycles) {
    uint64_t cpf = ROM6_CYCLES_PER_FRAME;
    uint64_t currentFrame = cycles / cpf;
    uint64_t currentMultiframe = currentFrame / 51u;
    uint64_t deltaMultiframes =
        (r->pagingPhase + 2u - (currentMultiframe % 2u)) % 2u;
    uint64_t targetFrame =
        (currentMultiframe + deltaMultiframes) * 51u + r->pagingOffset;
    uint64_t targetCycle = targetFrame * cpf;
    if (targetCycle <= cycles) targetCycle += 2u * 51u * cpf;
    return targetCycle;
}

// Subscriber identity arrives by value: hook paths pass svc->sim.imsi (resolved
// by machine_dsp_services via mad2_sim_current_imsi), public paths resolve it at
// the Mad2* boundary (rom6_public_imsi). Either way this never sees a Mad2*.
static void rom6_refresh_paging_identity(Rom6Dsp* r, const char* imsi) {
    size_t nd = strlen(imsi);
    if (nd < 5 || nd > 15) return;

    memset(r->pagingMobid, 0xFF, sizeof r->pagingMobid);
    r->pagingMobid[0] = (uint8_t)(((imsi[0] - '0') << 4) |
                                  ((nd & 1u) ? 0x09u : 0x01u));
    for (size_t i = 1; i < nd; ++i) {
        uint8_t digit = (uint8_t)(imsi[i] - '0');
        size_t bi = (i + 1u) / 2u;
        if (i & 1u)
            r->pagingMobid[bi] = (uint8_t)((r->pagingMobid[bi] & 0xF0u) | digit);
        else
            r->pagingMobid[bi] = (uint8_t)((r->pagingMobid[bi] & 0x0Fu) | (digit << 4));
    }

    unsigned mod1000 = 0;
    for (size_t i = nd > 3 ? nd - 3 : 0; i < nd; ++i)
        mod1000 = mod1000 * 10u + (unsigned)(imsi[i] - '0');
    unsigned group = mod1000 % (9u * 2u);            // BS_PA_MFRMS=2
    r->pagingPhase = (uint8_t)(group / 9u);
    r->pagingOffset = GSM_PCH_CCCH_BLOCK_STARTS[group % 9u];

    if (getenv("ROM6_LOG"))
        fprintf(stderr,
                "[rom6] paging IMSI=%s group=%u phase=%u offset=%u\n",
                imsi, group, r->pagingPhase, r->pagingOffset);
}

static void rom6_start_next_incoming_paging(Rom6Dsp* r, const DspHostServices* svc) {
    if (!r->suppressImsiPaging || r->dedicatedConfigured ||
        r->incomingHead == r->incomingTail || r->incomingPagingActive)
        return;
    rom6_refresh_paging_identity(r, svc->sim.imsi);
    r->incomingPagingActive = 1;
    r->incomingPagingAnswered = 0;
    r->incomingPagingBursts = 0;
    r->incomingPagingCycles = 0;
    r->nextIncomingPagingCycle =
        rom6_next_paging_group_cycle(r, rom6_now(r));
    rom6_refresh_wake(r);
}

static void rom6_queue_cipher_command(Rom6Dsp* r, uint8_t service) {
    static const uint8_t cipher[3] = { 0x06, 0x35, 0x01 };
    r->activeService = service;
    r->regState = REG_AWAIT_CIPHER_ACK;
    rom6_send_iframes(r, 0, cipher, sizeof cipher,
                        rom6_link(r, 0)->vr, KIND_CIPHER_COMMAND);
}

static void rom6_queue_mt_sms(Rom6Dsp* r) {
    uint8_t info[ROM6_L3_MAX];
    uint16_t len = rom6_build_mt_sms(info, r->activeIncomingAddress,
                                       r->activeIncomingText, r->nextSmsReference++,
                                       &r->activeIncoming);
    rom6_send_iframes(r, 3, info, len, rom6_link(r, 3)->vr,
                        KIND_MT_SMS_CP_DATA);
    if (rom6_log_enabled()) {
        if (r->activeIncoming.binLen)
            fprintf(stderr, "[rom6] MT SMS CP-DATA queued from %s — %u binary bytes to port %u\n",
                    r->activeIncomingAddress, r->activeIncoming.binLen,
                    r->activeIncoming.destPort);
        else
            fprintf(stderr, "[rom6] MT SMS CP-DATA queued from %s text=\"%s\"\n",
                    r->activeIncomingAddress, r->activeIncomingText);
    }
}

// Network step: a downlink I-frame we sent has just been acknowledged by the MS -> advance the FSM.
static void rom6_net_on_ack(Rom6Dsp* r, const DspHostServices* svc, uint8_t sapi, uint8_t kind) {
    int log = rom6_log_enabled();
    if (kind == KIND_LU_ACCEPT && r->regState == REG_AWAIT_LU_ACK) {
        // MM INFORMATION (empty network name -> omit 0x43 IE): 05 32 47 + live NITZ.
        uint8_t mminfo[10];
        GsmMmNetworkTime nitz;
        static const uint8_t chanrel[3] = { 0x06, 0x0D, 0x00 };   // CHANNEL RELEASE (RR)
        rom6_sample_network_time(&nitz);
        gsm_mm_build_information(mminfo, &nitz);
        r->regState = REG_AWAIT_REL_ACK;
        rom6_send_iframes(r, 0, mminfo, sizeof mminfo,
                            rom6_link(r, 0)->vr, KIND_MM_INFO);
        rom6_send_iframes(r, 0, chanrel, sizeof chanrel,
                            rom6_link(r, 0)->vr, KIND_CHAN_REL);
        if (log) fprintf(stderr, "[rom6] LU-Accept acked -> MM-Information + Channel-Release queued\n");
    } else if (kind == KIND_CHAN_REL && r->regState == REG_AWAIT_REL_ACK) {
        r->regState = REG_RELEASED;                              // == REGISTERED
        r->suppressImsiPaging = 1;                               // post-reg: no-identity paging fill
        r->activeService = SVC_NONE;
        r->activeIncomingKind = 0;
        if (r->callState && r->callState != 3u) r->callState = 3;
        r->incomingPagingActive = 0;
        r->incomingPagingAnswered = 0;
        r->nextIncomingPagingCycle = UINT64_MAX;
        rom6_refresh_wake(r);
        rom6_start_next_incoming_paging(r, svc);
        if (log) fprintf(stderr, "[rom6] Channel-Release acked -> REGISTERED (Released)\n");
    } else if (kind == KIND_CIPHER_COMMAND && r->regState == REG_AWAIT_CIPHER_ACK) {
        r->regState = REG_AWAIT_CIPHER_COMPLETE;
        if (log) fprintf(stderr, "[rom6] Ciphering-Mode-Command acknowledged\n");
    } else if (kind == KIND_SAPI3_ESTABLISH && sapi == 3u &&
               r->regState == REG_MM_ACTIVE && r->activeService == SVC_MT_SMS) {
        rom6_queue_mt_sms(r);
    }
}

// AcknowledgePendingDownlinkFrames(N(R)): if any queued I-frame is covered by the MS's N(R), dequeue
// pending acks in order (running the network step per kind) up to and including that frame.
static void rom6_ack_pending(Rom6Dsp* r, const DspHostServices* svc, uint8_t sapi, uint8_t nr) {
    Rom6LapdmLink* link = rom6_link(r, sapi);
    int found = 0;
    for (uint8_t i = 0; i < link->ack_count; ++i) {
        uint8_t idx = (uint8_t)((link->ack_head + i) % ROM6_LAPDM_ACK_N);
        if (link->ack_rs[idx] == nr) { found = 1; break; }
    }
    if (!found) return;                                          // N(R) covers nothing -> not an ack
    while (link->ack_count > 0) {
        uint8_t idx = link->ack_head;
        uint8_t rs = link->ack_rs[idx], kind = link->ack_kind[idx];
        link->ack_head = (uint8_t)((link->ack_head + 1u) % ROM6_LAPDM_ACK_N);
        link->ack_count--;
        rom6_net_on_ack(r, svc, sapi, kind);                       // may append new pending acks
        if (rs == nr) break;
    }
}

static int rom6_pop_incoming(Rom6Dsp* r) {
    if (r->incomingHead == r->incomingTail) return 0;
    Rom6IncomingService* service = &r->incoming[r->incomingHead];
    r->activeIncomingKind = service->kind;
    memcpy(r->activeIncomingAddress, service->address, sizeof service->address);
    memcpy(r->activeIncomingText, service->text, sizeof service->text);
    r->activeIncoming = *service;
    r->incomingHead = (uint8_t)((r->incomingHead + 1u) % ROM6_INCOMING_N);
    return 1;
}

static int rom6_check_assignment_complete(Rom6Dsp* r, const DspHostServices* svc, const uint8_t* info, uint16_t len);
static int rom6_check_assignment_failure(Rom6Dsp* r, const DspHostServices* svc, const uint8_t* info, uint16_t len);

static void rom6_net_established(Rom6Dsp* r, const DspHostServices* svc, const uint8_t* info, uint16_t len) {
    int log = rom6_log_enabled();
    // A re-establishment on a freshly assigned channel carries ASSIGNMENT COMPLETE, not a
    // registration primitive — handle it before the REG_IDLE-gated branches below, which would
    // otherwise ignore it entirely (the MM connection is already active at this point).
    if (rom6_check_assignment_complete(r, svc, info, len)) return;
    if (rom6_check_assignment_failure(r, svc, info, len)) return;
    if (len >= 2 && (info[0] & 0x0Fu) == 0x05u && info[1] == 0x08u && r->regState == REG_IDLE) {
        uint8_t luacc[7] = { 0x05, 0x02, 0, 0, 0, 0x00, 0x01 };
        memcpy(luacc + 2, svc->sim.plmn, 3);   // dispatch resolves this via mad2_sim_current_plmn
        r->regState = REG_AWAIT_LU_ACK;
        rom6_send_iframes(r, 0, luacc, sizeof luacc,
                            rom6_link(r, 0)->vr, KIND_LU_ACCEPT);
        if (log) fprintf(stderr, "[rom6] LU-Request accepted -> LU-Accept I-frame queued\n");
    } else if (len >= 3u && (info[0] & 0x0Fu) == 0x05u &&
               info[1] == 0x24u && r->regState == REG_IDLE) {
        uint8_t service = info[2] & 0x0Fu;
        if (service == SVC_MO_CALL || service == SVC_EMERGENCY || service == SVC_SMS) {
            // A CM Service Request opens a NEW transaction, so clear the previous call's
            // leftovers here. Without this the transaction state is never cleared (release only
            // moves callState to 3), and the duplicate-SETUP guard below — which must ignore the
            // MS's retransmitted SETUP after a CSD channel change — would go on to swallow the
            // first SETUP of the *next* call as well.
            if (service != SVC_SMS) {
                r->callState = 0; r->callDirection = 0;
                r->callTiPd = ROM6_TI_PD_NONE;
                r->csdAssignPending = 0;
            }
            rom6_queue_cipher_command(r, service);
            if (log) fprintf(stderr, "[rom6] CM-Service-Request service=%u -> cipher command\n", service);
        }
    } else if (len >= 2u && (info[0] & 0x0Fu) == 0x06u &&
               info[1] == 0x27u && r->regState == REG_IDLE) {
        if (rom6_pop_incoming(r)) {
            uint8_t service = r->activeIncomingKind == INCOMING_CALL ? SVC_MT_CALL : SVC_MT_SMS;
            rom6_queue_cipher_command(r, service);
            if (log) fprintf(stderr, "[rom6] Paging-Response -> cipher command service=%u\n", service);
        }
    }
}

static void rom6_queue_call_message(Rom6Dsp* r, uint8_t ti_pd,
                                      uint8_t type, uint8_t kind) {
    uint8_t info[2];
    /* Network TI-flag rule owned by gsm_mo_call (Phase 8.6b). */
    gsm_mo_call_network_info(info, ti_pd, type);
    rom6_send_iframes(r, 0, info, sizeof info, rom6_link(r, 0)->vr, kind);
}


// One downlink CSD data block: d2m opcode 0x9C. See the CONNECT site for the full trace of why
// this opcode and this payload layout, and why the 0x80 ReceivedBlock used for signalling does
// NOT reach the data path.
static void rom6_send_csd_data_block(Rom6Dsp* r) {
    uint8_t pl[32];
    memset(pl, 0, sizeof pl);
    pl[0] = r->csdTrafficLogch ? r->csdTrafficLogch : r->dedicatedLogch;
    pl[1] = 0x00;                 // bit0 clear -> data; bit0 set would route to signalling (0x3F9)
    // pl[2..3] is a downlink GSM 04.22 RLP frame header, LITTLE-endian (measured: the firmware's
    // NTB_STATUS_DECODE 0x2CAFA4 maps its U-frame M bits 1:1 onto the link events — UA -> 0x408
    // is what acknowledges the MS's SABM). The RLP peer decides which frame goes out.
    // ROM6_CSD_STATUS=<hex> force-overrides the header word for A/B experiments.
    uint16_t h = rlp_peer_next_downlink(&r->csdRlp, pl);
    { const char* sv = getenv("ROM6_CSD_STATUS");
      if (sv) { h = (uint16_t)strtoul(sv, 0, 16);
                pl[2] = (uint8_t)(h & 0xFFu); pl[3] = (uint8_t)(h >> 8); } }
    rom6_enqueue(r, 0x9C, pl, sizeof pl);
    if (getenv("ROM6_LOG"))
        rom6_csd_trace_rlp_d2m(h, r->csdRlp.vs, r->csdRlp.vr,
                               r->csdRlp.established);
}

// ── RR ASSIGNMENT COMMAND — move a CSD call off SDCCH onto a data-mode traffic channel ──
//
// WHY THIS EXISTS. A voice call in this engine never leaves SDCCH: the CC handshake completes
// on the signalling channel and the HLE never models speech frames, so no traffic channel is
// needed and none is assigned. A CSD call cannot cheat that way — the data path (RLP → L2R →
// PPP) rides the TRAFFIC channel, so until the MS is assigned a TCH in a *data* channel mode
// there is nothing for the data stack to run on. Observed live: after CONNECT the dedicated
// link falls to empty UI fill frames forever and the browser sits on "Connecting" — no RLP,
// because there is no data channel.
//
// GSM 04.08 §9.1.2 ASSIGNMENT COMMAND:
//   06 2E | Channel Description 2 (3 oct, V) | Power Command (1 oct, V) | 63 <Channel Mode> (TV)
// Channel Description 2 (§10.5.2.5a): channel type 00001 = TCH/F + ACCHs.
// Channel Mode (§10.5.2.6): 0x03 = data, 12.0 kbit/s radio interface rate — the radio rate that
// carries the 9.6 kbit/s user rate a DCT3 CSD/WAP call asks for. (0x01 would be speech.)
//
// SCOPE / SAFETY: sent ONLY for a call whose decoded bearer is UDI (CSD). Voice calls keep the
// exact pre-existing SDCCH-only flow, so the green guard boots stay byte-identical.
#define ROM6_CHMODE_DATA_12K0  0x03u   // §10.5.2.6 data, 12.0 kbit/s radio interface rate
#define ROM6_TCHF_TIMESLOT     0x01u   // TN 1 — SDCCH sits on TN 0 in this engine's cell
// TCH/F data blocks arrive every 20 ms on a real 9.6k CSD call, i.e. a little under
// 5 GSM frames. 4 keeps the stack fed without flooding the single MDIRCV ring.
#define ROM6_CSD_DATA_FRAMES   4u

static void rom6_queue_assignment_command(Rom6Dsp* r) {
    uint16_t arfcn = r->dedicatedArfcn;
    uint8_t  tsc   = (uint8_t)(r->dedicatedBsic & 0x07u);   // TSC = BCC of the serving cell
    uint8_t ac[8];
    ac[0] = 0x06;                                            // PD = RR management
    ac[1] = 0x2E;                                            // ASSIGNMENT COMMAND
    ac[2] = (uint8_t)((0x01u << 3) | ROM6_TCHF_TIMESLOT);    // TCH/F + ACCHs, timeslot
    ac[3] = (uint8_t)((tsc << 5) | ((arfcn >> 8) & 0x03u));  // TSC | H=0 | ARFCN high
    ac[4] = (uint8_t)(arfcn & 0xFFu);                        // ARFCN low
    ac[5] = 0x00;                                            // Power Command: max power level
    ac[6] = 0x63;                                            // Channel Mode IEI
    ac[7] = ROM6_CHMODE_DATA_12K0;                           // data channel mode
    rom6_send_iframes(r, 0, ac, sizeof ac, rom6_link(r, 0)->vr, KIND_ASSIGNMENT_CMD);
    if (rom6_log_enabled())
        rom6_csd_trace_assignment_command(ROM6_TCHF_TIMESLOT, arfcn, tsc,
                                           ROM6_CHMODE_DATA_12K0);
}

// ASSIGNMENT COMPLETE (04.08 §9.1.3, `06 29 <RR cause>`) closes the assignment: the MS is now
// established on the traffic channel. It arrives either in the SABM information field (the MS
// re-establishes the link on the new channel and puts the L3 there, exactly as it does with the
// LU-Request during registration) or as an ordinary I-frame — so both entry points call this.
// Returns 1 if the message was consumed. Only then is it safe to resume the CC handshake, which
// now travels on the new channel because the downlink follows `dedicatedLogch`.
static void rom6_queue_call_message(Rom6Dsp* r, uint8_t ti_pd, uint8_t type, uint8_t kind);

static int rom6_check_assignment_complete(Rom6Dsp* r, const DspHostServices* svc, const uint8_t* info, uint16_t len) {
    if (len < 2u || (info[0] & 0x0Fu) != 0x06u || info[1] != 0x29u) return 0;
    if (rom6_log_enabled())
        rom6_csd_trace_assignment_complete(len > 2u ? info[2] : 0u,
                                           svc->clock.dsp_steps);
    if (r->csdAssignPending) {
        r->csdAssignPending = 0;
        // Resume the deferred CC handshake on the assigned channel.
        rom6_queue_call_message(r, r->callTiPd, 0x07, KIND_CONNECT);
        if (rom6_log_enabled())
            rom6_csd_trace_assignment_done();
    }
    return 1;
}

// ASSIGNMENT FAILURE (§9.1.4) — the MS could not take the assigned channel and stayed put.
// Worth naming explicitly: it is the difference between "the firmware rejected our assignment"
// and "the firmware never answered", which are very different bugs.
static int rom6_check_assignment_failure(Rom6Dsp* r, const DspHostServices* svc, const uint8_t* info, uint16_t len) {
    (void)svc;
    if (len < 2u || (info[0] & 0x0Fu) != 0x06u || info[1] != 0x2Fu) return 0;
    if (rom6_log_enabled())
        rom6_csd_trace_assignment_failure(len > 2u ? info[2] : 0u);
    if (r->csdAssignPending) {
        r->csdAssignPending = 0;
        r->dedicatedLogch = 0x80u;                    // it never left the SDCCH
        rom6_queue_call_message(r, r->callTiPd, 0x07, KIND_CONNECT);
    }
    return 1;
}

static void rom6_net_active(Rom6Dsp* r, const DspHostServices* svc, uint8_t sapi,
                              const uint8_t* info, uint16_t len) {
    int log = rom6_log_enabled();
    if (len < 2u) return;
    uint8_t pd = info[0] & 0x0Fu;
    uint8_t type = info[1];
    uint8_t cc_type = type & 0xBFu;

    // RR assignment outcome can also arrive as a plain I-frame on the established link.
    if (rom6_check_assignment_complete(r, svc, info, len)) return;
    if (rom6_check_assignment_failure(r, svc, info, len)) return;

    if (r->regState == REG_AWAIT_CIPHER_COMPLETE) {
        if (pd == 0x06u && type == 0x32u) {
            uint8_t mm_info[10];
            GsmMmNetworkTime nitz;
            r->regState = REG_MM_ACTIVE;
            rom6_sample_network_time(&nitz);
            gsm_mm_build_information(mm_info, &nitz);
            rom6_send_iframes(r, 0, mm_info, sizeof mm_info,
                                rom6_link(r, 0)->vr, KIND_MM_INFO);
            if (r->activeService == SVC_MT_CALL) {
                uint8_t setup[64];
                uint16_t setup_len = rom6_build_mt_call_setup(
                    setup, r->activeIncomingAddress);
                r->callState = 1; r->callDirection = 2;
                // The MT SETUP we build is a speech call by construction; say so
                // rather than leaving a previous CSD call's bearer showing.
                r->callBearer = ROM6_BEARER_SPEECH;
                r->callTransferMode = 0;
                memcpy(r->remoteNumber, r->activeIncomingAddress,
                       sizeof r->activeIncomingAddress);
                rom6_send_iframes(r, 0, setup, setup_len,
                                    rom6_link(r, 0)->vr, KIND_MT_CALL_SETUP);
            } else if (r->activeService == SVC_MT_SMS) {
                rom6_send_sabm(r, 3, KIND_SAPI3_ESTABLISH);
            }
            if (log)
                rom6_csd_trace_cipher_complete();
        }
        return;
    }
    if (r->regState != REG_MM_ACTIVE) return;

    if (pd == 0x03u && cc_type == 0x05u && r->activeService == SVC_MO_CALL) {
        // A SETUP for a call transaction that is already running is a RETRANSMISSION, not a new
        // call. It happens on every CSD dial: the MS drops the SDCCH to take the assigned traffic
        // channel, re-establishes LAPDm there, and re-sends the SETUP as part of that
        // re-establishment. Replaying the handshake into a call that has already reached CONNECT
        // is a protocol error, and the firmware says so — measured on the traffic channel, it
        // answers each replayed message with CC STATUS `03 7D 02 E0 E2 CA`:
        //   cause 98 "message type not compatible with protocol state", call state U10 (active).
        // Three of them, one per replayed CALL PROCEEDING / ALERTING / CONNECT. The network side
        // ignores a duplicate SETUP on an existing transaction, so do that.
        if (r->callState != 0u && r->callDirection == 1u &&
            r->callTiPd != ROM6_TI_PD_NONE && r->callTiPd == info[0]) {
            if (log)
                rom6_csd_trace_duplicate_setup(info[0], r->callState);
            return;
        }
        rom6_decode_mo_call(r, info, len);
        r->outgoingCallCount++;
        r->callDirection = 1; r->callState = 1;
        r->callTiPd = info[0];
        // CALL PROCEEDING. For a data call, confirm the negotiated bearer by echoing the MS's
        // own Bearer Capability IE (04.08 §9.3.3 allows it, and a real network sends it): the
        // MS's data entity has no rate/transparency parameters to configure a data path with
        // otherwise. Speech keeps the bare 2-octet message it has always had.
        if (r->callBearer == ROM6_BEARER_UDI && r->callBcapLen) {
            uint8_t cp[4 + sizeof r->callBcap];
            cp[0] = (uint8_t)(info[0] ^ 0x80u);
            cp[1] = 0x02;                        // CALL PROCEEDING
            cp[2] = 0x04;                        // Bearer Capability IEI
            cp[3] = r->callBcapLen;
            memcpy(cp + 4, r->callBcap, r->callBcapLen);
            rom6_send_iframes(r, 0, cp, (uint16_t)(4u + r->callBcapLen),
                              rom6_link(r, 0)->vr, KIND_CALL_PROCEEDING);
            if (log)
                rom6_csd_trace_cc_proceeding(r->callBcapLen);
        } else {
            rom6_queue_call_message(r, info[0], 0x02, KIND_CALL_PROCEEDING);
        }
        // A data call needs a traffic channel to carry RLP; a real network assigns one right
        // after CALL PROCEEDING. Voice keeps the SDCCH-only path (see rom6_queue_assignment_command).
        // DEFAULT ON for data calls: the assignment completes (ASSIGNMENT COMPLETE cause 0x00)
        // and the call ends up established on a traffic channel in data mode, which is where a
        // CSD bearer belongs. Voice is untouched — this arm is reached only for a UDI bearer.
        // ROM6_CSD_ASSIGN=0 forces the old SDCCH-only flow for A/B. The two firmware facts this
        // depends on (the correlated 0x89 confirm, and FACCH signalling on logch 0xB0) are
        // written up in.
        // Assign only while still on the SDCCH. The MS retransmits its SETUP after
        // re-establishing on the traffic channel (the original was never acknowledged on the
        // channel it has since left), and treating that copy as a fresh call would assign a
        // second time and churn the channel for no reason.
        int assigning = 0;
        if (r->callBearer == ROM6_BEARER_UDI && !rom6_logch_is_traffic(r->dedicatedLogch)) {
            const char* as = getenv("ROM6_CSD_ASSIGN");
            if (!as || atoi(as) != 0) { rom6_queue_assignment_command(r); assigning = 1; }
        }
        if (assigning) {
            // Defer the rest of the CC handshake: the MS is about to drop this link and
            // re-establish on the traffic channel, so anything sent now is transmitted into a
            // channel it has already left. CONNECT resumes from ASSIGNMENT COMPLETE. (There is
            // no ALERTING on a data call — nothing rings.)
            r->csdAssignPending = 1;
        } else {
            rom6_queue_call_message(r, info[0], 0x01, KIND_ALERTING);
            rom6_queue_call_message(r, info[0], 0x07, KIND_CONNECT);
        }
        if (log)
            rom6_csd_trace_mo_setup(r->remoteNumber, r->callBearer,
                                    r->callTransferMode);
    } else if (pd == 0x03u && cc_type == 0x0Eu &&
               r->activeService == SVC_EMERGENCY) {
        memcpy(r->remoteNumber, "emergency", 10);
        r->outgoingCallCount++;
        r->callDirection = 1; r->callState = 1;
        rom6_queue_call_message(r, info[0], 0x02, KIND_CALL_PROCEEDING);
        rom6_queue_call_message(r, info[0], 0x07, KIND_CONNECT);
    } else if (pd == 0x03u && cc_type == 0x08u &&
               r->activeService == SVC_MT_CALL) {
        r->callState = 1;
        if (log)
            rom6_csd_trace_mt_confirmed();
    } else if (pd == 0x03u && cc_type == 0x01u &&
               r->activeService == SVC_MT_CALL) {
        r->callState = 1;
        if (log)
            rom6_csd_trace_mt_alerting();
    } else if (pd == 0x03u && cc_type == 0x07u &&
               r->activeService == SVC_MT_CALL) {
        r->callState = 2;
        rom6_queue_call_message(r, info[0], 0x0F, KIND_CONNECT_ACK);
        if (log)
            rom6_csd_trace_mt_answered();
    } else if (pd == 0x03u && cc_type == 0x0Fu) {
        r->callState = 2;
        if (log)
            rom6_csd_trace_cc_connected(svc->clock.dsp_steps);
        // ── CSD: start feeding the traffic channel downlink ──
        //
        // On a data call a real network transmits on the TCH continuously from the moment the call
        // is up; the MS's RLP peer only starts once blocks arrive. This engine has never sent a
        // block on a traffic logch, which is exactly why the firmware's data stack sits idle.
        //
        // The receiving path is fully mapped and, crucially, ALREADY ARMED at this point (verified
        // live: [0x118AC4] == 0x3E3791). The chain is:
        //   0x35F20A  wakes NTB task 29 (msg 0x3EA) and registers 0x3E3790 as the block callback
        //   0x3E3790  reads the block's logch byte: 0xB0 (FACCH) or flag[+5]==1 -> msg 0x3F9,
        //             but logch == [0x12BE17] (== 0xD9, the TCH we assigned) -> builds msg 0x3F8
        //   msg 0x3F8 -> NTB_MSG_RECV arm 0x2CB1A0 -> DPI 0x308060 with the RLP link params
        // So a block tagged with the traffic logch is what the data stack is waiting for.
        //
        // DEFAULT ON for data calls, like the assignment above: the blocks carry genuine RLP
        // frames now (rlp.c), the link comes up, and the phone reaches CONNECT and its browser.
        // ROM6_CSD_DATA=0 forces the old silent-traffic-channel flow for A/B. Voice is untouched —
        // this arm is reached only for a UDI bearer on a traffic logch.
        if (r->callBearer == ROM6_BEARER_UDI && rom6_logch_is_traffic(r->dedicatedLogch)) {
            const char* dv = getenv("ROM6_CSD_DATA");
            if (!dv || atoi(dv) != 0) {
                // The record is d2m opcode 0x9C, NOT the 0x80 ReceivedBlock used for signalling.
                // Traced end to end in the firmware:
                //   MDI recv task 0x3ED764 switches on record byte[3]; 0x80 and 0x83..0x8F are the
                //   signalling opcodes, and the discrete arm `opcode == 0x9C` -> 0x3ED7E4
                //     -> 0x308268  (checks [0x118AD8], then loads the callback from [0x118AB4+16])
                //     -> [0x118AC4] = NTB_RX_BLOCK_CB 0x3E3790, called as (r0, r1 = record,
                //        r2 = bit0 of record[5])
                //   which, for record[4] == [0x12BE17] (== 0xD9) and bit0 of record[5] == 0,
                //   rewrites the buffer's first halfword to 0x3F8 and posts it to NTB task 29.
                // Because the record buffer BECOMES the message, the payload maps straight onto
                // what NTB_STATUS_DECODE 0x2CAFA4 reads at msg+6:
                //   payload[0] = logch        payload[1] = flags (bit0 must be 0)
                //   payload[2..3] = the 16-bit LITTLE-endian link status word
                //   payload[4..]  = user data
                rlp_peer_reset(&r->csdRlp);      // fresh link per call: ADM until the MS's SABM
                ppp_reset(&r->csdPpp);
                // WAPGW/WAPPROXY in the environment point the gateway at the
                // real network; unset, it serves its built-in deck. The web
                // build ignores this and is driven by the page's JS bridge.
                wap_host_configure(&r->csdPpp.wap);
                rom6_send_csd_data_block(r);
                // ...and keep transmitting. A real network drives the traffic channel for the
                // life of the call; one block starts the stack but is not a data path.
                r->nextCsdDataCycle = rom6_now(r) + ROM6_CSD_DATA_FRAMES * ROM6_CYCLES_PER_FRAME;
                rom6_refresh_wake(r);
                if (log)
                    rom6_csd_trace_data_armed(
                        r->csdTrafficLogch ? r->csdTrafficLogch : r->dedicatedLogch,
                        ROM6_CSD_DATA_FRAMES);
            }
        }
    } else if (pd == 0x03u && cc_type == 0x25u) {
        r->callState = 3;
        rom6_queue_call_message(r, info[0], 0x2D, KIND_RELEASE);
        if (log)
            rom6_csd_trace_cc_disconnect();
    } else if (pd == 0x03u && cc_type == 0x2Au) {
        r->callState = 3;
        rom6_queue_channel_release(r);
        if (log)
            rom6_csd_trace_cc_release_complete();
    } else if (pd == 0x09u && type == 0x01u && r->activeService == SVC_SMS) {
        const uint8_t* rpdu = 0; uint16_t rpdu_len = 0;
        uint8_t reference = rom6_decode_mo_sms(r, info, len);
        /* CP-ACK bytes owned by gsm_sms (Phase 8.6c); the network TI is the
         * mobile's TI nibble with the flag inverted, same rule as 8.6b. */
        uint8_t cp_ack[2];
        size_t cp_ack_len = 0;
        uint8_t cp_ti = (uint8_t)((info[0] >> 4) ^ 0x08u);
        if (gsm_sms_cp_ack_encode(cp_ti, cp_ack, &cp_ack_len) != GSM_SMS_OK)
            return;
        rom6_send_iframes(r, sapi, cp_ack, sizeof cp_ack,
                            rom6_link(r, sapi)->vr, KIND_CP_ACK);
        if (rom6_get_rpdu(info, len, &rpdu, &rpdu_len) &&
            rpdu_len >= 2u && (rpdu[0] & 7u) == 0u) {
            /* RP-ACK RPDU + CP envelope owned by gsm_sms (Phase 8.6f). The
             * 8.6c "divergence" was a misread: RP-ACK MTI is direction-coded
             * (04.11 7.3.1) and 0x03 IS the network-to-MS value, exactly what
             * the pure encoder takes as a parameter. */
            GsmSmsRpAck rp_ack_body = { 0x03u, reference };
            uint8_t rp_ack_rpdu[2];
            size_t rp_ack_rpdu_len = 0;
            uint8_t rp_ack[5];
            size_t rp_ack_len = 0;
            uint8_t rp_ack_ti = (uint8_t)((info[0] >> 4) ^ 0x08u);
            if (gsm_sms_rp_ack_encode(&rp_ack_body, rp_ack_rpdu,
                                      sizeof rp_ack_rpdu,
                                      &rp_ack_rpdu_len) != GSM_SMS_OK)
                return;
            if (gsm_sms_cp_data_encode(rp_ack_ti, rp_ack_rpdu, rp_ack_rpdu_len,
                                       rp_ack, sizeof rp_ack,
                                       &rp_ack_len) != GSM_SMS_OK)
                return;
            r->outgoingSmsCount++;
            rom6_send_iframes(r, sapi, rp_ack, (uint16_t)rp_ack_len,
                                rom6_link(r, sapi)->vr, KIND_RP_ACK);
        }
        if (log)
            rom6_csd_trace_text_submit(r->remoteNumber, r->lastSmsText);
    } else if (pd == 0x09u && type == 0x04u) {
        if (r->activeService == SVC_SMS) rom6_queue_channel_release(r);
    } else if (pd == 0x09u && type == 0x01u && r->activeService == SVC_MT_SMS) {
        uint8_t cp_ack[2];
        size_t cp_ack_len = 0;
        uint8_t cp_ti = (uint8_t)((info[0] >> 4) ^ 0x08u);
        if (gsm_sms_cp_ack_encode(cp_ti, cp_ack, &cp_ack_len) != GSM_SMS_OK)
            return;
        rom6_send_iframes(r, sapi, cp_ack, sizeof cp_ack,
                            rom6_link(r, sapi)->vr, KIND_CP_ACK);
        rom6_queue_channel_release(r);
        if (log) fprintf(stderr, "[rom6] MT SMS RP response -> CP ACK + channel release\n");
    }
}

// SABM (with optional LU-Request info): reset the link, queue UA, run establishment if info present.
static void rom6_lapdm_sabm(Rom6Dsp* r, const DspHostServices* svc, const uint8_t* L2, unsigned l2len, uint8_t logch) {
    uint8_t sapi = (uint8_t)((L2[0] >> 2) & 7u);
    // Answer on the channel the MS established on. This matters after an assignment: the
    // firmware CONFIGURES the traffic channel as logch 0xD9, but signals on its associated
    // FACCH, logch 0xB0 (measured — the SABM arrives tagged 0xB0). Answering the configure
    // designation instead means the UA is transmitted where the MS is not listening, it retries
    // SABM N200 times and gives up with ASSIGNMENT FAILURE. Following the establishment channel
    // is also a no-op for registration, whose SABM arrives on the SDCCH we already use.
    if (logch) r->dedicatedLogch = logch;
    uint8_t ctrl = L2[1], li = L2[2];
    uint8_t infolen = (uint8_t)(li >> 2);
    if (3u + infolen > l2len) infolen = (uint8_t)(l2len > 3 ? l2len - 3 : 0);
    rom6_link_reset(rom6_link(r, sapi));
    uint8_t info[20];
    for (uint8_t i = 0; i < infolen && i < 20; ++i) info[i] = L2[3 + i];
    rom6_send_ua(r, sapi, ctrl, li, info, infolen);
    if (infolen > 0) rom6_net_established(r, svc, info, infolen);
}

// HandleMdiSendBlock -> LAPDm uplink dispatch (spec §REGISTRATION L3). L2 = 23-byte block.
static void rom6_lapdm_uplink(Rom6Dsp* r, const DspHostServices* svc, uint8_t logch, const uint8_t* L2, unsigned l2len) {
    int log = getenv("ROM6_LOG") != 0;

    if (l2len < 3) return;
    uint8_t addr = L2[0], ctrl = L2[1], li = L2[2];
    uint8_t sapi = (uint8_t)((addr >> 2) & 7u);
    Rom6LapdmLink* link = rom6_link(r, sapi);
    if ((addr & 1u) == 0) return;                               // EA bit must be set

    // SABM: ctrl&0xEF==0x2F, LI odd, M=0.
    if ((ctrl & 0xEFu) == 0x2Fu && (li & 1u) && !(li & 2u)) {
        if (log) fprintf(stderr, "[rom6] LAPDm SABM sapi=%u info=%u -> UA\n", sapi, li >> 2);
        rom6_lapdm_sabm(r, svc, L2, l2len, logch);
        return;
    }
    // DISC: ctrl&0xEF==0x43, LI==0x01. Queue UA, then release the SDCCH once drained.
    if ((ctrl & 0xEFu) == 0x43u && li == 0x01u) {
        if (log) fprintf(stderr, "[rom6] LAPDm DISC sapi=%u -> UA + release\n", sapi);
        rom6_send_ua(r, sapi, ctrl, 0x01u, 0, 0);
        r->dedicatedReleasePending = 1;
        return;
    }
    // I-frame: ctrl bit0==0, LI odd.
    if ((ctrl & 1u) == 0 && (li & 1u)) {
        uint8_t ns = (uint8_t)((ctrl >> 1) & 7u), nr = (uint8_t)((ctrl >> 5) & 7u);
        uint8_t moreData = (uint8_t)((li & 2u) != 0), infolen = (uint8_t)(li >> 2);
        int pollFinal = (ctrl & 0x10u) != 0;
        if (3u + infolen > l2len) infolen = (uint8_t)(l2len > 3 ? l2len - 3 : 0);
        uint8_t complete[ROM6_L3_MAX]; int haveComplete = 0; uint16_t completeLen = 0;
        if (ns == link->vr) {                                    // in-sequence -> accept
            if (moreData) {
                for (uint8_t i = 0; i < infolen && link->seg_len < sizeof link->seg; ++i)
                    link->seg[link->seg_len++] = L2[3 + i];
            } else {
                for (uint16_t i = 0; i < link->seg_len && completeLen < sizeof complete; ++i)
                    complete[completeLen++] = link->seg[i];
                for (uint8_t i = 0; i < infolen && completeLen < sizeof complete; ++i)
                    complete[completeLen++] = L2[3 + i];
                link->seg_len = 0; haveComplete = 1;
            }
            link->vr = (uint8_t)((link->vr + 1u) & 7u);
        }
        if (log) fprintf(stderr, "[rom6] LAPDm I sapi=%u ns=%u nr=%u m=%u info=%u\n",
                         sapi, ns, nr, moreData, infolen);
        rom6_ack_pending(r, svc, sapi, nr);
        rom6_send_rr(r, sapi, link->vr, pollFinal);
        if (haveComplete) {
            if (r->regState == REG_IDLE) rom6_net_established(r, svc, complete, completeLen);
            else rom6_net_active(r, svc, sapi, complete, completeLen);
        }
        return;
    }
    // RR supervisory: ctrl low nibble 0x01, LI==0x01 -> pure ack.
    if ((ctrl & 0x0Fu) == 0x01u && li == 0x01u) {
        uint8_t nr = (uint8_t)((ctrl >> 5) & 7u);
        if (log) fprintf(stderr, "[rom6] LAPDm RR sapi=%u nr=%u\n", sapi, nr);
        rom6_ack_pending(r, svc, sapi, nr);
        return;
    }
    // UA response to a network-originated SABM (used to establish SMS SAPI 3).
    if ((addr & 3u) == 3u && (ctrl & 0xEFu) == 0x63u && li == 0x01u) {
        uint8_t kind = link->pending_ua_kind;
        link->pending_ua_kind = 0;
        if (log) fprintf(stderr, "[rom6] LAPDm UA sapi=%u\n", sapi);
        if (kind) rom6_net_on_ack(r, svc, sapi, kind);
    }
}

// ===========================================================================================
// HandleMdiPacket — the reference dispatch (spec §DISPATCH). op + a clean, de-wrapped payload
// buffer buf[0..plen). Enqueues d2m replies (immediate FIFO or time-ordered delayed).
// ===========================================================================================
static void rom6_handle_mdi(Rom6Dsp* r, const DspHostServices* svc, uint8_t op, const uint8_t* buf, unsigned plen) {
    int log = getenv("ROM6_LOG") != 0;
    switch (op) {
    case 0x56: {                                    // carrier search -> PostSchBlock (Dsp.cs)
        // Reference PostSchBlock: scan the ARFCN-pair list, skip 0000/FFFF, take the first real
        // carrier as the serving cell, emit SCH + SI. (Was: only buf[0..1], one-shot guard.)
        for (unsigned i = 0; i + 1 < plen; i += 2) {
            uint16_t arfcn = (uint16_t)(((uint16_t)buf[i] << 8) | buf[i + 1]);
            if (arfcn == 0x0000u || arfcn == 0xFFFFu) continue;
            r->measurementArfcn = arfcn;
            r->servingArfcn = arfcn;
            rom6_enq_sch(r);                       // Schedule SCH before the SI burst.
            rom6_enq_si_burst(r, svc->radio.rf);
            r->nextBcchBroadcastCycle = rom6_now(r) + (ROM6_CYCLES_PER_FRAME * 217u) / 4u;
            rom6_refresh_wake(r);
            if (log) fprintf(stderr, "[rom6] 0x56 search -> serving ARFCN=%u @step=%llu\n",
                             arfcn, (unsigned long long)svc->clock.dsp_steps);
            break;
        }
        break;
    }
    case 0x02: {                                    // channel configure -> (0x8f) 0x89 + captures
        uint8_t confirm = (plen > 6) ? (uint8_t)(buf[6] & 1u) : 0u;
        if (plen >= 12) r->measurementArfcn = (uint16_t)(((uint16_t)buf[10] << 8) | buf[11]);
        uint8_t logch = (plen > 8) ? buf[8] : 0u;
        // Search-phase terminator (bitplane/nokia-dct3-re camp sequence:
        // 0x02 CHANNEL_CONFIGURE -> 0x8f NO_PSW_LEFT -> 0x89 CHANNEL_CHANGED_CNF). NO_PSW_LEFT
        // "closes the initial power-scan work list", telling the firmware to stop searching and
        // commit to the serving cell — the downlink our cell-selection wall was missing. One-shot:
        // "unsolicited or replayed confirmations are forbidden". Payload is not inspected on the
        // controller state-1 path; the arrival is what transitions the controller state.
        if (logch == 0x50 && !r->noPswSent) {
            uint8_t pl8f[1] = { 0x00 };
            rom6_enqueue(r, 0x8F, pl8f, 1);       // 0x8F NO_PSW_LEFT (search-phase terminator)
            r->noPswSent = 1;
            if (log) fprintf(stderr, "[rom6] 0x8F NO_PSW_LEFT (search done, commit serving cell) @step=%llu\n",
                             (unsigned long long)svc->clock.dsp_steps);
        }
        // 0x89 CHANNEL_CHANGED_CNF (RESPONSE). The firmware's handler (3410 0x35DBAC, the
        // skeleton-matched analogue of 3310 0x2C3D4C, 97%) correlates this confirm against the
        // pending channel-change request at [0x12E5B8]:
        //     armed [0x12D6E8]==1 · pend!=0 · pend->hw[0]!=0x409 · (block[4]&1)==pend[+2] · pend[+3]==1
        // and only then runs the success path that completes the change. block[4] is this payload
        // byte. RAM-watched live on the CSD assignment: for the traffic channel the firmware writes
        // pend = {04 02 00 01} — i.e. pend[+2]=0, pend[+3]=1 (armed and waiting) — whereas the
        // SDCCH change earlier writes pend[+2]=1. Both samples say pend[+2] is the COMPLEMENT of
        // the configured logch's bit 0 (SDCCH 0x80 -> 1, TCH 0xD9 -> 0). Echoing `confirm` (=1)
        // therefore fails the correlation on a traffic channel and the change is aborted.
        // Applied to traffic logches ONLY: the SDCCH/BCCH/CCCH paths keep the exact byte they
        // always sent, so every already-green boot stays byte-identical.
        uint8_t pl89[1] = { (logch >= 0xC0u) ? (uint8_t)(!(logch & 1u)) : confirm };
        rom6_enqueue(r, 0x89, pl89, 1);
        if (logch == 0x60) {                        // CCCH configured
            r->ccchConfigured = 1;
            if (plen >= 12) r->ccchArfcn = (uint16_t)(((uint16_t)buf[10] << 8) | buf[11]);
            r->ccchBsic = (plen > 1) ? buf[1] : ROM6_BSIC;
            rom6_enq_sch(r); rom6_enq_si_burst(r, svc->radio.rf);
        } else if (logch == 0x50) {                 // BCCH / serving cell
            // Dsp.cs CaptureServingCell: BSIC = payload[1], ARFCN = payload[10..11], meas = serving.
            r->servingBsic = (plen > 1) ? buf[1] : r->servingBsic;
            if (plen >= 12) { r->servingArfcn = (uint16_t)(((uint16_t)buf[10] << 8) | buf[11]);
                              r->measurementArfcn = r->servingArfcn; }
            rom6_enq_si_burst(r, svc->radio.rf);
        } else if (logch >= 0xC0) {                 // traffic channel (TCH/FACCH) — post-assignment
            // The firmware retuned to the channel our ASSIGNMENT COMMAND named (observed 0xD9 for
            // TCH/F TN1). Follow it: keep the dedicated cadence and LAPDm link exactly as they are
            // — this is a channel change, not a new link — and just move the downlink there, so the
            // CC handshake continues on the FACCH instead of being transmitted into the old SDCCH.
            r->dedicatedLogch = logch;
            r->csdTrafficLogch = logch;          // remember 0xD9 before the FACCH steals dedicatedLogch
            if (plen >= 12) r->dedicatedArfcn = (uint16_t)(((uint16_t)buf[10] << 8) | buf[11]);
            // Re-arm both cadences onto the faster FACCH spacing right away; otherwise the first
            // slot after the change is still the stale 51-frame one and the MS's first SABM has
            // already timed out before we ever answer it.
            {
                uint64_t cpf = ROM6_CYCLES_PER_FRAME, now = rom6_now(r);
                r->nextDedicatedCycle = now + 2u * cpf;
                r->nextDedicatedBlkReqCycle = now + 4u * cpf;
                rom6_refresh_wake(r);
            }
            if (log) fprintf(stderr,
                             "[rom6] CSD: traffic channel configured logch=0x%02X ARFCN %u — downlink follows\n",
                             logch, r->dedicatedArfcn);
        } else if (logch == 0x80) {                 // dedicated (SDCCH) — STAGE 2 capture
            rom6_drop_idle_radio_backlog(r);
            r->dedicatedConfigured = 1;
            r->dedicatedLogch = 0x80u;
            r->dedicatedReleasePending = 0;
            if (plen >= 12) r->dedicatedArfcn = (uint16_t)(((uint16_t)buf[10] << 8) | buf[11]);
            r->dedicatedBsic = (plen > 1) ? buf[1] : r->servingBsic;
            // Arm the 51-frame downlink-fill + block-request cadence so the firmware transmits its
            // uplink LAPDm (the LU-Request) on the SDCCH; reset the LAPDm link + LU FSM.
            uint64_t cpf = ROM6_CYCLES_PER_FRAME;
            uint64_t period = 51u * cpf;
            uint64_t frameStart = (rom6_now(r) / cpf) * cpf;
            uint32_t t3 = rom6_current_fn(r) % 51u;
            uint32_t fillDelta = (51u - t3) % 51u;
            uint32_t requestDelta = (15u + 51u - t3) % 51u;
            r->nextDedicatedCycle = frameStart + (uint64_t)fillDelta * cpf;
            if (r->nextDedicatedCycle <= rom6_now(r)) r->nextDedicatedCycle += period;
            r->nextDedicatedBlkReqCycle = frameStart + (uint64_t)requestDelta * cpf;
            if (r->nextDedicatedBlkReqCycle <= rom6_now(r)) r->nextDedicatedBlkReqCycle += period;
            if (r->nextDedicatedBlkReqCycle < r->nextDedicatedCycle)
                r->nextDedicatedBlkReqCycle += period;
            rom6_refresh_wake(r);
            r->dedicatedHead = r->dedicatedTail = 0;
            rom6_reset_links(r);
            r->regState = REG_IDLE;
            r->activeService = SVC_NONE;
            r->activeIncomingKind = 0;
            if (log) fprintf(stderr, "[rom6] 0x02 dedicated (SDCCH logch 0x80) captured ARFCN=%u @step=%llu\n",
                             r->dedicatedArfcn, (unsigned long long)svc->clock.dsp_steps);
        }
        if (log) fprintf(stderr, "[rom6] 0x02 channel-configure logch=0x%02X confirm=%u @step=%llu\n",
                         logch, confirm, (unsigned long long)svc->clock.dsp_steps);
        break;
    }
    case 0x0C: {                                    // UNFAITHFULL HLE shortcut: RACH -> synthetic Immediate Assignment
        /* UNFAITHFULL: this HLE treats MDI 0x0C as proof of a transmitted
         * RACH, synthesizes the 0x84 report, and schedules IA directly. It
         * bypasses the physical P27 serializer/release, BTS burst decode,
         * and air-timed AGCH path. The C54x/co-emulation path remains separate. */
        uint8_t ra = (plen > 2) ? buf[2] : 0u;
        // Request-reference frame the handset RACHed on (reference formula): if payload[1]==0x01 the
        // reduced FN is carried at [4..5]; else derive from the current frame + the [3] offset. mod 42432.
        uint32_t reqfn = (plen >= 6 && buf[1] == 0x01)
                       ? (uint32_t)(((uint32_t)buf[4] << 8) | buf[5])
                       : (rom6_current_fn(r) + (plen >= 4 ? buf[3] : 0u)) % 42432u;
        /* Route the decode through the normalized uplink intent (Phase 8.5):
         * downstream reads RA/FN from the intent, not the raw record. Epoch
         * is 0 until a BTS-state owner exists to stamp currency (8.6/8.8);
         * epoch 0 is never current, so a future boundary check fails closed. */
        DspUplinkIntent ul;
        dsp_uplink_intent_init(&ul, DSP_UPLINK_RACH, GSM_AIR_CCCH_RACH,
                               reqfn, 0u, 0u, &ra, 1u);
        r->rachReference = ul.data[0];
        r->rachRequestFn = ul.fn;
        if (r->incomingPagingActive) {
            r->incomingPagingAnswered = 1;
            r->nextIncomingPagingCycle = UINT64_MAX;
            rom6_refresh_wake(r);
        }
        // MDISND 0x0C is the already-observed handset RACH event. `reqfn` is
        // the request-reference label the later IA must echo; it is not a
        // second host deadline. Schedule the network response from this event,
        // exactly as Noks does.
        //
        // First report the transmitted burst back uplink-side: d2m 0x84 RA_INFO {RA, absolute
        // FN}. That is the ONLY thing the firmware needs to record its own outstanding request
        // reference — its own task-10 -> task-13 chain converts our frame number into the
        // {T1',T3,T2} tuple its RR matcher compares the Immediate Assignment against (full
        // trace in rom6_b_ra_info above). Reporting the burst instead of forging the MCU's
        // record of it is what let the MCU-RAM poke be deleted.
        {
            uint8_t pl[8];
            uint8_t len = rom6_b_ra_info(pl, ra, reqfn);
            rom6_enqueue(r, 0x84, pl, len);
        }
        rom6_enq_imm_assign_at(r, ra, reqfn, rom6_now(r));
        if (log) fprintf(stderr,
                         "[rom6] RACH observed RA=0x%02X reqFN=%u @cycle=%llu step=%llu\n",
                         ra, reqfn, (unsigned long long)rom6_now(r),
                         (unsigned long long)svc->clock.dsp_steps);
        break;
    }
    case 0x0F:                                      // neighbour list / MSI -> 0x83 RSSI
    case 0x46: {
        // Dsp.cs RssiArfcn: servingArfcn, else measurementArfcn, else 0x03EC.
        uint16_t rssi_arfcn = r->servingArfcn ? r->servingArfcn
                            : (r->measurementArfcn ? r->measurementArfcn : 0x03ECu);
        uint8_t pl[8]; uint8_t len = rom6_b_rssi83(pl, rssi_arfcn, ROM6_DEFAULT_RSSI);
        rom6_enqueue(r, 0x83, pl, len);
        break;
    }
    case 0x11: {                                    // nmeas instructions -> 0x88 (delayed Cps/217)
        // Dsp.cs EnqueueNeighbourTimingOffset: carrier from request[6..7] first, else meas/serving.
        uint16_t carrier = (plen >= 8) ? (uint16_t)(((uint16_t)buf[6] << 8) | buf[7]) : r->measurementArfcn;
        if (carrier == 0) carrier = r->measurementArfcn ? r->measurementArfcn
                                   : (r->servingArfcn ? r->servingArfcn : r->servingArfcn);
        uint8_t pl[16]; uint8_t len = rom6_b_nbrtim(pl, carrier, rom6_current_fn(r));
        rom6_enqueue_after(r, ROM6_CYCLES_PER_FRAME, 0x88, pl, len);   // Cps/217 == cpf
        break;
    }
    case 0x55: {                                    // blind band search -> 0x8B ALL_RSSI_RESULTS
        // 0x55 is the *untargeted* counterpart of 0x56. The MCU's cell-selection sub-FSM picks
        // between the two by walking its 3x9-byte candidate-carrier count table: any group non-empty
        // -> targeted search (0x56, a 160-byte SEARCH_LIST of known carriers); ALL groups empty ->
        // blind band search (0x55). The 3310 v5.79 ships that table with one populated group, so it
        // only ever emits 0x56; the 3410 v5.46 and 5210 v5.40 ship it all-zero and open with 0x55.
        // Same code, different data — which is why a 0x56-only responder walls those two models.
        // Payload is 2 bytes {band index, attempts} (both observed emitting {03 05}); it is NOT an
        // ARFCN, so there is nothing carrier-specific to honour — the DSP is being asked "sweep the
        // band and tell me everything you can hear".
        //
        // The answer is a full power scan: 0x8B ALL_RSSI_RESULTS (reference EnqueueAllRssiResults,
        // reused verbatim via rom6_b_rssi8b — the same 162-byte body the 0x4B MORE_RSSI path emits).
        // Of the handlers the FSM can reach while parked on soft-timer 36, 0x80/0x8A are gated on a
        // flag that is still zero here and 0x87/0x89 loop back into the wait, so 0x8B is the only
        // reply that advances it unconditionally. Once it lands the MCU has >=1 candidate carrier,
        // its count table goes non-zero, the selector flips to the targeted arm and the model
        // rejoins the 0x56 -> 0x02 -> SCH/BCCH camp path the 3310 already walks.
        //
        // The reported carrier is the cell the rest of this engine models (mdi_gsm.c SERVING_ARFCN
        // 586 / PLMN from the active SIM) so the blind sweep hands back the very cell the following
        // 0x56/0x02 exchange will configure; every other slot reports 0x80 = nothing heard.
        uint16_t arfcn = r->servingArfcn ? r->servingArfcn
                       : (r->measurementArfcn ? r->measurementArfcn : ROM6_SEARCH_ARFCN);
        r->measurementArfcn = arfcn;                // RssiArfcn() coherence for the follow-up 0x0F/0x46
        uint8_t pl[MDI_RCVMAX];
        uint8_t len = rom6_b_rssi8b(pl, arfcn);
        rom6_enqueue(r, 0x8B, pl, len);
        if (log) fprintf(stderr,
                         "[rom6] 0x55 blind band search band=%u tries=%u -> 0x8B ALL_RSSI ARFCN=%u @step=%llu\n",
                         plen > 0 ? buf[0] : 0u, plen > 1 ? buf[1] : 0u, arfcn,
                         (unsigned long long)svc->clock.dsp_steps);
        break;
    }
    case 0x57:                                      // serving -> SCH
        rom6_enq_sch(r);
        break;
    // ── 0x50 — the MS's uplink RLP frame. THE data seam. ──
    //
    // NOT a "configure" record: the payload IS a GSM 04.22 RLP frame as the MCU hands it to the
    // DSP — [0] no-I-field flag, [1] logch, [2..3] 16-bit frame header LE, [4..28] 25-byte
    // I-field, [29..31] the 24-bit FCS slot left ZERO for the DSP to fill on air (which is why no
    // CRC-24 table exists in any DCT3 image, and why an earlier session wrongly "refuted" the
    // RLP-frame reading off the zero tail). Built by RLP_FRAME_BUILD 0x2CAAC4 into ctx+66; the
    // header encoder is its tail 0x2CAF88, the decoder for our direction is 0x2CAFA4.
    //
    // Measured captures decode as textbook TS 24.022: idle NULLs 0x3DF8, SABM 0x1FF9 retried
    // N2+1 times, then — once we answer UA (0x33F8 -> event 0x408) — RR supervision 0x01F1 and
    // I-frames carrying L2R-COP PDUs. We are the DSP-side RLP peer: feed the frame to the peer
    // state machine; its response rides the next periodic d2m 0x9C block.
    case 0x50:
        rlp_peer_on_uplink(&r->csdRlp, buf, plen);
        // Pump the byte pipes: L2R characters up into PPP, PPP's responses
        // back down into the RLP tx queue for the next d2m blocks.
        { uint8_t io[128]; unsigned n;
          while ((n = rlp_peer_take_rx(&r->csdRlp, io, sizeof io)) > 0)
              ppp_rx_bytes(&r->csdPpp, io, n, log);
          while ((n = ppp_tx_take(&r->csdPpp, io, sizeof io)) > 0)
              rlp_peer_queue_tx(&r->csdRlp, io, n); }
        if (log) {
            uint16_t h = plen >= 4u ? (uint16_t)(buf[2] | ((uint16_t)buf[3] << 8)) : 0u;
            fprintf(stderr, "[rom6] CSD: 0x50 uplink RLP frame hdr=0x%04X ns=%u nr=%u @step=%llu — payload",
                    h, rlp_hdr_ns(h), rlp_hdr_nr(h), (unsigned long long)svc->clock.dsp_steps);
            for (unsigned i = 0; i < plen && i < 8u; ++i) fprintf(stderr, " %02X", buf[i]);
            fprintf(stderr, "\n");
        }
        break;
    case 0x1B: {                                    // SEND_BLOCK (uplink LAPDm) -> L3 — STAGE 2
        // payload[1]=logch, payload[2..]=23-byte uplink LAPDm block.
        uint8_t logch = (plen > 1) ? buf[1] : 0x80u;
        const uint8_t* L2 = (plen > 2) ? buf + 2 : buf;
        unsigned l2len = (plen > 2) ? plen - 2 : 0;
        /* Normalized uplink intent (Phase 8.5): the LAPDm engine consumes
         * the intent's block, not the raw record. Single-block boundary
         * per N201 (23 octets); firmware SEND_BLOCK records always fit. */
        DspUplinkIntent ul;
        dsp_uplink_intent_init(&ul, DSP_UPLINK_LAPDM,
                               rom6_uplink_channel(logch),
                               rom6_current_fn(r), 0u, 0u, L2, l2len);
        L2 = ul.data;
        l2len = ul.len;
        if (log) fprintf(stderr, "[rom6] 0x1B SEND_BLOCK logch=0x%02X l2len=%u @step=%llu\n",
                         logch, l2len, (unsigned long long)svc->clock.dsp_steps);
        rom6_lapdm_uplink(r, svc, logch, L2, l2len);
        break;
    }
    default:
        break;
    }
}

// ===========================================================================================
// Owned DSP-region READ (verbatim behaviour from the retired rom6_new scaffold): the boot mailbox handshake.
// ===========================================================================================
static int rom6_read(void* ctx, const DspHostServices* svc, uint32_t addr, int size, uint32_t ram_value, uint32_t* out) {
    Rom6Dsp* r = (Rom6Dsp*)ctx;
    (void)size;
    if (addr == svc->fw.dsp_mbox0) { *out = r->drv.ack[0]; r->drv.ack[0] = 0; return 1; }
    if (addr == svc->fw.dsp_mbox1) {                       // doubles as MDIRCV queue word0 base
        uint32_t hp = svc->fw.mdircv_head & svc->mem.mask;
        uint16_t head = (uint16_t)((svc->mem.base[hp] << 8) | svc->mem.base[hp + 1]);
        if (head == 0) { *out = r->drv.ack[1]; r->drv.ack[1] = 0; return 1; }
        *out = ram_value; return 1;                      // queue initialised: real word0
    }
    if (addr == 0x00010002u && (ram_value & 0xFFFF) == 0xFFFF) { *out = 0; return 1; }
    if (svc->fw.dsp_boot_status && addr == svc->fw.dsp_boot_status &&
        (ram_value & 0xFFFF) == 0xFFFF) { *out = svc->fw.dsp_boot_ready; return 1; }
    if (svc->fw.dsp_boot_status2 && addr == svc->fw.dsp_boot_status2 &&
        (ram_value & 0xFFFF) == 0xFFFF) { *out = svc->fw.dsp_boot_ready; return 1; }
    return 0;
}

// DSP ROM-version digit for the local-security {74 C8} reply — dsp_rom_version()
// narrowed to this engine (hle_compat.c keeps the Mad2* spelling for the cosim
// bridge). The digit IS the ROM generation, so this engine answers 6;
// DSPROMVER=<d> forces a digit, DSPROMVER=0 suppresses the reply (A/B hatch).
static uint8_t rom6_rom_version_digit(void) {
    const char* e = getenv("DSPROMVER");
    if (e && *e >= '1' && *e <= '9') return (uint8_t)(*e - '0');
    return 6u;
}
static int rom6_rom_version_answer(void) {
    const char* e = getenv("DSPROMVER");
    return !(e && *e == '0' && !e[1]);
}

// ===========================================================================================
// Owned DSP-region WRITE: mailbox ack + code-block reply pump (verbatim from the retired scaffold), plus the
// MDISND (m2d) observer that de-wraps the record and calls HandleMdiPacket / the SIML capture.
// ===========================================================================================
static void rom6_on_host_interrupt(Rom6Dsp* r, const DspHostServices* svc) {
    if (!svc->mem.base || !r->drv.running) return;

    uint32_t cobba = svc->fw.cobba & svc->mem.mask;
    if (svc->mem.base[cobba] || svc->mem.base[cobba + 1]) {
        svc->mem.base[cobba] = 0;
        svc->mem.base[cobba + 1] = 0;
    }

    // Short MDI is part of the host-interrupt transaction, not a polled timer.
    uint32_t sc = 0x000100DCu & svc->mem.mask;
    if (svc->mem.base[sc] || svc->mem.base[sc + 1]) {
        uint8_t param = svc->mem.base[sc], type = svc->mem.base[sc + 1];
        uint16_t arfcn = r->measurementArfcn ? r->measurementArfcn : r->servingArfcn;
        svc->mem.base[sc] = 0;
        svc->mem.base[sc + 1] = 0;
        if ((type == 0x45 && param != 0) || type == 0x4B) {
            uint8_t pl[168];
            uint8_t len = rom6_b_rssi83(pl, arfcn, ROM6_DEFAULT_RSSI);
            rom6_enqueue(r, 0x83, pl, len);
            if (type == 0x4B) {
                len = rom6_b_rssi8b(pl, arfcn);
                rom6_enqueue(r, 0x8B, pl, len);
            }
            // 0x84 with no random-access burst to report: an all-zero RA_INFO, exactly as the
            // ROM-4 engine emits outside its RANDOM_ACCESS phase. It MUST still be a full
            // 8-octet report — the firmware's RA_INFO handler (0x2DB904, see rom6_b_ra_info)
            // unconditionally reads payload[0..3], and the MCU allocates its broker buffer from
            // the record's own length byte, so a short record makes it read past that buffer.
            // RA 0 / frame 0 simply never matches a real Immediate Assignment.
            len = rom6_b_ra_info(pl, 0x00, 0u);
            rom6_enqueue(r, 0x84, pl, len);
        }
    }
    rom6_pump_mdircv(r, svc);
}

static int rom6_write(void* ctx, const DspHostServices* svc, uint32_t addr, int size, uint32_t value) {
    Rom6Dsp* r = (Rom6Dsp*)ctx;
    if (addr == 0x00020002u && (value & 0xFFu) == 0x01u)
        r->drv.running = 0;                              // MCU put DSP in reset: warm-reboot re-arm
    if (addr == svc->fw.dsp_mbox0) { r->drv.ack[1] = (uint16_t)value ? (uint16_t)value : 1; r->drv.acks++; return 1; }
    if (addr == svc->fw.dsp_mbox1) {
        uint32_t hp = svc->fw.mdircv_head & svc->mem.mask;
        uint16_t head = (uint16_t)((svc->mem.base[hp] << 8) | svc->mem.base[hp + 1]);
        if (head == 0) { r->drv.ack[0] = (uint16_t)value ? (uint16_t)value : 1; r->drv.acks++; return 1; }
        return 0;
    }
    // DSPIF bit2 is the host->DSP interrupt event. All host-side command
    // consumption is tied to this edge; no timer loop polls command registers.
    if ((addr == 0x00030000u || addr == 0x00030001u) && size >= 1) {
        uint16_t v = size >= 2 ? (uint16_t)value
                   : addr == 0x00030001u ? (uint16_t)(value & 0xFFu)
                   : (uint16_t)((value & 0xFFu) << 8);
        if (v & 0x0004u) rom6_on_host_interrupt(r, svc);
        return 0;
    }
    // The MCU has consumed an MDIRCV record. Commit the new consumer pointer
    // before pumping, exactly like Noks' OnSharedWrite(0x1CA).
    if (svc->fw.mdircv_head && svc->mem.base && addr == svc->fw.mdircv_head && size >= 2) {
        uint32_t hp = addr & svc->mem.mask;
        svc->mem.base[hp] = (uint8_t)(value >> 8);
        svc->mem.base[(hp + 1u) & svc->mem.mask] = (uint8_t)value;
        rom6_pump_mdircv(r, svc);
        return 1;
    }
    // MDISND (m2d) write-pointer observer: de-wrap the freshly-enqueued record, then dispatch.
    if (svc->fw.mdisnd_tail && svc->mem.base && addr == svc->fw.mdisnd_tail && size >= 2) {
        uint16_t prev = r->drv.mdisnd_prev;
        uint32_t ring = svc->fw.mdisnd_tail - svc->fw.mdisnd_q;
        uint32_t off0 = (uint32_t)prev * 2;
        if (off0 < ring && (value & 0xFFFFu) != prev) {
            uint32_t b = svc->fw.mdisnd_q;
            uint8_t  rlen = svc->mem.base[(b + (off0 % ring)) & svc->mem.mask];
            uint8_t  op   = svc->mem.base[(b + ((off0 + 1u) % ring)) & svc->mem.mask];
            // Copy the payload out of the ring into a flat buffer (handles the ring wrap).
            uint8_t  buf[192];
            // MDISND word0 is {payload-length, opcode}; the length does NOT include the opcode.
            // Treating it as a whole-record length truncated every request by one byte (notably
            // SEND_BLOCK's final LAPDm octet) and diverged from both silicon traces and Dsp.cs.
            unsigned plen = rlen;
            if (plen > sizeof buf) plen = sizeof buf;
            for (unsigned k = 0; k < plen; ++k)
                buf[k] = svc->mem.base[(b + ((off0 + 2u + k) % ring)) & svc->mem.mask];

            if (op == 0x70) {                            // local-security handshake (SIML) — CAPTURE
                uint8_t sub = plen ? buf[0] : 0u;
                if (getenv("ROM6_LOG"))
                    fprintf(stderr, "[rom6] SIML m2d {%02X 70 %02X} plen=%u body=%02X %02X %02X %02X @step=%llu\n",
                            rlen, sub, plen, plen>1?buf[1]:0, plen>2?buf[2]:0, plen>3?buf[3]:0, plen>4?buf[4]:0,
                            (unsigned long long)svc->clock.dsp_steps);
                if (sub == 0x0D) {                       // run self-test
                    r->drv.st_req = 1;
                } else if (sub == 0x0A) {                // DSP ROM version query -> want 0xC8
                    if (rom6_rom_version_answer()) r->siml_want |= 8u;   // opt-in only (DSPROMVER=0 skips)
                } else if (sub == 0x13) {                // seed download / MSID setup -> want 0x34
                    if (plen == 6) {
                        // 6-byte form is {13, xx, seed32}: capture the seed so the
                        // 0x34 reply can be minted live (shared dsp_resolve_34_msid).
                        for (int i = 0; i < 4; ++i) r->siml_seed[i] = buf[2 + i];
                        r->siml_seed_valid = 1u;
                    } else {
                        for (int i = 0; i < 13 && (unsigned)(1 + i) < plen; ++i) r->siml_msid[i] = buf[1 + i];
                    }
                    r->siml_want |= 1u;
                } else if (sub == 0x16) {                // 24-byte SIML block -> want 0x35
                    for (int i = 0; i < 24 && (unsigned)(2 + i) < plen; ++i) r->siml_block[i] = buf[2 + i];
                    r->siml_want |= 2u;
                } else if (sub == 0x17) {                // final validation -> want 0x36
                    r->siml_want |= 4u;
                }
            } else {                                     // network / L1 opcode -> reference dispatch
                rom6_handle_mdi(r, svc, op, buf, plen);
            }
            if (getenv("ROM6_M2DLOG")) {
                fprintf(stderr, "[rom6 m2d] op=0x%02X len=%u @step=%llu data=",
                        op, rlen, (unsigned long long)svc->clock.dsp_steps);
                for (unsigned _i = 0; _i < plen && _i < 16; ++_i) fprintf(stderr, "%02X", buf[_i]);
                fprintf(stderr, "\n");
            }
        }
        r->drv.mdisnd_prev = (uint16_t)(value & 0xFFFFu);
        // ProcessMdiSnd owns both queue indices: commit producer and advance the
        // consumer to it after the complete record has been dispatched.
        {
            uint32_t tp = svc->fw.mdisnd_tail & svc->mem.mask;
            svc->mem.base[tp] = (uint8_t)(value >> 8);
            svc->mem.base[(tp + 1u) & svc->mem.mask] = (uint8_t)value;
            svc->mem.base[(tp + 2u) & svc->mem.mask] = (uint8_t)(value >> 8);
            svc->mem.base[(tp + 3u) & svc->mem.mask] = (uint8_t)value;
        }
        rom6_pump_mdircv(r, svc);
        return 1;
    }
    if (addr == svc->fw.dsp_cb_reply) {
        uint16_t v = (uint16_t)(value & 0xFFFFu);
        if (v && r->phase < ROM6_UPLOAD) r->phase = ROM6_UPLOAD;
        if (v != 0x0004u)               r->drv.cb_deadline_cyc = svc->clock.rtc_mono + 256u;
        else if (r->drv.cb_reqblk == 0x14) { r->drv.cb_reqblk = 0x01; r->drv.cb_deadline_cyc = svc->clock.rtc_mono + 256u; }
        else if (r->drv.cb_reqblk == 0x01) { r->drv.cb_reqblk = 0x02; r->drv.cb_deadline_cyc = svc->clock.rtc_mono + 256u; }
        else                            r->drv.cb_deadline_cyc = 0;
        r->drv.cb_armed_nz = (v != 0);
        rom6_refresh_wake(r);   // cb_deadline_cyc re-armed or disarmed above
        return 1;
    }
    return 0;
}

// ===========================================================================================
// AdvanceTo(cycles) — asynchronous RF/GSM event dispatcher.
// ===========================================================================================
static void rom6_sync_cycle(void* ctx, const DspHostServices* svc, uint64_t cycles) {
    (void)svc;
    ((Rom6Dsp*)ctx)->currentCycles = cycles;
}

static uint64_t rom6_next_wake(void* ctx, const DspHostServices* svc) {
    (void)svc;
    /* Cached deadline: rom6_refresh_wake() re-derives the min-scan at every
     * queue/flag mutation, so the per-ARM-step scheduler poll is one load. */
    return ((const Rom6Dsp*)ctx)->wakeDeadline;
}

static void rom6_advance_to(void* ctx, const DspHostServices* svc, uint64_t cycles) {
    Rom6Dsp* r = (Rom6Dsp*)ctx;
    r->currentCycles = cycles;

    if (cycles >= r->nextRachTxCycle) {
        uint64_t eventCycles = r->nextRachTxCycle;
        uint8_t ra = r->rachReference;
        uint32_t reqfn = r->rachRequestFn;
        r->nextRachTxCycle = UINT64_MAX;
        rom6_enq_imm_assign_at(r, ra, reqfn, eventCycles);
        if (getenv("ROM6_LOG"))
            fprintf(stderr, "[rom6] RACH transmitted RA=0x%02X reqFN=%u @cycle=%llu\n",
                    ra, reqfn, (unsigned long long)eventCycles);
    }

    rom6_expire_stale(r, cycles);
    rom6_pump_delayed(r, cycles);

    if (r->incomingPagingActive && !r->incomingPagingAnswered &&
        !r->dedicatedConfigured && cycles >= r->nextIncomingPagingCycle) {
        uint64_t eventCycles = r->nextIncomingPagingCycle;
        rom6_enq_paging_at(r, r->pagingOffset, 1, eventCycles);
        r->incomingPagingBursts++;
        if (getenv("ROM6_LOG"))
            fprintf(stderr,
                    "[rom6] incoming paging block FN=%u T3=%u burst=%u\n",
                    rom6_frame_at(eventCycles),
                    rom6_frame_at(eventCycles) % 51u,
                    r->incomingPagingBursts);
        if (r->incomingPagingBursts >= 8u) {
            // One burst run is not a verdict. The MS answers a page only from
            // idle, and after a delivery it may still be busy with what we just
            // sent — a binary SMS hands off to an application (WAP push opens
            // the settings note), which takes far longer than dropping text
            // into the inbox. Measured: the second of two binary messages was
            // never delivered because all 8 bursts landed while the MS was busy
            // and the service was then stranded in the queue for good. A real
            // network keeps paging, so back off and run the cycle again.
            if (++r->incomingPagingCycles < ROM6_PAGING_CYCLES) {
                r->incomingPagingBursts = 0;
                r->nextIncomingPagingCycle += 8u * 51u * ROM6_CYCLES_PER_FRAME;
            } else {
                r->incomingPagingActive = 0;
                r->nextIncomingPagingCycle = UINT64_MAX;
            }
        } else {
            r->nextIncomingPagingCycle += 2u * 51u * ROM6_CYCLES_PER_FRAME;
        }
    }

    // Dedicated LAPDm and block requests are independent scheduled events. Downlink
    // frames are kept raw until this point, so their GSM FN comes from the slot that
    // actually emitted them, never from the MCU write that happened to create them.
    if (r->nextCsdDataCycle != UINT64_MAX && cycles >= r->nextCsdDataCycle) {
        if (r->callState == 2u && r->callBearer == ROM6_BEARER_UDI) {
            rom6_send_csd_data_block(r);
            r->nextCsdDataCycle += (uint64_t)ROM6_CSD_DATA_FRAMES * ROM6_CYCLES_PER_FRAME;
            // Service any request the gateway parked for the host. Doing it on
            // the data cadence means every native front end (GUI, trace tools)
            // gets the fetch path without wiring anything of its own.
            wap_host_pump(&r->csdPpp.wap);
        } else {
            r->nextCsdDataCycle = UINT64_MAX;      // call gone: stop feeding the channel
        }
    }
    if (r->dedicatedConfigured) {
        // Downlink slot spacing. SDCCH/8 carries one block per 51-frame control multiframe
        // (~235 ms), which is what every already-green path uses. A FACCH does NOT: it steals
        // traffic bursts, so consecutive blocks are ~8 frames apart (~37 ms). Measured need:
        // once the MS is assigned a traffic channel it establishes with SABM and expects UA
        // inside T200 — at the 51-frame spacing our UA always arrives late, the MS retries N200
        // times and then sends ASSIGNMENT FAILURE (cause 0x6F), which is exactly what the trace
        // showed before this. Only traffic logches change; SDCCH keeps its 51 frames.
        uint64_t period = (uint64_t)(rom6_logch_is_traffic(r->dedicatedLogch) ? 8u : 51u) * ROM6_CYCLES_PER_FRAME;
        if (cycles >= r->nextDedicatedCycle) {
            uint64_t eventCycles = r->nextDedicatedCycle;
            if (r->dedicatedHead != r->dedicatedTail) {
                if (getenv("ROM6_LOG")) {
                    const uint8_t* frame = r->dedicatedFrames[r->dedicatedHead];
                    fprintf(stderr,
                            "[rom6] dedicated downlink addr=%02X ctrl=%02X li=%02X @cycle=%llu data=",
                            frame[0], frame[1], frame[2],
                            (unsigned long long)eventCycles);
                    for (unsigned i = 0; i < 23; ++i)
                        fprintf(stderr, "%02X", frame[i]);
                    fputc('\n', stderr);
                }
                rom6_dl_lapdm_at(r, r->dedicatedFrames[r->dedicatedHead], eventCycles);
                r->dedicatedHead = (uint8_t)((r->dedicatedHead + 1u) % ROM6_DEDICATED_N);
            } else {
                static const uint8_t fill[23] = {
                    0x03, 0x03, 0x01,
                    0x2B,0x2B,0x2B,0x2B,0x2B,0x2B,0x2B,0x2B,0x2B,0x2B,
                    0x2B,0x2B,0x2B,0x2B,0x2B,0x2B,0x2B,0x2B,0x2B,0x2B };
                rom6_dl_lapdm_at(r, fill, eventCycles);
            }
            r->nextDedicatedCycle += period;
            if (r->dedicatedReleasePending && r->dedicatedHead == r->dedicatedTail) {
                r->dedicatedConfigured = 0;
                r->dedicatedReleasePending = 0;
                r->nextDedicatedCycle = UINT64_MAX;
                r->nextDedicatedBlkReqCycle = UINT64_MAX;
                // A host service may have arrived while registration still owned
                // the SDCCH.  Paging cannot start until the release is physically
                // complete, so arm it from this transition instead of relying on
                // a later per-instruction poll.
                rom6_start_next_incoming_paging(r, svc);
            }
        }
        if (r->dedicatedConfigured && cycles >= r->nextDedicatedBlkReqCycle) {
            uint8_t blkreq[1] = { 0x80 };
            rom6_enqueue(r, 0x86, blkreq, 1);
            r->nextDedicatedBlkReqCycle += period;
        }
    }

    // Periodic BCCH broadcast: one SI (rotated by TC) every Cps/4, plus paging at every CCCH
    // block offset of the current multiframe once CCCH is configured (pre-reg = IMSI paging).
    if (r->servingArfcn != 0 && cycles >= r->nextBcchBroadcastCycle) {
        uint64_t eventCycles = r->nextBcchBroadcastCycle;
        uint32_t fn = rom6_frame_at(eventCycles);
        uint32_t tc = (fn / 51u) % 8u;
        // bitplane BCCH-Norm schedule SI_BY_TC = {SI1,SI2,SI3,SI4,SI2,SI2,SI3,SI4} — SI1 at TC0.
        unsigned si = gsm_bts_si_bcch_tc(tc);
        rom6_enq_si_built(r, svc->radio.rf, si, tc, eventCycles);
        if (r->ccchConfigured && !r->dedicatedConfigured) {
            // A broadcast cadence is not itself an incoming-service event. Emit
            // no-identity paging fill here; the incoming call/SMS queue owns IMSI
            // paging and will schedule it only when a real host request exists.
            int imsi = 0;
            for (int i = 0; i < 9; ++i)
                rom6_enq_paging_at(r, GSM_PCH_CCCH_BLOCK_STARTS[i], imsi, eventCycles);
        }
        r->nextBcchBroadcastCycle += (ROM6_CYCLES_PER_FRAME * 217u) / 4u;
    }
    rom6_pump_mdircv(r, svc);
    rom6_refresh_wake(r);   // every deadline rescheduled above — re-cache the min
}

// ===========================================================================================
// Per-step DSP pump is limited to boot/security work. Runtime RF/GSM work lives
// exclusively in the asynchronous scheduler above.
// ===========================================================================================
static void rom6_tick(void* ctx, const DspHostServices* svc) {
    Rom6Dsp* r = (Rom6Dsp*)ctx;
    // NOTE: no dsp_steps++ here — the step clock advances with the dispatcher that
    // owns it; the backend only observes svc->clock. (The old Mad2-embedded tick
    // incremented the counter itself.)
    if (svc->cfg.hle_quiet) return;

    // Idle telemetry heartbeat (never-silent DSP; see the essay at rom6_idle_heartbeat).
    // PERF: one compare per step on the cached ~5 s deadline; the body runs only when
    // the heartbeat is unarmed (hb_next_cyc==0 arms it on the next tick; protocol-ready
    // is re-checked inside, exactly like the old unconditional call did every step) or
    // due.  A quiescent boot now pays ~4 instructions for the heartbeat.
    if (svc->mem.base && (!r->drv.hb_next_cyc ||
                          svc->clock.rtc_mono >= r->drv.hb_next_cyc))
        rom6_idle_heartbeat(r, svc);

    // Boot-loader transport is intentionally separate from the RF/GSM scheduler:
    // this is the legacy HPI codeblock handshake, not radio or frame timing.
    if (r->drv.cb_deadline_cyc && svc->clock.rtc_mono >= r->drv.cb_deadline_cyc && svc->mem.base) {
        r->drv.cb_deadline_cyc = 0;
        uint32_t reply = svc->fw.dsp_cb_reply & svc->mem.mask;
        uint32_t request = svc->fw.dsp_cb_req & svc->mem.mask;
        svc->mem.base[reply] = 0;
        svc->mem.base[(reply + 1u) & svc->mem.mask] = 0;
        if (r->drv.running) {
            if (!r->drv.cb_reqblk) r->drv.cb_reqblk = 0x14;
            svc->mem.base[request] = 0;
            svc->mem.base[(request + 1u) & svc->mem.mask] = r->drv.cb_reqblk;
        }
        if (!r->drv.running) svc->irq.raise_irq(svc->irq.ctx, 4);
        if (r->drv.cb_armed_nz) r->drv.running = 1;
        r->drv.cb_acks++;
        rom6_refresh_wake(r);   // cb_deadline_cyc consumed above
    }

    // SIML local-security + self-test responder — VERBATIM byte behaviour from the retired scaffold. The
    // engine supplies the DECODED "unlocked" record; it does not decrypt (C54x is out of scope, the
    // MCU is a verbatim courier). Priority 0x34 > 0x35 > 0x36 > self-test-0x0D; one reply enqueued
    // per tick (the single-packet egress delivers them one per empty ring window, same cadence).
    if (svc->mem.base) {
        // PERF: cheap latch compare first — a quiescent boot pays one branch;
        // the full want_st derivation (selftest-replied/off loads) runs only
        // when an armed request could be pending.
        if (r->siml_want || r->drv.st_req) {
        int want_st = r->drv.st_req && !r->drv.selftest_replied && !svc->cfg.selftest_off;
        if (r->siml_want || want_st) {
            uint8_t pl[64] = {0}; uint8_t len = 0;
            if (r->siml_want & 1u) {                          // 0x34 MSID reply (msg[11..23])
                pl[0] = 0x34;
                pl[1] = 0x0E;   // see dsp_rom4.c — measured from the 5110 mask ROM (`#340eh`)
                uint8_t msid[13];
                // Shared precedence (dsp_resolve_34_msid), identical to rom4:
                // explicit hex env -> live mint -> pinned override -> legacy
                // captured bytes. Pinned models (e.g. 3310) resolve exactly as
                // before; unpinned ones now mint instead of echoing garbage.
                if (!dsp_resolve_34_msid(&svc->sim, r->siml_seed,
                                        (int)r->siml_seed_valid,
                                        r->siml_msid, msid))
                    for (int i = 0; i < 13; ++i) msid[i] = 0;
                for (int i = 0; i < 13; ++i) pl[3 + i] = msid[i];
                len = 16; r->siml_want &= (uint8_t)~1u;
            } else if (r->siml_want & 2u) {                   // 0x35 decoded record + ciphertext echo
                // Region A = the DECODED unlocked record (msg[12..35]); Region B (msg[36..59]) = a
                // verbatim echo of the 0x16 ciphertext the firmware integrity-checks against EEPROM.
                // (Derivation of region_a's classifier/gate bytes: docs/sim-dsp-groundup/ SIML notes.)
                static const uint8_t region_a[24] = {
                    0xFF,0xFF,0xFF,0xFF,0xFF,0x0F,0x00,0x00, 0x00,0x98,0x00,0x00,
                    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00, 0x08,0x7C,0x00,0x00 };
                pl[0] = 0x35; pl[1] = 0x32; pl[2] = 0x01; pl[3] = 0x00;
                for (int i = 0; i < 24; ++i) pl[4  + i] = region_a[i];
                // Region B = the SIM-lock CIPHERTEXT the firmware integrity-checks against the PMM
                // (v4.18+: 0x280CAC memcmp region_b vs EEPROM param). The real C54x ROM6 derives it by
                // decrypt/re-encrypt of the {70 16} block; our HLE cannot compute that, so we RETRIEVE
                // the real ciphertext from the RAM-backed PMM flash. VERSION-AGNOSTIC + no hardcoded
                // address: the {70 16} block we captured is `[len byte][ciphertext data...]`; the full
                // 24-byte ciphertext is that data in flash (the MDI record is ~1 byte short of it). We
                // locate the data signature (block bytes after the leading length) in the upper flash
                // (PMM/parameter/NVRAM area) and read the 24-byte ciphertext there. Default = verbatim
                // echo (older builds like v5.79 have no crypto check, and the search simply no-ops).
                for (int i = 0; i < 24; ++i) pl[28 + i] = r->siml_block[i];
                // The captured block IS the ciphertext prefix (siml_block[0]=ciphertext[0]); the MDI
                // record is ~1 byte short of the full 24, so we locate the block's 16-byte signature in
                // the upper flash (PMM/parameter/NVRAM) and read the complete 24-byte ciphertext there.
                int crypto_present = 0;   // PMM ciphertext exists -> this build gates on the crypto check
                if (svc->mem.base) {
                    const uint8_t* sig = &r->siml_block[0];
                    // Search the model's upper flash (PMM/parameter/EEPROM), not a fixed 2 MB
                    // window: on 4 MB images (3330 etc.) the flash maps to ARM [flash_base,
                    // flash_base+flash_size) so the PMM/EEPROM ciphertext lands ~0x5E0046, well
                    // past the old hardcoded 0x400000 ceiling. Scan from just above the code up
                    // to the end of this model's flash so the block is found on every geometry.
                    // (Dispatch snapshots flash_base/flash_size with the same
                    // model-or-0x400000/0 fallback, so the sum matches the old hi exactly.)
                    uint32_t hi = svc->fw.flash_base + svc->fw.flash_size;
                    for (uint32_t a = 0x300000u; a + 24u <= hi; ++a) {
                        int ok = 1;
                        for (int k = 0; k < 16; ++k)
                            if (svc->mem.base[(a + (uint32_t)k) & svc->mem.mask] != sig[k]) { ok = 0; break; }
                        if (ok) {
                            for (int i = 0; i < 24; ++i) pl[28 + i] = svc->mem.base[(a + (uint32_t)i) & svc->mem.mask];
                            crypto_present = 1;
                            if (getenv("ROM6_LOG"))
                                fprintf(stderr, "[rom6] SIML ciphertext located in PMM @0x%X\n", a);
                            break;
                        }
                    }
                }
                // The MCU already SENDS the SIM-lock ciphertext in the {70,16} message, so the
                // captured block IS the ciphertext (Region B above already echoes it verbatim) —
                // a non-blank captured block means this is a crypto build, no flash copy required.
                // The finder above only matters for builds whose message capture came up short;
                // when it misses but the block is real (e.g. the 7110 decodes the record to RAM,
                // so no flash copy exists to find), gate on the captured block itself.
                if (!crypto_present)
                    for (int k = 0; k < 24; ++k)
                        if (r->siml_block[k] != 0xFFu) { crypto_present = 1; break; }
                // Route the decode-commit for CRYPTO builds (v4.18 NHM-5 and kin, where the security
                // block is populated in PMM) into the firmware's own live-table write.
                //
                // The v4.18 0x35 handler (0x2809E8) has two commit paths that memcpy region_a into the
                // live SIM-lock table 0x117B10: the streaming write (0x280A90, gated [0x117AEB]==1, never
                // armed for a first record) and the else-write (0x280D2C, gated r5==1). A per-build
                // security flag ([0x11FE59] bit7, set on v4.18) makes the field-classifier at 0x280AF6
                // fall through to 0x280B92 which sets r7=1; with r7==1 the handler takes the crypto branch
                // (0x280C8A: integrity-memcmp region_b vs the PMM ciphertext, then 0x27F7B6 which only
                // STAGES region_a to 0x117AF0 and emits {70 17}) and clears r5 at 0x280CA6 -> the live
                // table is never written and the evaluator (0x27FDF0, reads 0x117B10) keeps rejecting.
                //
                // The classifier routes on region_a[9]: 0x98 (>=0x80) reaches 0x280B92 which sets r7=1
                // (crypto branch); a value in [0x78,0x80) instead reaches 0x280B42 where region_a[20] bit3
                // (0x08, set) makes 0x280B48 branch to 0x280BCC WITHOUT setting r7. With r7==0 and r5
                // still 1 (region_a[10..11]/[22..23] match the state-2 comparand 0), 0x280C86 falls to
                // 0x280D08 -> 0x280D0A -> 0x280D26 (r5==1) -> 0x280D2C: the firmware's OWN code memcpy's
                // region_a into the live table 0x117B10. region_a[9] is not read by the evaluator
                // (0x27FDF0 checks record bytes [8]/[17]/[21]), so the committed unlocked record is
                // functionally identical to v5.79's (wildcard compare + cleared enable/status).
                //
                // The non-v4.18 reference builds (v5.79 3310, 8850, 8210) ALSO populate a PMM security
                // block, so crypto_present is set for them too and they likewise receive region_a[9]=0x78.
                // That is benign: their per-build security flag ([0x11FE59]-analog bit7) is CLEAR, so
                // their 0x35 handler never enters the crypto-routing classifier at all and byte[9] does
                // not steer their (already-working) direct commit; the evaluator ignores byte[9] either
                // way. Verified: v5.79 still reaches Set-time, 8850/8210 still reach Security-code.
                if (crypto_present) pl[4 + 9] = 0x78;
                len = 52; r->siml_blkidx++; r->siml_want &= (uint8_t)~2u;
            } else if (r->siml_want & 4u) {                   // 0x36 terminal verdict, pass=0 -> unlocked
                pl[0] = 0x36; len = 4; r->siml_want &= (uint8_t)~4u;
            } else if (want_st) {                             // self-test verdict {0x0D,0} pass
                // The self-test MUST take the window ahead of the ROM-version answer. The
                // responder emits one reply per empty-ring egress window, so letting 0xC8 go
                // first delays the self-test by a window and re-times the 0x34/0x35/0x36
                // sequence the SIM-lock path depends on — that is exactly what drifted the
                // 3310 guard boot to "SIM card not accepted" when the version reply was first
                // added. 0xC8 is not boot-critical, so it waits its turn.
                pl[0] = 0x0D; pl[1] = 0x00; len = 2;
                r->drv.selftest_replied = 1; r->drv.st_req = 0;
            } else {                                          // 0xC8 DSP ROM version (msg[11] = pl[3])
                uint8_t rv = rom6_rom_version_digit();
                // len 4, not 16: only msg[11] (= pl[3]) carries the version digit. The 16
                // here was copied from the MSID reply, which genuinely needs it — padding a
                // 4-byte answer out to 16 makes the record 9 ring words instead of 3.
                pl[0] = 0xC8; pl[3] = rv;
                len = 4; r->siml_want &= (uint8_t)~8u;
            }
            if (getenv("ROM6_LOG"))
                fprintf(stderr, "[rom6] SIML d2m 0x74 sub=0x%02X len=%u -> %02X %02X %02X %02X %02X %02X @step=%llu\n",
                        pl[0], len, len>0?pl[0]:0, len>1?pl[1]:0, len>2?pl[2]:0, len>3?pl[3]:0, len>4?pl[4]:0, len>5?pl[5]:0,
                        (unsigned long long)svc->clock.dsp_steps);
            rom6_enqueue(r, 0x74, pl, len);
            rom6_pump_mdircv(r, svc);
        }
        }
    }
}



// --- Owned-backend lifecycle and snapshot hooks (10C flip) ----------------------
// State is a heap Rom6Dsp while the dispatcher roots it at Mad2.rom6
// (machine_dsp_ctx); both spellings funnel through rom6_state_init() above.
// The snapshot is a whole-struct copy: Rom6Dsp holds no pointers — MdiQueue,
// DspDriverState, RlpPeer, PppPeer/WapGw are all value aggregates — so every
// execution-affecting byte crosses in sizeof(Rom6Dsp). (The queued IA
// post_opaque re-roots at svc->radio.rf on every schedule, so a restored
// queue's callbacks stay valid for the life of the boot.)
static int rom6_init(void** ctx_out) {
    if (!ctx_out) return -1;
    Rom6Dsp* r = (Rom6Dsp*)calloc(1, sizeof *r);
    if (!r) return -1;
    rom6_state_init(r);
    *ctx_out = r;
    return 0;
}
static void rom6_reset_hook(void* ctx, const DspHostServices* svc) {
    (void)svc;
    if (ctx) rom6_state_init((Rom6Dsp*)ctx);
}
static void rom6_destroy(void* ctx) {
    free(ctx);
}
static size_t rom6_snapshot_size(void* ctx) {
    (void)ctx;
    return sizeof(Rom6Dsp);
}
static int rom6_snapshot_save(void* ctx, void* buf, size_t len) {
    if (!ctx || !buf || len < sizeof(Rom6Dsp)) return -1;
    memcpy(buf, ctx, sizeof(Rom6Dsp));
    return 0;
}
static int rom6_snapshot_load(void* ctx, const void* buf, size_t len, const DspHostServices* svc) {
    (void)svc;
    if (!ctx || !buf || len < sizeof(Rom6Dsp)) return -1;
    memcpy(ctx, buf, sizeof(Rom6Dsp));
    /* Restored state can carry a stale cached deadline; re-derive it so a
     * persisted value cannot miss or spuriously trigger events. */
    rom6_refresh_wake((Rom6Dsp*)ctx);
    return 0;
}

const DspOps mad2_dsp_rom6 = {
    .name     = "rom6",
    .read     = rom6_read,
    .write    = rom6_write,
    .tick     = rom6_tick,
    .sync_cycle = rom6_sync_cycle,
    .next_wake = rom6_next_wake,
    .advance_to = rom6_advance_to,
    .hle_tone = dsp_hle_tone,   // shared HLE COBBA tone reader (dsp/hle/tone.c)
    .init     = rom6_init,
    .reset    = rom6_reset_hook,
    .destroy  = rom6_destroy,
    .snapshot_size = rom6_snapshot_size,
    .snapshot_save = rom6_snapshot_save,
    .snapshot_load = rom6_snapshot_load,
};
