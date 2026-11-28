// DspDriverState — backend-owned DSP driver state (Phase 10C flip, unit F-A).
//
// The MCU-visible DSP driver handshake (mailbox acks, code-block upload,
// self-test trigger/reply, idle heartbeat, running latch) used to live in
// shared Mad2 fields reachable by every backend. Exactly one backend is
// active per boot, so the state is backend-owned: each engine context
// (Rom4Dsp, Rom6Dsp, Dsp54BridgeCtx) embeds one of these by value, and the
// whole-Mad2 memset/snapshot pod carries it with no schema work.
//
// Shared MDI/mailbox helpers (dsp_mailbox_*, mdi_queue_post,
// mdi_gsm_dsp_radio_tick, dsp_mailbox_tick) take an explicit
// DspDriverState* — callers pass their own engine's block, never a whole
// Mad2*. Deliberately NOT homed here (composition-owned roots that stay
// in Mad2): dsp_steps (clock root, crossed by value), dsp_selftest_off /
// dsp_hle_quiet (immutable-after-init boot config, projected by value at
// dispatch), dsp_override (selection mirror, 10A territory).
#pragma once

#include <stdint.h>

typedef struct DspDriverState {
    uint16_t ack[2];         // pending DSP->MCU ack tokens, slots 0/1 (consume-once)
    uint64_t acks;           // count of mailbox acks issued
    uint16_t mdisnd_prev;    // last observed MDISND tail (word index)
    uint64_t hb_next_cyc;    // explicit next idle-MDI event deadline (0 = not armed)
    uint64_t hb_last;        // monotonic cycle of the most recent heartbeat pulse
    uint64_t hb_pulses;      // heartbeat pulse count (diagnostic)
    uint64_t cb_deadline_cyc; // rtc_mono deadline for the next code-block request (0 = inactive)
    uint8_t  cb_reqblk;      // codeblock index the DSP requests at [0x100E2]
    uint64_t cb_acks;        // count of code-block acks issued
    uint8_t  cb_armed_nz;    // pump cycle armed by a REAL block delivery (not init clear)
    uint8_t  selftest_replied; // self-test result delivered (one-shot guard)
    uint8_t  st_req;         // MDISND {0x70,0x0D} self-test request observed
    uint8_t  running;        // DSP code running latch (first real block acked)
    uint8_t  no_keepalive;   // suppress the perpetual MDIRCV keep-alive heartbeat
    // Preserve the MCORE and engine snapshots' retired diagnostic slots.
    uint8_t  reserved_msg_injected;
    uint64_t reserved_msg_deadline;
    uint8_t  reserved_siml[41];
} DspDriverState;
