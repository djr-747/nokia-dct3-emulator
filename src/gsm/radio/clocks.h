// Typed clocks (refactor Phase 6).
//
// Distinct domains for the four times in play: BTS frame/timeslot/
// quarter-symbol air time, handset-local CTSI time, MCU cycles, and DSP
// cycles.  Raw uint64_t timestamps flowed freely between these domains, so a
// mistyped divisor silently rephased the radio.  The conversions below mirror
// the exact arithmetic used today (13 MHz master, cycle/12 per
// quarter-symbol, 5000 qs per frame, 625 qs per timeslot, FN modulus
// 2715648); they add types, not new math.  Rephase/early/late/missed-event
// outcomes and the CTSI/DSP conversion service arrive with the radio
// components (Phase 9); CTSI and DSP domains are declared here so call sites
// can already name what they mean.
//
// Pure header: stdint only, no hardware/DSP/env/host-I/O/global dependency.

#ifndef DCT3_GSM_RADIO_CLOCKS_H
#define DCT3_GSM_RADIO_CLOCKS_H

#include <stdint.h>

#define GSM_MCU_HZ            13000000ull  // rtc_mono domain (DCT3 13 MHz)
#define GSM_QS_PER_MCU_CYCLE  12u          // 13 MHz / 12 = one quarter-symbol
#define GSM_QS_PER_FRAME      5000u        // 1250 symbols x 4
#define GSM_MCU_CYCLES_PER_FRAME (GSM_QS_PER_FRAME * GSM_QS_PER_MCU_CYCLE)
#define GSM_QS_PER_SLOT       625u         // 8 timeslots per frame
#define GSM_SLOTS_PER_FRAME   8u
#define GSM_UL_OFFSET_QS      (3u * GSM_QS_PER_SLOT) // TS 45.002 §4.3.1
#define GSM_FN_MODULUS        2715648u     // hyperframe length in frames

enum { GSM_TCH_F_MULTIFRAME = 26, GSM_TCH_F_SACCH_PERIOD = 4 * GSM_TCH_F_MULTIFRAME };

/* Frame numbers wrap at the hyperframe. Exactly half a hyperframe
 * gives no direction, and out-of-range labels carry no timing evidence. */
static inline int gsm_fn_strictly_after(uint32_t newer, uint32_t older)
{
    if (newer >= GSM_FN_MODULUS || older >= GSM_FN_MODULUS)
        return 0;
    const uint32_t delta = (newer + GSM_FN_MODULUS - older) % GSM_FN_MODULUS;
    return delta != 0u && delta < GSM_FN_MODULUS / 2u;
}

/* Contiguous full-rate burst index inside the hyperframe. The SACCH and
 * idle positions do not consume a traffic burst. */
static inline int gsm_tchf_burst_index(uint32_t frame)
{
    const unsigned phase = frame % GSM_TCH_F_MULTIFRAME;
    if (phase == 12u || phase == 25u)
        return -1;
    return (int)(frame / GSM_TCH_F_MULTIFRAME * 24u + phase - (phase > 12u));
}

/* TS 45.002 staggers each TN's four-burst SACCH/F block by half of a
 * traffic multiframe. The first lane's phase also specifies which gap
 * of that timeslot's 26-frame multiframe carries SACCH. */
static inline unsigned gsm_tchf_sacch_start_phase(unsigned tn)
{
    return 12u + 13u * tn;
}

static inline unsigned gsm_tchf_sacch_block_gap(uint32_t frame, unsigned tn)
{
    return (gsm_tchf_sacch_start_phase(tn) + GSM_TCH_F_SACCH_PERIOD -
            frame % GSM_TCH_F_SACCH_PERIOD) % GSM_TCH_F_SACCH_PERIOD;
}

static inline int gsm_tchf_sacch_lane(uint32_t frame, unsigned tn)
{
    const unsigned phase = (frame % GSM_TCH_F_SACCH_PERIOD + GSM_TCH_F_SACCH_PERIOD -
        gsm_tchf_sacch_start_phase(tn)) % GSM_TCH_F_SACCH_PERIOD;
    return phase % GSM_TCH_F_MULTIFRAME ? -1 : (int)(phase / GSM_TCH_F_MULTIFRAME);
}

/* The first write selects the next assigned slot, strictly after the
 * producer's cursor. A delayed uplink can physically fall one frame
 * after its SACCH/F label. Use the same offset as the air scheduler. */
static inline int gsm_tchf_next_sacch_lane(uint32_t frame, unsigned pos_qs,
                                            unsigned tn, unsigned offset_qs)
{
    if (tn >= GSM_SLOTS_PER_FRAME || pos_qs >= GSM_QS_PER_FRAME ||
        offset_qs >= GSM_QS_PER_FRAME)
        return -1;
    const unsigned slot_qs = tn * GSM_QS_PER_SLOT + offset_qs;
    uint32_t target = frame % GSM_FN_MODULUS + GSM_FN_MODULUS;
    if (pos_qs >= slot_qs % GSM_QS_PER_FRAME)
        ++target;
    target -= slot_qs / GSM_QS_PER_FRAME;
    return gsm_tchf_sacch_lane(target % GSM_FN_MODULUS, tn);
}

typedef struct { uint64_t cyc; } McuCycles;  // rtc_mono domain
typedef struct { uint64_t qs; } GsmQs;       // quarter-symbol air time
typedef struct { uint32_t fn; } GsmFn;       // frame number, already modulo
typedef struct { uint8_t tn; } GsmTn;        // timeslot 0..7
typedef struct { uint64_t t; } CtsiTime;     // handset-local CTSI time
typedef struct { uint64_t cyc; } DspCycles;  // DSP clock domain

/* Finite receive-transfer coordinates, independent of board/port encoding. */
typedef struct GsmRadioCaptureGeometry {
    unsigned ordinary_lead_qs;
    unsigned assigned_lead_qs;
    /* Round absolute capture start upward to this QS lattice after lead
     * subtraction; 0/1 imposes no additional quantization. */
    unsigned start_alignment_qs;
} GsmRadioCaptureGeometry;

static inline GsmQs mcu_to_air_qs(McuCycles m) {
    GsmQs q;
    q.qs = m.cyc / GSM_QS_PER_MCU_CYCLE;
    return q;
}

static inline McuCycles air_qs_to_mcu_floor(GsmQs q) {
    McuCycles m;
    m.cyc = q.qs * GSM_QS_PER_MCU_CYCLE;
    return m;
}

static inline GsmFn air_qs_to_fn(GsmQs q) {
    GsmFn f;
    f.fn = (uint32_t)((q.qs / GSM_QS_PER_FRAME) % GSM_FN_MODULUS);
    return f;
}

static inline GsmTn air_qs_to_tn(GsmQs q) {
    GsmTn t;
    t.tn = (uint8_t)((q.qs % GSM_QS_PER_FRAME) / GSM_QS_PER_SLOT);
    return t;
}

static inline GsmFn gsm_fn_add(GsmFn f, uint32_t delta_fn) {
    GsmFn out;
    out.fn = (f.fn + delta_fn) % GSM_FN_MODULUS;
    return out;
}

#endif // DCT3_GSM_RADIO_CLOCKS_H
