#ifndef GSM_BTS_HLE_H
#define GSM_BTS_HLE_H

/* HLE BTS/MDI adapter contract (refactor Phase 8.1). Pure protocol types:
 * stdint-only, no hardware/DSP/env/host-I/O/global dependencies.
 * The contract is what HLE DSP engines (ROM4/ROM6) and the web bridge use
 * to obtain cell broadcast content from the single BTS owner instead of
 * their private templates. Radio events carry the issue generation so
 * stale events die at the boundary via gsm_air_event_current(). */

#include <stdint.h>

#include "gsm/bts/gsm_bts.h"
#include "gsm/bts/gsm_bts_air.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Radio event kinds an HLE engine hands to the common BTS interface. */
typedef enum DspRadioEventKind {
    DSP_RADIO_SI_REQUEST = 0,
    DSP_RADIO_UL_BLOCK,
    DSP_RADIO_ASSIGNMENT_REQ,
    DSP_RADIO_PAGE_REQ,
    DSP_RADIO_MEASUREMENT
} DspRadioEventKind;

/* One immutable HLE radio event: what happened, where on the air, and
 * under which configuration generation. Payload stays with the channel
 * codecs; the event only identifies, orders, and expires. */
typedef struct DspRadioEvent {
    DspRadioEventKind kind;
    GsmAirChannel channel;
    uint32_t fn;
    uint8_t tn;
    uint32_t epoch;
} DspRadioEvent;

void dsp_radio_event_init(DspRadioEvent *ev, DspRadioEventKind kind,
                          GsmAirChannel channel, uint32_t fn, uint8_t tn,
                          uint32_t epoch);

/* Nonzero iff the event is current against the live BTS generation. */
int dsp_radio_event_current(const GsmBtsState *st, const DspRadioEvent *ev);

/* SI block for a BCCH TC slot from the OWNED config (fail-closed: returns
 * 0 and leaves out untouched when unfrozen). This is the single broadcast
 * source ROM4/ROM6 periodic SI emission migrates to (Phase 8.3/8.4). */
int gsm_bts_hle_si(GsmBtsState *st, unsigned tc, uint8_t out[23]);

/* Uplink kinds a ROM engine decodes from one MCU record. RACH carries the
 * single RA octet; LAPDM carries one uplink LAPDm L2 block (SABM/UA/DISC/
 * I/RR as the ROM LAPDm peers already parse them). CSD/RLP data frames
 * are NOT here: they are a data-plane concern, not BTS signalling. */
typedef enum DspUplinkKind {
    DSP_UPLINK_RACH = 0,
    DSP_UPLINK_LAPDM
} DspUplinkKind;

/* LAPDm N201 on CCCH/DCCH: one uplink L2 block is at most 23 octets. */
#define DSP_UPLINK_MAX_BYTES 23u

/* One immutable MCU uplink intent: what the ROM engine decoded, where on
 * the air it applies, and under which configuration generation. This is
 * the HLE-adapter-to-BTS direction of the Phase 8 uplink path (MCU record
 * -> ROM adapter -> intent -> BTS). It is NOT GsmUlBlock: that type is the
 * physical-receiver decode (lane collector + classifier); this one is the
 * already-decoded HLE intent carrying its data inline. */
typedef struct DspUplinkIntent {
    DspUplinkKind kind;
    GsmAirChannel channel;
    uint32_t fn;
    uint8_t tn;
    uint32_t epoch;
    uint8_t len;
    uint8_t data[DSP_UPLINK_MAX_BYTES];
} DspUplinkIntent;

void dsp_uplink_intent_init(DspUplinkIntent *in, DspUplinkKind kind,
                            GsmAirChannel channel, uint32_t fn, uint8_t tn,
                            uint32_t epoch, const uint8_t *data, unsigned len);

/* Nonzero iff the intent is current against the live BTS generation. */
int dsp_uplink_intent_current(const GsmBtsState *st,
                              const DspUplinkIntent *in);

#ifdef __cplusplus
}
#endif

#endif /* GSM_BTS_HLE_H */
