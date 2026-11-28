// Legacy GSM-bridge cell state (refactor Phase 6) + DSP-radio responder
// (Phase 8.2).
//
// The owned per-machine struct survives for mdi_gsm_reset (called from
// mad2_init); the broadcast tick path was deleted in Phase 8.9a (no
// production callers). The responder stays: dsp_mailbox_tick (live via
// the C54x pass-through) calls it, self-gated by GSMBRIDGE=1.

#ifndef MAD2_MDI_GSM_H
#define MAD2_MDI_GSM_H

#include <stdint.h>
#include "dsp/host/dsp_driver.h"

/* Machine-owned cell state (slice 3.3): the MdiGsmState instance lives in
 * Dct3Machine, not in Mad2. Reset takes the owned state; the responder tick
 * takes the machine so the state port and the device it drives stay joined.
 * Call sites holding only a Mad2* go through machine_from_mad2()
 * (transitional, machine/machine.h). */
struct Dct3Machine;

typedef struct MdiGsmState {
    int      en;          // GSMBRIDGE cached (-1 = unread, 0/1 = off/on)
    int      log;         // GSMLOG cached
    int      noguard;     // GSMBRIDGE_NOGUARD: drop the MCU-side safety interlock
    int      stage;       // 0 = await carrier search, 1 = SCH delivered / SI broadcasting
    uint64_t si_next;     // explicit deadline for the next SI block
    int      si_idx;      // SI broadcast cursor (0=SI3,1=SI2,2=SI4, cycling)
    uint64_t si_cad;      // GSMBRIDGE_SI_CAD: mono cycles between SI blocks (0 = unread)
    int      rssi;        // GSMBRIDGE_RSSI cached (answer the 0x56 power scan)
    int      rssi_done;   // one-shot: RSSI results delivered before the SCH
    uint8_t  rssi_type;   // GSMBRIDGE_RSSI_TYPE: 0x83 RSSI_RESULTS (default) or 0x8B ALL
    int      si_stov;     // GSMBRIDGE_SI_STATUS override (-1 = auto)
    int      si;          // SI broadcast sub-feature (default ON under GSMBRIDGE)
    int      cnf;         // channel-change-confirm (0x89) sub-feature (opt-in)
    int      cnf_done;    // one-shot: 0x89 CHANNEL_CHANGED_CNF delivered
    int      meas;        // continuous 0x8A measurement stream (opt-in test)
    uint64_t meas_next;   // explicit deadline for the next 0x8A measurement
    uint8_t  plmn[3];     // refreshed from the active EF_IMSI/EF_AD
    int      dsp_radio_en;   // responder master gate (-1 = unread, 0/1)
    int      dsp_radio_t51;  // type-51 sub-piece gate (-1 = unread, 0/1)
    int      dsp_radio_t51_done; // one-shot: type-51 block posted
} MdiGsmState;

void mdi_gsm_reset(MdiGsmState* gs);
void mdi_gsm_dsp_radio_tick(struct Dct3Machine* mach, struct DspDriverState* drv);

#endif // MAD2_MDI_GSM_H
