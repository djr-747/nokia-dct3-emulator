#ifndef GSM_BTS_SI_H
#define GSM_BTS_SI_H

/* Centralized SI1-SI6 L2 builders (refactor Phase 7.4). Pure protocol:
 * stdint-only, no hardware/DSP/env/host-I/O/global dependencies.
 * Each builder renders the 23-octet L2 payload from a cell snapshot;
 * channel coding (BCCH encode, burst mapping) and the on-air schedule stay
 * with the transmitting path. Gating (BTS on/frozen) also stays out: these
 * build unconditionally, callers decide when to emit.
 *
 * Byte layouts replicate the long-characterized native templates
 * (SI1..SI4 schedule + SI5/SI6 SACCH blocks); the unit test pins them.
 */

#include <stdint.h>

#include "gsm/bts/gsm_bts.h"

#ifdef __cplusplus
extern "C" {
#endif

#define GSM_BTS_SI_L2_BYTES 23u

void gsm_bts_si1_l2(const GsmBtsConfig *cfg, uint8_t out[GSM_BTS_SI_L2_BYTES]);
void gsm_bts_si2_l2(const GsmBtsConfig *cfg, uint8_t out[GSM_BTS_SI_L2_BYTES]);
void gsm_bts_si3_l2(const GsmBtsConfig *cfg, uint8_t out[GSM_BTS_SI_L2_BYTES]);
void gsm_bts_si4_l2(const GsmBtsConfig *cfg, uint8_t out[GSM_BTS_SI_L2_BYTES]);
void gsm_bts_si5_l2(const GsmBtsConfig *cfg, uint8_t out[GSM_BTS_SI_L2_BYTES]);
void gsm_bts_si6_l2(const GsmBtsConfig *cfg, uint8_t out[GSM_BTS_SI_L2_BYTES]);

/* BCCH-Norm SI index (0..3) for TC 0..7: {0,1,2,3,1,1,2,3}. */
unsigned gsm_bts_si_bcch_tc(unsigned tc);

#ifdef __cplusplus
}
#endif

#endif /* GSM_BTS_SI_H */
