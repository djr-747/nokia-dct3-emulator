/* RF speaker-interference mixer contract.
 * Owns an allocation-free, per-instance rectified-envelope/AC-coupling state
 * that converts explicit RF-TX activity into a small PCM artifact; must not own or
 * inspect BTS time, RF scheduling, DSP state, host I/O, environment, or globals. */

#ifndef DCT3_RF_INTERFERENCE_H
#define DCT3_RF_INTERFERENCE_H

#include <stdint.h>

typedef struct RfInterference {
    /* Caller-selected peak contribution in signed PCM units.  Zero disables
     * the effect and makes mix a bit-exact passthrough. */
    uint16_t strength;
    uint32_t sample_rate_hz;
    int32_t envelope_q15;
    int32_t baseline_q15;
    int32_t filtered_q15;
    uint16_t attack_q15;
    uint16_t release_q15;
    uint16_t coupling_q15;
    uint16_t filter_q15;
} RfInterference;

/* Initialize/reset an instance.  Strength is an explicit PCM peak and is
 * clamped to INT16_MAX; no process configuration is consulted. */
void rf_interference_init(RfInterference *rf, uint16_t strength);
void rf_interference_reset(RfInterference *rf);
void rf_interference_set_strength(RfInterference *rf, uint16_t strength);

/* Mix one signed PCM sample.  `tx_burst_active` must describe whether the
 * actual RF transmitter occupies this sample's emulated time.  The caller
 * supplies the producer rate in Hz; a zero rate or NULL state is passthrough.
 * The result is saturated to the signed 16-bit PCM range. */
int16_t rf_interference_mix(RfInterference *rf, int16_t pcm,
                            int tx_burst_active, uint32_t sample_rate_hz);

#endif /* DCT3_RF_INTERFERENCE_H */
