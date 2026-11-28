/* Fixed-rate RF pickup presentation queue.
 * Owns only the bounded host-side SPSC handoff between the emulation producer
 * and audio consumer; it must not inspect GSM timing, DSP state, or firmware. */
#ifndef DCT3_RF_SIDEBAND_QUEUE_H
#define DCT3_RF_SIDEBAND_QUEUE_H

#include <stdint.h>

/* The sideband is generated at the native GUI device rate (48 kHz).  Roughly
 * 680 ms of cushion bounds producer stalls without unbounded host latency. */
#define RF_SIDEBAND_QUEUE_SIZE 32768u

int  rf_sideband_queue_push(int16_t sample);
int  rf_sideband_queue_pop(int16_t *sample);
void rf_sideband_queue_reset(void);
void rf_sideband_queue_mix(int16_t *out, unsigned count);

#endif /* DCT3_RF_SIDEBAND_QUEUE_H */
