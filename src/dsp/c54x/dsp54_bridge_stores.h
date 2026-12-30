/* Map physical transmit words and opt-in diagnostic addresses before
 * DSP execution. The chip borrows the supplied map for its lifetime. */
#ifndef DSP54_BRIDGE_STORES_H
#define DSP54_BRIDGE_STORES_H

#include <stdint.h>
#include <stdbool.h>
struct Dsp54;

void dsp54_store_filter_init(void);
void dsp54_store_map_bind(struct Dsp54 *dsp, uint64_t *words,
                          uint16_t tx_base, bool coded);
bool dsp54_store_trace_active(void);
void dsp54_store_trace_write(struct Dsp54 *dsp, uint64_t cycle,
                             uint16_t addr, uint16_t old_val, uint16_t new_val);
void dsp54_bridge_bind_writer(struct Dsp54 *dsp, void *opaque);

#endif
