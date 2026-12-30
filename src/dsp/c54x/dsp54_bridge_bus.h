/* Host port of one C54x bridge. All dispatch is bound before the first
 * transaction. These functions and the observer list are process local. */
#ifndef DSP54_BRIDGE_BUS_H
#define DSP54_BRIDGE_BUS_H

#include "dsp/host/dsp_services.h"
#include <stdbool.h>
#include <stdint.h>

struct Dsp54BridgeCtx;
struct Dsp54;

typedef void (*Dsp54BusTap)(struct Dsp54 *, const DspHostServices *, int level,
                            bool write, uint32_t addr, int size, uint32_t value);

typedef void (*Dsp54WordTap)(struct Dsp54BridgeCtx *, const DspHostServices *,
                             uint32_t addr, uint16_t value);

typedef struct {
    int (*read)(struct Dsp54BridgeCtx *, const DspHostServices *, uint32_t addr,
                int size, uint32_t ram, uint32_t *out);
    int (*write)(struct Dsp54BridgeCtx *, const DspHostServices *, uint32_t addr,
                 int size, uint32_t value);
    Dsp54WordTap words[3];
    unsigned word_count;
    uint64_t call_start;
    Dsp54BusTap taps[2];
    unsigned count;
    int comm_level;
} Dsp54BridgeBus;

void dsp54_bus_trace_bind(Dsp54BridgeBus *bus);
void dsp54_bus_trace_tail(struct Dsp54 *dsp, uint64_t cycle, uint64_t start,
                         uint32_t addr, uint16_t value);
void dsp54_bridge_bus_bind(Dsp54BridgeBus *bus);
int c54x_crossing(void *ctx, uint32_t addr, int is_write);
int c54x_read(void *ctx, const DspHostServices *svc, uint32_t addr,
              int size, uint32_t ram_value, uint32_t *out);
int c54x_write(void *ctx, const DspHostServices *svc, uint32_t addr,
               int size, uint32_t value);

#endif
