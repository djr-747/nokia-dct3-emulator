/* Host endpoints share the AccIF polling deadline. Only the selected
 * DSP route can deliver bytes to the handset. */
#pragma once

#include "boot_trace_config.h"
#include "fbus_bridge.h"
#include "irda_bridge.h"

typedef struct {
    FbusBridge *fbus;
    IrdaBridge *irda;
    uint64_t next_poll;
} BootTraceSerial;

static inline bool boot_trace_serial_open(BootTraceSerial *ports, struct Dct3Machine *machine,
                                          const BootTraceConfig *cfg)
{
    ports->next_poll = 0;
    return fbus_bridge_attach(&ports->fbus, machine, cfg->fbusport, cfg->fbuspty, cfg->fbusbridge)
        && irda_bridge_attach(&ports->irda, machine, cfg->irdaport, cfg->irdapty);
}

static inline uint64_t boot_trace_serial_deadline(const BootTraceSerial *ports)
{
    return ports->fbus || ports->irda ? ports->next_poll : UINT64_MAX;
}

static inline void boot_trace_serial_close(BootTraceSerial *ports)
{
    fbus_bridge_close(ports->fbus);
    irda_bridge_close(ports->irda);
}
