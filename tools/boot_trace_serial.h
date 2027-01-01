/* Host endpoints share the AccIF polling deadline. Only the selected
 * DSP route can deliver bytes to the handset. */
#pragma once

#include "boot_trace_config.h"
#include "fbus_bridge.h"
#include "irda_bridge.h"

typedef struct {
    const BootTraceConfig *config;
    FbusBridge *fbus;
    IrdaBridge *irda;
    uint64_t next_poll;
} BootTraceSerial;

static inline bool boot_trace_serial_open(BootTraceSerial *ports, struct Dct3Machine *machine,
                                          const BootTraceConfig *cfg)
{
#ifdef DCT3_NME3
    const char *port = cfg->modem_port, *pty = cfg->modem_pty;
#else
    const char *port = NULL, *pty = NULL;
#endif
    ports->config = cfg;
    ports->next_poll = 0;
    return fbus_bridge_attach(&ports->fbus, machine, cfg->fbusport, cfg->fbuspty, cfg->fbusbridge,
                              port, pty)
        && irda_bridge_attach(&ports->irda, machine, cfg->irdaport, cfg->irdapty);
}

/* A firmware reset keeps the host descriptors, but resets the DSP
 * serial channel, the modem control inputs and the polling clock. */
static inline bool boot_trace_serial_rebind(BootTraceSerial *ports, struct Dct3Machine *machine)
{
    return (!ports->fbus && !ports->irda) ||
           boot_trace_serial_open(ports, machine, ports->config);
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
