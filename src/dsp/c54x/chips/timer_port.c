#include "timer_port.h"

#include <assert.h>

void dsp_timer_port_reset(DspTimerPort *port, uint64_t clock)
{
    *port = (DspTimerPort){ .clock = clock, .counter = { .tim = 0xffff, .prd = 0xffff } };
}

/* Timer underflow reaches IFR two clocks later. Retain the last two
 * edges even when a one-clock period generates consecutive requests. */
static uint64_t advance(DspTimerPort *port, uint64_t end, bool stopped)
{
    uint64_t start = port->clock;
    if (end <= start)
        return 0;
    uint64_t clocks = end - start;
    port->clock = end;
    uint64_t first = 0;
    if (port->pending & 1)
        first = start + 1;
    else if (port->pending && clocks >= 2)
        first = start + 2;
    port->pending = clocks == 1 ? port->pending >> 1 : 0;
    if (stopped)
        return first;
    if (port->hold) {
        --clocks;
        port->hold = 0;
    }
    unsigned offset = dsp_timer_advance(&port->counter, clocks);
    if (!offset)
        return first;
    uint64_t since = clocks - offset;
    if (!first && since >= 2)
        first = end - since + 2;
    unsigned period = (port->counter.prd + 1u) * dsp_timer_divisor(&port->counter);
    uint64_t last = since < period ? since : since % period;
    if (!last)
        port->pending |= 2;
    if (last == 1 || (period == 1 && since))
        port->pending |= 1;
    return first;
}

uint64_t dsp_timer_sync(DspTimerPort *port, uint64_t through, bool stopped)
{
    uint64_t first = 0;
    while (port->count && port->writes[0].at <= through) {
        DspTimerWrite w = port->writes[0];
        /* The old counter can roll over on the settling clock. */
        uint64_t irq = advance(port, w.at, stopped);
        if (!first)
            first = irq;
        dsp_timer_write(&port->counter, w.reg, w.value);
        if (w.reg == DSP_TCR && (w.value & DSP_TRB))
            port->hold = 1;
        --port->count;
        for (unsigned i = 0; i < port->count; ++i)
            port->writes[i] = port->writes[i + 1];
    }
    uint64_t irq = advance(port, through, stopped);
    return first ? first : irq;
}

uint64_t dsp_timer_deadline(const DspTimerPort *port, bool stopped)
{
    uint64_t next = port->count ? port->writes[0].at : UINT64_MAX;
    if (port->accept_at && port->accept_at < next)
        next = port->accept_at;
    unsigned due = 0;
    if (port->pending)
        due = port->pending & 1 ? 1 : 2;
    else if (!stopped) {
        due = dsp_timer_due(&port->counter);
        if (due)
            due += 2 + port->hold;
    }
    if (due && due < next - port->clock)
        next = port->clock + due;
    return next;
}

uint16_t dsp_timer_port_read(DspTimerPort *port, C54 *cpu, unsigned reg)
{
    /* The measured timer bus adds a read clock and requires three
     * clocks from a write to the following read address phase. */
    uint64_t now = cpu->cycles + cpu->remaining;
    uint64_t sample = port->write_ready && now <= port->write_ready
                    ? port->write_ready + 1 : now;
    c54_wait(cpu, (uint16_t)(1 + sample - now));
    if (sample == port->clock)
        return dsp_timer_read(&port->counter, reg);
    DspTimerPort projected = *port;
    dsp_timer_sync(&projected, sample, false);
    return dsp_timer_read(&projected.counter, reg);
}

void dsp_timer_port_write(DspTimerPort *port, C54 *cpu, unsigned reg, uint16_t value)
{
    uint64_t now = cpu->cycles + cpu->remaining;
    if (now < port->write_ready) {
        c54_wait(cpu, (uint16_t)(port->write_ready - now));
        now = port->write_ready;
    }
    port->write_ready = now + 2;
    /* Grants stop at the first completion. At most one older write
     * survives when a double-word store issues its two bus accesses. */
    assert(port->count < sizeof port->writes / sizeof port->writes[0]);
    port->writes[port->count++] = (DspTimerWrite){ port->write_ready, value, (uint8_t)reg };
    c54_end_grant(cpu, port->writes[0].at);
}
