/* Host policy for the bounded DSP port observers. */
#ifndef DSP54_PORT_TRACE_H
#define DSP54_PORT_TRACE_H

#include <stdbool.h>
#include <stdint.h>

/* These choices travel with the local backend through reset and restore. */
typedef struct {
    bool log, rflog, rfprodtrace, fcchpairtrace, cobbalog, rf_windowtrace;
} Dsp54PortLog;

Dsp54PortLog dsp54_port_log_settings(void);
void dsp54_port_log_read(uint16_t pa, uint16_t value);
void dsp54_port_log_write(uint16_t pa, uint16_t value);

/* Process-wide observer windows and quotas. These never enter a snapshot. */
typedef struct {
    uint64_t first, last;
    uint32_t ports[8];
    unsigned remaining;
    bool include_pc;
    bool setup, post0050;
    int setup_pa;
    bool p27_source, p27_write;
    uint64_t source_after;
    unsigned source_max, write_remaining;
    bool p29, writes_only;
    int p29_pa;
    unsigned p29_max;
} Dsp54PortTrace;

void dsp54_port_trace_configure(Dsp54PortTrace *trace);
bool dsp54_port_ledger_accept(Dsp54PortTrace *trace, uint64_t host, uint16_t pa);

typedef struct {
    uint16_t sp, st1, ifr, ifr_known, imr, pmst;
    int idle;
    unsigned insn;
} Dsp54PortStatus;

/* A writer PC can be public even when the optional DSP status is private. */
void dsp54_port_ledger_pc(char dir, uint16_t pa, uint16_t value,
                          uint64_t host, uint64_t steps, const char *pc,
                          const char *source, const Dsp54PortStatus *status);

/* The driver records a receive edge before the profile latch changes. */
typedef struct {
    uint64_t rtc, steps, qs;
    uint16_t p03, p04;
} Dsp54RxEdge;

typedef struct {
    uint64_t host, epoch, generation, deadline;
    uint32_t frame, pos, time;
    uint16_t old_gate, gate, pc, mode, channel, schedule;
    uint16_t local[4], fine, coarse, event, limit, state, ifr, imr, known;
    bool cleared;
} Dsp54RxStreamRow;

void dsp54_trace_rx_stream(const Dsp54RxStreamRow *row);
void dsp54_trace_rx_read(unsigned index, uint16_t pc, uint16_t value,
                         uint64_t rtc, uint64_t steps);
void dsp54_trace_rx_close(Dsp54RxEdge edge, uint16_t old_p03, uint16_t compare,
                          uint16_t selected, uint16_t capture, uint16_t sweep,
                          uint16_t image, uint16_t step);
void dsp54_trace_rx_refinement(Dsp54RxEdge edge, uint16_t old_p03, bool complete,
                               bool terminal, uint64_t origin, uint16_t stage);
void dsp54_trace_rx_acquisition(Dsp54RxEdge edge, uint16_t value, uint16_t before,
                                uint16_t after, bool terminal, uint16_t mode, uint16_t desc);
void dsp54_trace_rx_sch(Dsp54RxEdge edge);
void dsp54_trace_rx_release(Dsp54RxEdge edge);
void dsp54_trace_rx_progress(Dsp54RxEdge edge, uint16_t val, bool image, bool sweep);

void dsp54_trace_cobba_read(uint16_t reg, uint16_t value, uint16_t pc);
void dsp54_trace_cobba_select(bool read, uint16_t select, uint16_t reg, uint16_t pc);
void dsp54_trace_cobba_parallel(uint16_t port, uint16_t value, uint16_t pc, unsigned sequence);
void dsp54_trace_cobba_transfer(const char *kind, uint16_t value, unsigned phase,
                                unsigned writes, unsigned valid, const uint16_t local[4],
                                uint64_t host, uint64_t steps, uint16_t pc);

#endif
