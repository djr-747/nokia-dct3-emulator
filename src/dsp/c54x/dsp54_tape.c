/* dsp54_tape — DSP-edge tape capture scaffold (default-off).
 *
 * dsp54_tape_attach() receives a host-owned event sink, installs the core
 * edge hook (PROG/DATA edges) plus nokia_port read/write wrappers (IO
 * edges), and emits HEADER/RESET markers. The host edge owns formatting,
 * configuration, file lifetime, and the END marker.
 * The supplied bus cap limits BUS events; the serve-count counts BUS events
 * only.
 */
#include "dct3_dsp54.h"
#include "calypso_c54x.h"
#include "dsp/host/dsp54_irq_contract_trace.h"

#include <tape.h>

#include <stdint.h>

/* Dsp54's first field is C54xState *s (see dct3_dsp54.c); overlay it to
 * reach the core without touching that TU. */
struct Dsp54CoreHead {
    C54xState *s;
};

extern uint16_t (*nokia_port_read_hook)(uint16_t pa, uint16_t pc);
extern void (*nokia_port_write_hook)(uint16_t pa, uint16_t val, uint16_t pc);

static int g_tape_installed;
static int g_tape_closed;
static uint64_t g_tape_bus_events;
static uint64_t g_tape_bus_cap;
static Dsp54TapeSink g_tape_sink;
static void *g_tape_sink_opaque;

static uint16_t (*g_saved_port_read)(uint16_t pa, uint16_t pc);
static void (*g_saved_port_write)(uint16_t pa, uint16_t val, uint16_t pc);
static void tape_core_int_hook(void *opaque, int vec);

/* Local space code for port-IO edges (the core hook only names PROG/DATA). */
enum { TAPE_EDGE_SPACE_IO = 2 };

static void tape_emit(const ti_c54x_tape_event *event)
{
    if (!g_tape_sink || g_tape_closed)
        return;
    g_tape_sink(g_tape_sink_opaque, event);
}

static void tape_emit_bus(int space, int access, uint32_t addr,
                          uint16_t wval, uint16_t rval)
{
    ti_c54x_tape_event event = { 0 };

    if (g_tape_bus_events >= g_tape_bus_cap)
        return;
    event.kind = TI_C54X_TAPE_BUS;
    event.phase = TI_C54X_BUS_WORD16_ADVANCE_BEGIN;
    event.space = (space == C54X_EDGE_SPACE_PROG)
                      ? TI_C54X_BUS_WORD16_REQUEST_SPACE_PROGRAM
                      : (space == TAPE_EDGE_SPACE_IO
                             ? TI_C54X_BUS_WORD16_REQUEST_SPACE_IO
                             : TI_C54X_BUS_WORD16_REQUEST_SPACE_DATA);
    event.access = (access == C54X_EDGE_ACCESS_WRITE)
                       ? TI_C54X_BUS_WORD16_REQUEST_ACCESS_WRITE
                       : TI_C54X_BUS_WORD16_REQUEST_ACCESS_READ;
    event.transaction_id = 0u;
    event.address_word = addr;
    event.write_value_word = wval;
    event.observation_kind = TI_C54X_BUS_WORD16_OBSERVATION_READY;
    event.read_value_word = rval;
    event.bus_status = TI_C54X_BUS_OK;
    event.int_kind = TI_C54X_TAPE_INT_INVALID;
    event.int_mask = 0u;
    event.int_vector_word = 0u;
    event.after_bus_events = 0u;
    tape_emit(&event);
    g_tape_bus_events++;
}

static void tape_edge_hook(void *opaque, int space, int access,
                           uint32_t addr, uint16_t value)
{
    (void)opaque;
    if (access == C54X_EDGE_ACCESS_WRITE)
        tape_emit_bus(space, access, addr, value, 0u);
    else
        tape_emit_bus(space, access, addr, 0u, value);
}

static uint16_t tape_port_read(uint16_t pa, uint16_t pc)
{
    uint16_t v = g_saved_port_read ? g_saved_port_read(pa, pc) : 0u;

    (void)pc;
    tape_emit_bus(TAPE_EDGE_SPACE_IO, C54X_EDGE_ACCESS_READ, pa, 0u, v);
    return v;
}

static void tape_port_write(uint16_t pa, uint16_t val, uint16_t pc)
{
    (void)pc;
    tape_emit_bus(TAPE_EDGE_SPACE_IO, C54X_EDGE_ACCESS_WRITE, pa, val, 0u);
    if (g_saved_port_write)
        g_saved_port_write(pa, val, pc);
}

int dsp54_tape_attach(Dsp54 *d, Dsp54TapeSink sink, void *opaque,
                      uint64_t bus_cap)
{
    ti_c54x_tape_event event = { 0 };
    struct Dsp54CoreHead *head = (struct Dsp54CoreHead *)d;

    if (g_tape_installed || !d || !sink)
        return 0;
    if (!head->s || head->s->ifr_unknown) {
        dsp54_diag_irq_tape_export_refused(DSP54_IRQ_TAPE_UNKNOWN_IFR);
        return 0;
    }
    g_tape_bus_cap = bus_cap;
    g_tape_sink = sink;
    g_tape_sink_opaque = opaque;
    g_tape_installed = 1;

    event.kind = TI_C54X_TAPE_HEADER;
    tape_emit(&event);

    if (d && head->s)
        c54x_set_edge_hook(head->s, tape_edge_hook, NULL);
    if (d && head->s)
        c54x_set_core_int_hook(head->s, tape_core_int_hook, NULL);

    g_saved_port_read = nokia_port_read_hook;
    g_saved_port_write = nokia_port_write_hook;
    nokia_port_read_hook = tape_port_read;
    nokia_port_write_hook = tape_port_write;

    event.kind = TI_C54X_TAPE_RESET;
    event.after_bus_events = 0u;
    tape_emit(&event);

    return 1;
}

void dsp54_tape_close(void)
{
    ti_c54x_tape_event event = { 0 };

    if (!g_tape_installed || g_tape_closed)
        return;
    event.kind = TI_C54X_TAPE_END;
    tape_emit(&event);
    g_tape_closed = 1;
}

void dsp54_tape_mark_int(Dsp54 *d, int vec)
{
    ti_c54x_tape_event event = { 0 };
    uint16_t mask = (vec >= 16 && vec < 32) ? (uint16_t)(1u << (vec - 16)) : 1u;

    (void)d;
    if (!g_tape_installed)
        return;
    event.kind = TI_C54X_TAPE_INT;
    event.int_kind = TI_C54X_TAPE_INT_VECTOR;
    event.int_mask = mask;
    event.int_vector_word = (uint16_t)vec;
    event.after_bus_events = (uint32_t)g_tape_bus_events;
    tape_emit(&event);
}

void dsp54_tape_mark_irq_evidence(Dsp54 *d, int vec,
                                  C54xIrqEdgeEvidence evidence)
{
    if (!g_tape_installed || g_tape_closed)
        return;
    if (evidence == C54X_IRQ_EDGE_POSSIBLE) {
        /* The legacy INT tape has no validity field. Never export a
         * possible assertion as a concrete event or silently omit it. */
        dsp54_diag_irq_tape_export_refused(DSP54_IRQ_TAPE_POSSIBLE_EDGE);
        dsp54_diag_irq_contract_terminate();
    }
    if (evidence == C54X_IRQ_EDGE_DEFINITE)
        dsp54_tape_mark_int(d, vec);
}

static void tape_core_int_hook(void *opaque, int vec)
{
    (void)opaque;
    dsp54_tape_mark_int(NULL, vec);
}

/* Reboot marker: the MCU's DSP reset release (cold first release and every
 * warm re-release) restarts the CPU at 0xFF80. Replay must reset its CPU
 * state at the same bus position, hence a RESET stamped AFTER the bus
 * events so far. Silent unless the recorder is installed (DSP54_TAPE set);
 * mirrors dsp54_tape_mark_int. */
void dsp54_tape_mark_reset(Dsp54 *d)
{
    ti_c54x_tape_event event = { 0 };

    (void)d;
    if (!g_tape_installed)
        return;
    event.kind = TI_C54X_TAPE_RESET;
    event.after_bus_events = (uint32_t)g_tape_bus_events;
    tape_emit(&event);
}
