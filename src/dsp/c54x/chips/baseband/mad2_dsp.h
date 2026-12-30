#ifndef DCT3_MAD2_DSP_H
#define DCT3_MAD2_DSP_H

#include <stdbool.h>
#include <limits.h>
#include "lib/c54/c54.h"
#include "../pll.h"
#include "../timer_port.h"
#include "hpi.h"
#include "serial.h"

/* Bind the die at power-on. Each device decodes the same logical
 * C54 program addresses, including the seven-bit XPC, differently. */
typedef enum {
    MAD2_DSP_ROM4,
    MAD2_DSP_ROM6
} Mad2DspDie;

enum { MAD2_PRAM_FIRST = 0x2800, MAD2_PRAM_END = 0x3000,
       MAD2_PRAM_WORDS = MAD2_PRAM_END - MAD2_PRAM_FIRST };

typedef struct {
    Mad2DspDie die;
    uint16_t overlay_end;
    const uint16_t *program;
    uint32_t program_words;
    const uint16_t *drom;
    uint32_t drom_first, drom_words;
} Mad2DspImage;

typedef struct {
    uint16_t (*read)(void *, uint16_t port, uint16_t pc);
    void (*write)(void *, uint16_t port, uint16_t value, uint16_t pc);
    void *opaque;
} Mad2DspPorts;

/* Board endpoints connected to DSP RAM stores, including program aliases.
 * The optional borrowed bitmap has one bit per logical word. */
typedef struct {
    void (*write)(void *, uint16_t address, uint16_t previous, uint16_t value);
    void *opaque;
    const uint64_t *mask;
} Mad2DspStores;

typedef struct {
    C54 cpu;
    C54Bus bus;
    DspPll pll;
    DspTimerPort timer;
    Mad2Hpi hpi;
    Mad2Serial serial[2];
    Mad2DspImage image;
    Mad2DspPorts ports;
    Mad2DspStores stores;
    const uint64_t *port_deadline; /* borrowed during a timed grant */
    uint64_t hint_edges;
    uint16_t uncertain_lines;
    uint16_t open_word;
    uint16_t data[65536];
    uint16_t pram[MAD2_PRAM_WORDS];
} Mad2Dsp;

/* The chip borrows word-order images. Reset retains the uploaded DARAM. */
bool mad2_dsp_init(Mad2Dsp *chip, const Mad2DspImage *image);
void mad2_dsp_reset(Mad2Dsp *chip);
/* Reapply power to a configured chip, retaining only the image and wiring. */
void mad2_dsp_power_cycle(Mad2Dsp *chip);
void mad2_dsp_rebind(Mad2Dsp *chip);
bool mad2_dsp_hint(const Mad2Dsp *chip);
uint16_t *mad2_dsp_host_window(Mad2Dsp *chip);
/* MCU byte addresses. An asynchronous store takes priority over the
 * DSP. Stores already in the DSP clock domain share the same RAM. */
uint16_t mad2_dsp_host_read(const Mad2Dsp *chip, uint32_t address);
void mad2_dsp_host_write(Mad2Dsp *chip, uint32_t address, uint16_t value, bool async);
/* Stop at a change in DSP clocks per MCU clock, even inside an instruction. */
C54Stop mad2_dsp_run_until(Mad2Dsp *chip, uint64_t deadline);
void mad2_dsp_stall(Mad2Dsp *chip, uint64_t clocks);
void mad2_dsp_interrupt(Mad2Dsp *chip, uint16_t lines);

static inline unsigned mad2_dsp_pll_rate(const Mad2Dsp *chip)
{
    return dsp_pll_active(&chip->pll, chip->cpu.cycles)
        ? dsp_pll_quarters(chip->pll.mode) / 4 : 0;
}

/* A whole host grant can run without a bridge callback only while
 * the same stable poll or idle lasts strictly up to the next edge. */
static inline unsigned mad2_dsp_quiet_clocks(const Mad2Dsp *m, uint64_t host_clocks)
{
    const C54 *c = &m->cpu;
    if (c->nmi || ((c->ifr | m->uncertain_lines) & c->imr) ||
        m->hpi.stores || m->hpi.waits || m->port_deadline)
        return 0;
    if (c->idle ? c->remaining != 0 : !c54_in_stable_poll(c))
        return 0;
    unsigned rate = mad2_dsp_pll_rate(m);
    if (!rate || host_clocks > INT_MAX)
        return 0;
    uint64_t elapsed = rate * host_clocks;
    uint64_t edge = dsp_pll_next(&m->pll, c->cycles);
    uint64_t timer = dsp_timer_deadline(&m->timer, c->idle > 1);
    uint64_t until = edge < timer ? edge : timer;
    return elapsed <= INT_MAX && until > c->cycles && elapsed < until - c->cycles
        ? (unsigned)elapsed : 0;
}

/* IDLE has retired, and mad2_dsp_quiet_clocks excludes an interrupt,
 * a settling timer write and a clock transition. Keep the timer phase
 * and the same execution limit as a normal grant ending in IDLE. */
static inline void mad2_dsp_advance_idle(Mad2Dsp *m, unsigned clocks)
{
    mad2_dsp_stall(m, clocks);
    m->cpu.limit = m->cpu.cycles;
}

#endif
