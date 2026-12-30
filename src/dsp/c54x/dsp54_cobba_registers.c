/* Serial and parallel registers latch energy on tuning, before sync. */
#include "dsp54_cobba_registers.h"
#include "services/cobba_serial.h"
#include <stddef.h>

enum { AGC_NOMINAL = 0x0160u, MEAS_READY = 0x0040u };

void dsp54_cobba_bind_pins(Dsp54CobbaRegs *regs, const Dsp54CobbaInputs *inputs,
                           const uint8_t *board_msid, const uint8_t *serial)
{
    const Dsp54CobbaInput pin5 = inputs->serial[5], pin6 = inputs->serial[6];
    regs->pin_reg5 = pin5.present;
    regs->pin_reg6 = pin6.present;
    regs->reg[5] = pin5.present ? pin5.value : COBBA_REG5_DEFAULT;
    regs->reg[6] = pin6.present ? pin6.value : COBBA_REG6_DEFAULT;
    /* A saved board supplies both pins together. An explicit host override
     * of either pin keeps the host configuration in control of the pair. */
    if (serial && !pin5.present && !pin6.present) {
        cobba_serial_regs(serial, &regs->reg[5], &regs->reg[6]);
        regs->pin_reg5 = regs->pin_reg6 = 1;
    }
    /* ROM4's identity reader sets reg0 bit 2, reads regs 5/6, then clears the
     * bit.  Capture those words once after overrides so later normal-register
     * writes (including the observed runtime reg6=2) cannot alter the identity
     * bank exposed during that firmware-selected window. */
    regs->identity_reg5 = regs->reg[5] & 0x0FFFu;
    regs->identity_reg6 = regs->reg[6] & 0x0FFFu;
    if (board_msid && !regs->pin_reg5 && !regs->pin_reg6) {
        uint8_t fallback[4];
        if (cobba_serial_resolve_msid(board_msid, fallback))
            cobba_serial_regs(fallback, &regs->identity_reg5, &regs->identity_reg6);
    }
}

static void serial_start(Dsp54CobbaRegs *regs, const Dsp54CobbaInputs *inputs,
                         const uint8_t *board_msid)
{
    _Static_assert(COBBA_NREG == sizeof inputs->serial / sizeof inputs->serial[0],
                   "serial input count");
    regs->init = 1;
    regs->reg[0x0D] = 0x000C;
    for (unsigned i = 0; i < COBBA_NREG; ++i) {
        if (i != 5 && i != 6 && inputs->serial[i].present)
            __atomic_store_n(&regs->reg[i], inputs->serial[i].value, __ATOMIC_RELAXED);
    }
    dsp54_cobba_bind_pins(regs, inputs, board_msid, NULL);
}

static void parallel_start(Dsp54CobbaPar *par, const Dsp54CobbaInputs *inputs)
{
    par->init = 1;
    par->on = inputs->parallel;
    /* P38 adds the path bit from the DSP latch on read. */
    par->agc = inputs->agc.present ? inputs->agc.value & 0x3FFFu : AGC_NOMINAL;
    par->status = inputs->status.present ? inputs->status.value & 0x00E0u : MEAS_READY;
    par->pin_agc = inputs->agc.present;
    par->pin_status = inputs->status.present;
    par->pin_meas_a = inputs->meas_a.present;
    par->pin_meas_b = inputs->meas_b.present;
    if (inputs->meas_a.present)
        par->meas_a = inputs->meas_a.value & 0x0FFFu;
    if (inputs->meas_b.present)
        par->meas_b = inputs->meas_b.value & 0x0FFFu;
    if (inputs->iq.present)
        par->iq = inputs->iq.value;
}

void dsp54_cobba_registers_start(Dsp54CobbaRegs *regs, Dsp54CobbaPar *par,
                                 const Dsp54CobbaInputs *inputs, const uint8_t *board_msid)
{
    if (!regs->init)
        serial_start(regs, inputs, board_msid);
    if (!par->init)
        parallel_start(par, inputs);
}

/* P2C writes commit the previous P2D payload. A read returns the
 * selected twelve bits with busy clear. */
uint16_t cobba_serial_read_value(const Dsp54CobbaRegs *state)
{
    unsigned reg = state->addr & (COBBA_NREG - 1u);
    uint16_t value;
    if ((state->reg[0] & 0x0004u) && reg == 5u)
        value = state->identity_reg5;
    else if ((state->reg[0] & 0x0004u) && reg == 6u)
        value = state->identity_reg6;
    else
        value = (uint16_t)(state->reg[reg] & 0x0FFFu);
    return value;
}

void cobba_parallel_latch_write(Dsp54CobbaPar *state, uint16_t port,
                                uint16_t value)
{
    if (port >= 0x30u && port <= 0x3fu) {
        state->latch[port - 0x30u] = value;
        ++state->nwr_port;
    }
}

void cobba_serial_select(Dsp54CobbaRegs *state, uint16_t select,
                         uint16_t write_data)
{
    state->addr = (uint16_t)(select & 0x0Fu);
    state->rw = (select & 0x10u) ? 1 : 0;
    if (!state->rw)
        __atomic_store_n(&state->reg[state->addr], write_data, __ATOMIC_RELAXED);
    /* Complete ordinary reads; polling the status latch cannot create a
     * fresh transaction after firmware clears its completion bits. */
    else if (state->addr != 0x0Du)
        state->reg[0x0D] = (uint16_t)((state->reg[0x0D] & ~0x0003u) | 0x000Cu);
}

void dsp54_cobba_present_floor(Dsp54CobbaPar *par, Dsp54CobbaRegs *regs)
{
    if (!par->pin_meas_a)
        par->meas_a = 0u;
    if (!par->pin_meas_b)
        par->meas_b = 0u;
    if (!par->pin_agc)
        par->agc = AGC_NOMINAL;
    if (!par->pin_status)
        par->status = MEAS_READY;
    if (!regs->pin_reg5)
        regs->reg[5] = COBBA_REG5_DEFAULT;
    if (!regs->pin_reg6)
        regs->reg[6] = COBBA_REG6_DEFAULT;
}

static uint16_t meas12_saturate(uint64_t code)
{
    return (uint16_t)(code > 0x0FFFu ? 0x0FFFu : code);
}

void dsp54_cobba_measure(Dsp54CobbaPar *par, Dsp54CobbaRegs *regs,
                         bool tuned, uint32_t margin_db)
{
    /* A query about another channel preserves a latched result.
     * Tuning to a vacant channel replaces the old strength immediately. */
    if (!tuned && par->meas_latched) {
        if (!par->pin_agc)
            par->agc = AGC_NOMINAL;
        return;
    }
    if (!tuned || !margin_db) {
        dsp54_cobba_present_floor(par, regs);
        return;
    }

    /* Model eight counts per dB and one trim count per 16 dB. */
    uint16_t code = meas12_saturate(COBBA_REG5_DEFAULT + 8ull * margin_db);
    if (!par->pin_meas_a)
        par->meas_a = code;
    if (!par->pin_meas_b)
        par->meas_b = code;
    if (!par->pin_status)
        par->status |= MEAS_READY;
    if (!regs->pin_reg5)
        regs->reg[5] = code;
    if (!regs->pin_reg6)
        regs->reg[6] = meas12_saturate(COBBA_REG6_DEFAULT + (margin_db >> 4));
    par->meas_latched = 1;
}
