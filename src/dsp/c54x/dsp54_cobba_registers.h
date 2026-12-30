/* DSP-facing COBBA register banks. Keep the saved field order. */
#ifndef DSP54_COBBA_REGISTERS_H
#define DSP54_COBBA_REGISTERS_H

#include "dsp/host/dsp54_cobba_inputs.h"
#include <stdbool.h>
#include <stdint.h>

/* P30..P3F parallel data path. */
typedef struct {
    int      init;
    int      on;                       /* resolved enable (COBBAPAR / COBBA) */
    uint16_t latch[16];                /* last write per datapath port 0x30..0x3F */
    unsigned nwr_port;
    uint16_t agc;                      /* nominal AGC code, independent of P0D */
    uint16_t status;                   /* port(38h) hardware busy/result bits (7..5) */
    uint16_t meas_a, meas_b;           /* port(3Ah)/port(3Bh) measurement readback */
    uint16_t iq;                       /* port(39h) RX sample value (0 = silence) */
    /* Pinned inputs override conversions, including the floor. */
    uint8_t  pin_agc, pin_status, pin_meas_a, pin_meas_b;
    /* After a real conversion, an off-channel probe holds the result. */
    uint8_t  meas_latched;
} Dsp54CobbaPar;

void cobba_parallel_latch_write(Dsp54CobbaPar *state, uint16_t port,
                                uint16_t value);

/* PA36 reports completion with the idle request bits clear. */
static inline uint16_t cobba_parallel_control_read(void)
{
    return 0x4000u;
}

/* Twelve-bit serial register bank selected on P2C. */
#define COBBA_NREG 16
typedef struct {
    int      init;
    uint16_t reg[COBBA_NREG];   /* 12-bit COBBA register file (analog measurements / control) */
    uint16_t identity_reg5;      /* firmware-selected identity bank, latched at init */
    uint16_t identity_reg6;
    uint16_t addr;              /* last addressed register (low nibble of port 0x2C) */
    int      rw;                /* last transfer direction (1 = read, 0 = write) */
    /* Explicit DSP54_COBBA_REG5/REG6 overrides pin their register. */
    uint8_t  pin_reg5, pin_reg6;
} Dsp54CobbaRegs;

uint16_t cobba_serial_read_value(const Dsp54CobbaRegs *state);
void cobba_serial_select(Dsp54CobbaRegs *state, uint16_t select,
                         uint16_t write_data);

void dsp54_cobba_bind_pins(Dsp54CobbaRegs *regs, const Dsp54CobbaInputs *inputs,
                           const uint8_t *board_msid, const uint8_t *serial);
void dsp54_cobba_registers_start(Dsp54CobbaRegs *regs, Dsp54CobbaPar *par,
                                 const Dsp54CobbaInputs *inputs, const uint8_t *board_msid);
void dsp54_cobba_present_floor(Dsp54CobbaPar *par, Dsp54CobbaRegs *regs);
void dsp54_cobba_measure(Dsp54CobbaPar *par, Dsp54CobbaRegs *regs,
                         bool tuned, uint32_t margin_db);
#endif
