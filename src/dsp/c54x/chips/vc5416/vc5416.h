#ifndef DCT3_VC5416_H
#define DCT3_VC5416_H

#include <stdbool.h>
#include <stddef.h>
#include "lib/c54/c54.h"
#include "../pll.h"

/* TMS320VC5416. Wiring belongs to the board that installs these endpoints. */
typedef struct {
    void *context;
    uint16_t (*read)(void *, uint16_t, uint16_t);
    void (*write)(void *, uint16_t, uint16_t, uint16_t);
    void (*register_write)(void *, uint16_t, uint16_t, uint16_t);
    uint16_t (*read_pcr)(void *, unsigned port, uint16_t value);
} Vc5416Pins;

enum {
    VC5416_DRR10 = 0x21, VC5416_DXR10 = 0x23,
    VC5416_DRR12 = 0x31, VC5416_DXR12 = 0x33,
    VC5416_SPSA2 = 0x34, VC5416_SPSD2 = 0x35,
    VC5416_SPSA0 = 0x38, VC5416_SPSD0 = 0x39,
    VC5416_DRR11 = 0x41, VC5416_DXR11 = 0x43,
    VC5416_SPSA1 = 0x48, VC5416_SPSD1 = 0x49,
    VC5416_DMPREC = 0x54, VC5416_DMSA = 0x55,
    VC5416_DMSDI = 0x56, VC5416_DMSDN = 0x57,
    VC5416_CLKMD = 0x58
};

enum {
    VC5416_SPCR1 = 0, VC5416_SPCR2 = 1, VC5416_PCR = 14,
    VC5416_RELEASE = 1, VC5416_READY = 2, VC5416_RFULL = 4
};

typedef struct {
    uint64_t deadline;
    uint16_t regs[64], word, frame_count[2];
    bool reading, failed;
} Vc5416Dma;

typedef struct {
    C54 cpu;
    DspPll pll;
    Vc5416Dma dma;
    C54Bus bus;
    Vc5416Pins pins;
    uint16_t mcbsp[3][32];
    struct { uint16_t word, rint; bool full; } rbr[3];
    const uint16_t *rom;            /* optional 0xc000..0xffff program image */
    uint16_t data[65536];           /* MMRs, scratch and eight DARAM banks */
    uint16_t saram[65536];          /* eight SARAM banks */
} Vc5416;

void vc5416_init(Vc5416 *chip, const uint16_t *rom, Vc5416Pins pins);
/* Load an 8-bit serial boot table into a fresh chip. If present, the
 * caller-owned page-zero image is 0x4000 words and outlives the chip. */
bool vc5416_boot_serial(Vc5416 *chip, Vc5416Pins pins, uint16_t *rom,
                        const uint8_t *image, size_t length);
void vc5416_reset(Vc5416 *chip);
void vc5416_rebind(Vc5416 *chip);
void vc5416_set_mode(Vc5416 *chip, uint16_t pmst);
C54Stop vc5416_run_until(Vc5416 *chip, uint64_t deadline);

static inline unsigned vc5416_rate_quarters(const Vc5416 *chip)
{
    if (dsp_pll_active(&chip->pll, chip->cpu.cycles))
        return dsp_pll_quarters(chip->pll.mode);
    return chip->pll.divide_by_four ? 1 : 2;
}

/* DMA and the boot loader target the same stores used by execution. */
bool vc5416_program_store(Vc5416 *chip, uint32_t address, uint16_t word);
uint16_t vc5416_data_read(Vc5416 *chip, uint16_t address);
bool vc5416_data_store(Vc5416 *chip, uint16_t address, uint16_t word);

/* The scheduler supplies the DSP clock and the board supplies serial edges. */
void vc5416_dma_service(Vc5416 *chip);
bool vc5416_mcbsp0_clock(Vc5416 *chip, int16_t input, int16_t *output);
/* Clock a complete serial word. A nonzero RINT line is asserted when
 * that word reaches DRR. Return false on receiver reset or overrun. */
bool vc5416_receive_irq(Vc5416 *chip, unsigned port, uint16_t word, uint16_t rint);
static inline bool vc5416_receive(Vc5416 *chip, unsigned port, uint16_t word)
{
    return vc5416_receive_irq(chip, port, word, 0);
}
void vc5416_transmitted(Vc5416 *chip, unsigned port);

static inline bool vc5416_rx_enabled(const Vc5416 *chip, unsigned port)
{
    return port < 3 && (chip->mcbsp[port][VC5416_SPCR1] & VC5416_RELEASE);
}

static inline bool vc5416_tx_enabled(const Vc5416 *chip, unsigned port)
{
    return port < 3 && (chip->mcbsp[port][VC5416_SPCR2] & VC5416_RELEASE);
}

#endif
