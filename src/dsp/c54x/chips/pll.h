#ifndef DCT3_DSP_PLL_H
#define DCT3_DSP_PLL_H

#include <stdbool.h>
#include <stdint.h>

/* SPRU131G section 8.5.2. CLKMD contains the requested configuration.
 * The clock mux and the readable status need not change on the same edge. */
enum {
    DSP_PLL_STATUS = 1, DSP_PLL_SELECT = 2, DSP_PLL_POWER = 4,
    DSP_PLL_COUNT = 0x07f8, DSP_PLL_DIV = 0x0800
};

typedef struct {
    uint64_t lock_at, divider_at, status_off_at;
    uint16_t mode;
    bool divide_by_four;
} DspPll;

/* Rate in quarters of CLKIN, including the fractional PLL settings. */
static inline unsigned dsp_pll_quarters(uint16_t mode)
{
    unsigned m = mode >> 12;
    if (mode & DSP_PLL_DIV)
        return (m & 1) ? m : (m + 1) * 2;
    return m == 15 ? 4 : (m + 1) * 4;
}

static inline unsigned dsp_pll_settle(uint16_t mode, bool div4)
{
    /* Six input clocks plus 3.5 PLL clocks, rounded up in divider clocks. */
    unsigned q = dsp_pll_quarters(mode), divisor = q * (div4 ? 4 : 2);
    return (6 * q + 14 + divisor - 1) / divisor;
}

static inline unsigned dsp_pll_lock_clocks(uint16_t mode, bool div4)
{
    /* One count per 16 input clocks. */
    unsigned countdown = (mode & DSP_PLL_COUNT) >> (div4 ? 1 : 0);
    return countdown + dsp_pll_settle(mode, div4);
}

static inline bool dsp_pll_active(const DspPll *pll, uint64_t now)
{
    return (pll->mode & DSP_PLL_SELECT) ? now >= pll->lock_at : now < pll->divider_at;
}

static inline uint64_t dsp_pll_edge(const DspPll *pll)
{
    return (pll->mode & DSP_PLL_SELECT) ? pll->lock_at : pll->divider_at;
}

static inline uint64_t dsp_pll_next(const DspPll *pll, uint64_t now)
{
    uint64_t edge = dsp_pll_edge(pll);
    return edge > now ? edge : UINT64_MAX;
}

static inline uint16_t dsp_pll_read(const DspPll *pll, uint64_t now)
{
    uint16_t mode = pll->mode;
    if (!(mode & DSP_PLL_SELECT))
        return mode | (now < pll->status_off_at);
    mode &= ~DSP_PLL_COUNT;
    if (now >= pll->lock_at)
        return mode | DSP_PLL_STATUS;
    unsigned remaining = (unsigned)(pll->lock_at - now);
    unsigned settle = dsp_pll_settle(mode, pll->divide_by_four);
    unsigned step = pll->divide_by_four ? 4 : 8;
    if (remaining > settle)
        mode |= ((remaining - settle + step - 1) / step) << 3;
    return mode;
}

/* The die supplies the PLL-to-divider switching interval in DSP clocks.
 * Only a write in divider mode may change the multiplier or preset. */
static inline void dsp_pll_write(DspPll *pll, uint64_t now, uint16_t value,
                                 unsigned mux_delay, unsigned status_delay, bool next_div4)
{
    if (pll->mode & DSP_PLL_SELECT) {
        if (value & DSP_PLL_SELECT)
            return;
        pll->mode = dsp_pll_read(pll, now) & ~(DSP_PLL_STATUS | DSP_PLL_SELECT);
        if (now >= pll->lock_at) {
            pll->divider_at = now + mux_delay;
            pll->status_off_at = now + status_delay;
            pll->divide_by_four = next_div4;
        }
        pll->lock_at = 0;
    } else if (now >= pll->status_off_at && now >= pll->divider_at) {
        pll->mode = value & ~DSP_PLL_STATUS;
        pll->status_off_at = pll->divider_at = 0;
        if (value & DSP_PLL_SELECT)
            pll->lock_at = now + dsp_pll_lock_clocks(value, pll->divide_by_four);
    }
}

#endif
