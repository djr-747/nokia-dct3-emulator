/* MAD2 MMIO window + clock rates (refactor Phase 10: src/hw/mad2/mmio.h).
 *
 * The 0x20000 I/O page offsets shared by the bus dispatcher, the machine step
 * driver, and the GENSIO peripherals, plus the derived-timer counter formulas
 * (evaluated on READ so the per-instruction hot path carries only cached-target
 * compares). Absorbed from mad2_internal.h on its retire (10.13); this is the
 * "hw/mad2 bus/MMIO public header" the layering policy names. */
#ifndef HW_MAD2_MMIO_H
#define HW_MAD2_MMIO_H

#include <stdint.h>

#include "hw/mad2/mad2.h"

/* Clock rates for the derived timer counters: Timer0/Timer1 tick at
 * 33055/(div+1) Hz, the MAD ARM core at ~13 MHz. */
#define DCT3_ARM_HZ   13000000ULL
#define DCT3_T0_HZ    33055ULL

/* Lazily-computed timer counters (derived from the monotonic cycle clock).
 * Exact formulas the tick used to evaluate per step (byte-identical: rtc_mono
 * is constant within an instruction). */
static inline uint16_t mad2_t1_value(const Mad2 *m) {
    return (uint16_t)((m->rtc_mono * (uint64_t)m->t1_hz) / DCT3_ARM_HZ);
}
static inline uint16_t mad2_t0_value(const Mad2 *m) {
    uint64_t clocks = m->rtc_mono * DCT3_T0_HZ;
    uint64_t count;
    /* Stock firmware uses both the reset divider and the 8-bit maximum.
     * Constant divisors avoid a hardware divide on every scheduler tick. */
    if (m->t0_div == UINT8_MAX)
        count = clocks / (DCT3_ARM_HZ * 256u);
    else if (m->t0_div == 0)
        count = clocks / DCT3_ARM_HZ;
    else
        count = clocks / (DCT3_ARM_HZ * ((uint64_t)m->t0_div + 1u));
    return (uint16_t)(count + m->t0_offset);
}

/* MAD2 I/O window (the 0x20000 MMIO page) + register offsets within it. The
 * DSP shared-RAM mailbox addresses are per-model and live in m->fw. */
#define MMIO_BASE 0x00020000u
#define MMIO_END  0x00020100u

/* CTSI interrupt controller + Timer0 (offsets within the 0x20000 window). */
#define IO_CTSI_WDT  0x03   /* CTSI watchdog shadow (kick value; 0x00 = power-off) */
#define IO_SLEEP_CTR 0x04   /* 16-bit sleep/Timer1 counter (0x04/0x05) */
#define IO_PUP_FIQ8  0x16   /* FIQ8 + Timer1 enable: bit0 EN, bit1 ACT, bit2 MSK */
#define IO_FIQ_ACT   0x08
#define IO_IRQ_ACT   0x09
#define IO_FIQ_MASK  0x0A
#define IO_IRQ_MASK  0x0B
#define IO_INT_CTRL  0x0C
#define IO_ACCESSORY 0x0E
#define IO_T0_DIV    0x0F
#define IO_T0_VAL    0x10   /* 16-bit Timer0 value (0x10/0x11) */
#define IO_T0_DEST   0x12   /* 16-bit Timer0 destination (0x12/0x13) */

/* Dedicated MCU output latch on early MAD2 boards. */
#define IO_PUP_GENOUT 0x22

#define IO_PUP_PCMIO 0x31
#define PUP_PCMIO_MASK 0x02u

/* On the NPE-3/NHM-3, the MCU drives the former RxPwr line as PD2. */
static inline bool mad2wd1_pd2_high(const uint8_t *mem, unsigned mask)
{
    return mem && (mem[(MMIO_BASE + 0x33u) & mask] & 1u);
}

/* GENSIO-attached register offsets within the I/O window. */
#define IO_GENSIO_CCONT_W   0x2C   /* CCONT: write reg# then value */
#define IO_LCD_DATA         0x2E   /* PCD8544 data byte */
#define IO_LCD_CMD          0x6E   /* PCD8544 command byte (set-X 0x80|x, set-Y 0x40|y,
                                    * function-set/temp/bias/Vop) over GENSIO */
#define IO_GENSIO_START     0x2D   /* write 0x25 to begin a transaction */
#define IO_GENSIO_CCONT_R   0x6C   /* CCONT readback */
#define IO_GENSIO_STATUS    0x6D   /* bit0 wr-ready, bit1 txn-ready, bit2 rd-ready */

#endif /* HW_MAD2_MMIO_H */
