/* MAD2 clock and peripheral registers. */
#ifndef HW_MAD2_MMIO_H
#define HW_MAD2_MMIO_H

#include <stdint.h>
#include "hw/mad2/mad2.h"
#include "hw/mad2/clocks.h"

static inline uint16_t mad2_sleep_top(const ModelProfile *model) {
    return model && model->asic.sleep_top ? model->asic.sleep_top : MAD2_SLEEP_RESET_TOP;
}

static inline uint64_t mad2_sleep_period(const ModelProfile *model) {
    return (mad2_sleep_top(model) + 1u) * MAD2_SLEEP_STEP;
}

static inline uint16_t mad2_sleep_value(const ModelProfile *model, uint64_t now) {
    return (uint16_t)((now / MAD2_SLEEP_STEP) % (mad2_sleep_top(model) + 1u));
}

static inline uint64_t mad2_sleep_events(const ModelProfile *model, uint64_t now) {
    return now < MAD2_SLEEP_STEP ? 0 : (now - MAD2_SLEEP_STEP) / mad2_sleep_period(model);
}

static inline uint64_t ctsi_t0_deadline(const CtsiTimer0 *t) {
    return t->sample < t->reload ? t->sample : t->reload;
}

void ctsi_t0_init(CtsiTimer0 *t);
uint16_t ctsi_t0_value(const CtsiTimer0 *t, uint64_t now);
uint8_t ctsi_t0_countdown(const CtsiTimer0 *t, uint64_t now);
void ctsi_t0_write_div(CtsiTimer0 *t, uint64_t now, uint8_t value);
void ctsi_t0_rearm(CtsiTimer0 *t, uint64_t now, bool cleared);
bool ctsi_t0_service(CtsiTimer0 *t, uint64_t now);
void ctsi_t0_commit_dest(CtsiTimer0 *t, uint64_t now, uint8_t *fiq);

/* MAD2 I/O window (the 0x20000 MMIO page) + register offsets within it. The
 * DSP shared-RAM mailbox addresses are per-model and live in m->fw. */
#define MMIO_BASE 0x00020000u
#define MMIO_END  0x00020100u

/* CTSI interrupt controller + Timer0 (offsets within the 0x20000 window). */
#define IO_CTSI_WDT  0x03   /* MAD watchdog seconds, 0xff disables */
#define IO_SLEEP_CTR 0x04   /* 15-bit sleep counter (0x04/0x05) */
#define IO_PUP_FIQ8  0x16   /* Activity timer: bit0 EN, bit1 ACT, bit2 MSK */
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
