/* Device deadlines are absolute MCU cycles. Only the next possible wake
 * is cached. Each device owns its actual time and disarms or rearms itself
 * during service. The same bindings answer a speculative CPU wait. */
#include "machine/peripheral_events.h"
#include "machine/machine.h"
#include "hw/mad2/mmio.h"

typedef struct {
    Mad2 *io;
    uint64_t now;                 /* Zero for a read-only deadline query. */
    PeripheralClock *pending;
} CyclePass;

static inline void on_cycle(CyclePass *pass, const uint64_t *at,
                            void (*deliver)(CyclePass *))
{
    if (*at && *at <= pass->now)
        deliver(pass);
    peripheral_schedule(pass->pending, *at);
}

static void timer0_edges(CyclePass *p)
{
    /* One pass consumes both compare and divider edges in time order.
     * A pulse inside STRH samples the old destination before the store
     * clears FIQ4 and posts the next sample. */
    CtsiTimer0 *t = &p->io->t0;
    if (ctsi_t0_deadline(t) <= p->now && ctsi_t0_service(t, p->now))
        mad2_raise_fiq(p->io, 4);
    if (t->dest_pending)
        ctsi_t0_commit_dest(t, p->now, &p->io->fiq_pending);
    peripheral_limit(p->pending, ctsi_t0_deadline(t));
}

static void finish_flash(CyclePass *p)
{
    flash_advance_to(&p->io->flash, p->io->mem, p->io->mem_mask, p->now);
}

static void finish_eeprom(CyclePass *p)
{
    ext_eeprom_advance(p->io);
}

static void advance_gensio(CyclePass *p)
{
    gensio_advance(&p->io->gensio, &p->io->ccont, &p->io->rtc, p->io->model->gensio.rx_ready,
                   p->now, p->io->ccont_serial);
}

static void battery_step(CyclePass *p)
{
    mad2_service_charger(p->io);
}

static void rtc_minute(CyclePass *p)
{
    /* INT5 and INT7 share the rollover. A masked source stays pending
     * until the firmware acknowledges it at CCONT register 0x0E. */
    uint64_t due = ccont_rtc_advance(&p->io->ccont, &p->io->rtc, p->now, &p->io->irq_pending);
    p->io->rtc_last_min += (uint32_t)due;
    p->io->rtc_min_edges += due;
}

static void rtc_second(CyclePass *p)
{
    p->io->ccont.int_lines |= CCONT_INT_SECOND;
    cc_int_update(&p->io->ccont, &p->io->irq_pending);
    p->io->rtc_sec_next = ccont_rtc_next_second(&p->io->rtc, p->now);
}

static void sleep_wrap(CyclePass *p)
{
    /* FIQL.5 first reads high alongside count 1 after rollover. */
    const uint64_t period = mad2_sleep_period(p->io->model);
    uint64_t due = 1u + (p->now - p->io->sleep_next) / period;
    p->io->sleep_next += due * period;
    mad2_raise_fiq(p->io, 5);
}

static void activity(CyclePass *p)
{
    /* A late interrupt coalesces missed ticks without moving their phase. */
    uint64_t due = 1u + (p->now - p->io->fiq8_next_cyc) / MAD2_ACTIVITY_PERIOD;
    p->io->fiq8_next_cyc += due * MAD2_ACTIVITY_PERIOD;
    p->io->fiq8_ctrl |= 2u;
    p->io->fiq8_ticks += due;
}

static void watchdog(CyclePass *p)
{
    if (!p->io->power_off && wdt_advance(&p->io->wdt, p->now))
        p->io->reset_request = MAD2_RESET_WATCHDOG;
}

static void mbus_timer(CyclePass *p)
{
    const uint64_t elapsed = p->now - p->io->fiq3_deadline_cyc;
    p->io->fiq3_deadline_cyc = p->now + MBUS_TIMER_RTC - elapsed % MBUS_TIMER_RTC;
    mad2_raise_fiq(p->io, 3);
}

static void mbus_shift(CyclePass *p)
{
    const bool hfu2 = p->io->model &&
        p->io->model->audio_connector == DCT3_AUDIO_CONNECTOR_MAD2WD1_SYSTEM;
#ifdef DCT3_NME3
    const bool shifted = p->io->mbus.tx_pending != 0;
#endif
    bool received = mbus_tick(&p->io->mbus, p->now, &p->io->fiq_pending, hfu2);
#ifdef DCT3_NME3
    if (model_has_rte2hj(p->io->model)) {
        received = rte2hj_tick(&p->io->mbus, p->now, &p->io->fiq_pending, shifted);
        const Rte2hjState *hs = &p->io->mbus.handset;
        if (hs->display_len) {
            uint32_t base = p->io->model->mem.flash_base;
            uint32_t size = p->io->model->mem.flash_size;
            bool mapped = p->io->mem && size && base <= p->io->mem_mask &&
                          size - 1 <= p->io->mem_mask - base;
            display_rte2hj(&p->io->display, hs->in + 6, hs->display_len,
                           mapped ? p->io->mem + base : NULL, size, base);
        }
    }
#endif
    if (received && p->io->fiq3_deadline_cyc) {
        p->io->fiq3_deadline_cyc = p->now + MBUS_TIMER_RTC;
        peripheral_schedule(p->pending, p->io->fiq3_deadline_cyc);
    }
}

#ifdef DCT3_NME3
static void insert_handset_card(CyclePass *p)
{
    rte2hj_card_present(&p->io->mbus, p->now, true);
}
#endif

/* Registration order is also the order of delivery on a tie. Consecutive
 * serial transactions can change deadlines before the next CPU boundary.
 * Use live slots, never a queued copy of the device state. */
static inline void serial_edges(CyclePass *p)
{
    on_cycle(p, &p->io->flash.deadline, finish_flash);
    on_cycle(p, &p->io->i2c.program.deadline, finish_eeprom);
    on_cycle(p, &p->io->gensio.deadline, advance_gensio);
#ifdef DCT3_NME3
    if (model_has_rte2hj(p->io->model))
        on_cycle(p, &p->io->mbus.handset.reader.insert_cyc, insert_handset_card);
#endif
}

static inline void timer_edges(CyclePass *p)
{
    on_cycle(p, &p->io->rtc.min_next, rtc_minute);
    on_cycle(p, &p->io->sleep_next, sleep_wrap);
    on_cycle(p, &p->io->fiq8_next_cyc, activity);
    on_cycle(p, &p->io->wdt.deadline_cyc, watchdog);
    on_cycle(p, &p->io->fiq3_deadline_cyc, mbus_timer);
    on_cycle(p, &p->io->mbus.deadline_cyc, mbus_shift);
    on_cycle(p, &p->io->rtc_sec_next, rtc_second);
}

uint64_t machine_peripheral_deadline(Dct3Machine *mach)
{
    if (mach->mad2.t0.dest_pending || mach->mad2.fiq_enable_steps)
        return mach->mad2.rtc_mono;
    PeripheralClock wake = { .next = ctsi_t0_deadline(&mach->mad2.t0) };
    CyclePass pass = { .io = &mach->mad2, .pending = &wake };
    on_cycle(&pass, &pass.io->battery_deadline, battery_step);
    serial_edges(&pass);
    timer_edges(&pass);
    return wake.next;
}

void machine_service_peripherals(Dct3Machine *mach, bool wwt_due, bool charger_edge)
{
    /* Start a fresh minimum before any callback. A handler can arm a
     * different device, even one whose turn has already passed. */
    CyclePass pass = { .io = &mach->mad2, .now = mach->mad2.rtc_mono,
                       .pending = &mach->mad2.peripherals };
    pass.pending->next = UINT64_MAX;
    timer0_edges(&pass);
    serial_edges(&pass);
    if (wwt_due || sim_transport_deadline(&pass.io->sim, pass.now) <= pass.now)
        sim_advance_to(pass.io, pass.now);
    peripheral_limit(pass.pending, sim_transport_deadline(&pass.io->sim, 0));
    if (charger_edge)
        battery_step(&pass);
    else
        on_cycle(&pass, &pass.io->battery_deadline, battery_step);
    timer_edges(&pass);

    if (pass.io->power_off && pass.io->power_off_armed)
        pass.io->power_off_commit = 1;
}
