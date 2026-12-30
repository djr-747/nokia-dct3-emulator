/* Exercise SIR via the resident event loader, MCU request ring and HPI. */
#include "dsp/host/dsp_fbus.h"
#include "dsp/host/dsp_irda.h"
#include "gsm/radio/clocks.h"

static void event_irda_post(Dct3Machine *mach, const uint16_t *words, unsigned count)
{
    const uint32_t hpi = DSP_HPI_HOST_BASE;
    unsigned tail = mad2_read(mach, 0, hpi + 2u * BOOT_MDI_SEND_TAIL, 2, 0);
    for (unsigned i = 0; i < count; i++) {
        mad2_write(mach, 0, hpi + 2u * tail, 2, words[i]);
        tail = (tail + 1u) % BOOT_MDI_SEND_TAIL;
    }
    mad2_write(mach, 0, hpi + 2u * BOOT_MDI_SEND_TAIL, 2, tail);
    mad2_write(mach, 0, 0x20008u, 1, 2);
}

static void test_event_irda(Dct3Machine *mach, const DspOps *ops, void *ctx,
                            DspHostServices *svc)
{
    DspIrda wire;
    DspFbus cable = {0};
    irda_init(&wire);
    atomic_store(&cable.rx_enabled, true);
    CHECK(ops->irda_attach(ctx, &wire));
    CHECK(!atomic_load(&wire.baud) && !ops->snapshot_size(ctx));
    /* The event backend implements the external service cable on ROM6. */
    const bool wired = mach->dsp_image.protocol == DSP54_RF_PROTOCOL_ROM6;
    CHECK(ops->fbus_attach(ctx, &cable) == wired);
    const uint16_t discovery[] = {mdi_frame_word(0x4c, 4), 0x0332, 0x00ff};
    event_irda_post(mach, discovery, 3);
    advance_boot_event(mach, ops, ctx, svc);
    if (mach->mad2.model->asic.irda_vr1_sw) {
        CHECK(!atomic_load(&wire.baud) && !atomic_load(&cable.rx_enabled));
        machine_write_ccont_serial(mach, 0x04 << 3);
        CHECK(!atomic_load(&wire.baud));
        machine_write_ccont_serial(mach, 0x24);
        CHECK(atomic_load(&wire.baud) == 9600);
        const uint8_t bof = 0xc0;
        CHECK(irda_input(&wire, 0, &bof, 1));
        machine_write_ccont_serial(mach, 0x04 << 3);
        machine_write_ccont_serial(mach, 0x20);
        CHECK(!atomic_load(&wire.baud) && !irda_input(&wire, 0, &bof, 1));
        CHECK(irda_next(&wire.rx) == UINT64_MAX);
        machine_write_ccont_serial(mach, 0x04 << 3);
        machine_write_ccont_serial(mach, 0x24);
    }
    CHECK(atomic_load(&wire.baud) == 9600);
    CHECK(atomic_load(&cable.rx_enabled) == !wired);
    CHECK(ops->irda_attach(ctx, NULL));
    CHECK(!atomic_load(&wire.baud));
    CHECK(ops->irda_attach(ctx, &wire) && atomic_load(&wire.baud) == 9600);

    /* A partial record stays in the MDI ring. The 6100 MCU supplies every
     * octet, including the framing. Neither path sends the spare AA. */
    const bool raw = mach->mad2.model->dsp_irda_mcu_framing;
    const uint16_t send[] = {mdi_frame_word(0x4e, 7), raw ? 0xc0c0 : 2, 0x4610, 0xc0c1, 0x7daa};
    event_irda_post(mach, send, 4);
    advance_boot_event(mach, ops, ctx, svc);
    CHECK(irda_next(&wire.tx) == UINT64_MAX && !mach->dsp_event_halted);
    event_irda_post(mach, send + 4, 1);
    advance_boot_event(mach, ops, ctx, svc);
    const uint8_t octets[] = {
        0xff, 0xc0, 0x46, 0x10, 0x7d, 0xe0, 0x7d, 0xe1, 0x7d, 0x5d, 0xe6, 0x87, 0xc1,
    };
    const uint8_t literal[] = {0xc0, 0xc0, 0x46, 0x10, 0xc0, 0xc1, 0x7d};
    const unsigned slow = irda_char_clocks(GSM_MCU_HZ, 9600);
    uint64_t when = mach->mad2.rtc_mono;
    for (unsigned i = 0; i < (raw ? sizeof literal : sizeof octets); i++) {
        when += slow;
        CHECK(irda_pop(&wire.tx, when - 1u) == -1);
        CHECK(irda_pop(&wire.tx, when) == (raw ? literal[i] : octets[i]));
    }
    CHECK(irda_next(&wire.tx) == UINT64_MAX && !atomic_load(&cable.tx_in));

    const uint16_t fast[] = {mdi_frame_word(0x4c, 4), raw ? 0x0722 : 0x0322, 0x00ff};
    event_irda_post(mach, fast, 3);
    advance_boot_event(mach, ops, ctx, svc);
    CHECK(atomic_load(&wire.baud) == 9600 && ops->next_wake(ctx, svc) == when);
    advance_boot_event(mach, ops, ctx, svc);
    CHECK(atomic_load(&wire.baud) == 115200);
    const unsigned period = irda_char_clocks(GSM_MCU_HZ, 115200);

    /* Bad CRC, dangling escape, overflow and early BOF must all recover
     * at the next good frame. The last stop bit precedes delivery. */
    const uint8_t bad[] = {0xc0, 0x47, 0x11, 0x20, 0x05, 0xc1, 0xc0, 0x7d, 0xc1, 0xc0};
    const uint8_t overflow[200] = {0};
    if (raw) {
        CHECK(irda_input(&wire, when, literal, 2));
        CHECK(irda_input(&wire, when + 3u * period, literal + 2, sizeof literal - 2));
    } else {
        CHECK(irda_input(&wire, when, bad, sizeof bad));
        CHECK(irda_input(&wire, when, overflow, sizeof overflow));
        CHECK(irda_input(&wire, when, octets, sizeof octets));
    }
    const uint32_t hpi = DSP_HPI_HOST_BASE, tail = hpi + 2u * BOOT_MDI_RECV_TAIL;
    const unsigned start = mad2_read(mach, 0, tail, 2, 0);
    CHECK(ops->next_wake(ctx, svc) == when + period);
    when += (raw ? sizeof literal + 1u : sizeof bad + sizeof overflow + sizeof octets) * period;
    mach->mad2.rtc_mono = when - 1u;
    ops->advance_to(ctx, svc, when - 1u);
    CHECK(mad2_read(mach, 0, tail, 2, 0) == start);
    CHECK(ops->next_wake(ctx, svc) == when);
    advance_boot_event(mach, ops, ctx, svc);
    if (raw) {
        CHECK(mad2_read(mach, 0, tail, 2, 0) == start);
        CHECK(ops->next_wake(ctx, svc) > when);
        CHECK(ops->next_wake(ctx, svc) <= when + GSM_MCU_CYCLES_PER_FRAME);
        advance_boot_event(mach, ops, ctx, svc);
    }
    const unsigned skip = raw ? 1u : 0u;
    CHECK(mad2_read(mach, 0, tail, 2, 0) == start + 4u + skip);
    CHECK(mad2_read(mach, 0, hpi + 2u * start, 2, 0) == mdi_frame_word(0x9b, raw ? 7 : 5));
    if (raw)
        CHECK(mad2_read(mach, 0, hpi + 2u * (start + 1u), 2, 0) == 0xc0c0);
    CHECK(mad2_read(mach, 0, hpi + 2u * (start + skip + 1u), 2, 0) == 0x4610);
    CHECK(mad2_read(mach, 0, hpi + 2u * (start + skip + 2u), 2, 0) == 0xc0c1);
    CHECK(mad2_read(mach, 0, hpi + 2u * (start + skip + 3u), 2, 0) == 0x7d00);

    if (raw) {
        /* A single octet without an end delimiter reaches the MCU after
         * three quiet frames, even if the host never writes another byte. */
        const uint64_t now = mach->mad2.rtc_mono;
        const unsigned next = mad2_read(mach, 0, tail, 2, 0);
        CHECK(irda_input(&wire, now, literal, 1));
        advance_boot_event(mach, ops, ctx, svc);
        const uint64_t report = ops->next_wake(ctx, svc);
        CHECK(report > now + period + 3u * GSM_MCU_CYCLES_PER_FRAME);
        CHECK(report <= now + period + 4u * GSM_MCU_CYCLES_PER_FRAME);
        CHECK(mad2_read(mach, 0, tail, 2, 0) == next);
        advance_boot_event(mach, ops, ctx, svc);
        CHECK(mad2_read(mach, 0, hpi + 2u * next, 2, 0) == mdi_frame_word(0x9b, 1));
        CHECK(mad2_read(mach, 0, hpi + 2u * (next + 1u), 2, 0) == 0xc000);
    }

    const uint16_t stop[] = {mdi_frame_word(0x4c, 4), 0, 0x010a, mdi_frame_word(0x4c, 4), 0, 4};
    CHECK(irda_input(&wire, when + GSM_MCU_HZ, octets, sizeof octets));
    event_irda_post(mach, stop, 6);
    for (unsigned i = 0; i < 30 && ops->next_wake(ctx, svc) != UINT64_MAX; i++)
        advance_boot_event(mach, ops, ctx, svc);
    CHECK(!mach->dsp_event_halted && !atomic_load(&wire.baud));
    CHECK(irda_next(&wire.rx) == UINT64_MAX && atomic_load(&cable.rx_enabled));
    CHECK(!irda_input(&wire, when, octets, sizeof octets));
    CHECK(ops->fbus_attach(ctx, NULL) == wired);
    CHECK(ops->irda_attach(ctx, NULL));
    CHECK(ops->snapshot_size(ctx) > 0);

    /* IR activation with no observer still completes. A subsequently
     * attached peer sees the latched configuration after restore. */
    event_irda_post(mach, discovery, 3);
    advance_boot_event(mach, ops, ctx, svc);
    const size_t size = ops->snapshot_size(ctx);
    void *saved = malloc(size);
    CHECK(size && saved && !ops->snapshot_save(ctx, saved, size));
    ops->reset(ctx, svc);
    CHECK(!ops->snapshot_load(ctx, saved, size, svc));
    free(saved);
    CHECK(ops->irda_attach(ctx, &wire) && atomic_load(&wire.baud) == 9600);
    ops->reset(ctx, svc);
    CHECK(!atomic_load(&wire.baud) && ops->irda_attach(ctx, NULL));
}
