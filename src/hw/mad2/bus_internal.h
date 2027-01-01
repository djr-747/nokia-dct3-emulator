#pragma once

/* Private access helpers for the MAD2 MMIO router in bus.c. */
static uint8_t gensio_consume(GensioState *port, uint64_t now)
{
    if (port->status & 4u) {
        port->status &= (uint8_t)~4u;
        if (port->status == GENSIO_DRAIN && port->period)
            port->deadline = now + port->period;
        else
            port->status = GENSIO_IDLE;
    }
    return port->data;
}

static uint32_t timer_read(uint16_t word, uint32_t addr, int size)
{
    if (size >= 2)
        return word;
    return (addr & 1u) ? (word & 0xffu) : (word >> 8);
}

/* CTSI ICR has independent FIQE/FIQD and IRQE/IRQD command pairs.
 * A pair of zeroes leaves that gate alone. In M6.matrix, 4A then
 * 48 still reads 4A and holds the match until 49. Keep the previous
 * direct write behaviour for the upper bits and conflicting pairs. */
static uint8_t interrupt_control(uint8_t latched, uint8_t command)
{
    if (!(command & 0x03u)) command |= latched & 0x03u;
    if (!(command & 0x0cu)) command |= latched & 0x0cu;
    return command;
}

static unsigned io_interval(const Dct3BusTiming *timing, const uint8_t *mem, uint32_t mask)
{
    return dct3_bus_matches(timing, mem, mask) ? timing->io8 : 0;
}

/* A halfword uses two successive byte reads. A carry between them
 * leaves the old high byte and the new low byte (M3.carry, M3.sleepedge).
 * Project the low byte without moving the scheduler or firing events. */
static uint32_t counter_read(const CtsiTimer0 *t, const ModelProfile *model,
                             uint64_t now, unsigned gap, uint32_t addr, int size)
{
    const bool sleep = (addr & ~1u) == MMIO_BASE + IO_SLEEP_CTR;
    uint16_t word = sleep ? mad2_sleep_value(model, now) : ctsi_t0_value(t, now);
    if (gap && size == 2 && !(addr & 1u)) {
        uint16_t second = sleep ? mad2_sleep_value(model, now + gap) : ctsi_t0_value(t, now + gap);
        word = (word & 0xff00u) | (second & 0xffu);
    }
    return timer_read(word, addr, size);
}

/* The original HLE backends keep their HPI words in the ARM RAM image.
 * Use the lower view as the backing store for both windows. C54x and
 * the event backend own their words and perform their own transfers. */
static uint16_t hpi_ram_word(DspMem mem, uint32_t addr)
{
    return (uint16_t)((mem.base[addr & mem.mask] << 8) |
                       mem.base[(addr + 1u) & mem.mask]);
}

static uint32_t hpi_ram_read(DspMem mem, uint32_t addr, int size)
{
    if (size != 4) return hpi_ram_word(mem, addr & ~1u);
    const uint32_t pair = addr & ~3u;
    return dsp_hpi_join_read32(addr, hpi_ram_word(mem, pair), hpi_ram_word(mem, pair + 2u));
}

static void hpi_ram_write(DspMem mem, uint32_t addr, int size, uint32_t value)
{
    DspHpiWrite data = dsp_hpi_decode_write(size, value);
    uint32_t word = addr & (size == 4 ? ~3u : ~1u);
    for (unsigned i = 0; i < data.count; ++i, word += 2) {
        mem.base[word & mem.mask] = data.words[i] >> 8;
        mem.base[(word + 1u) & mem.mask] = (uint8_t)data.words[i];
    }
}

static void publish_buzzer_control(const Dct3Machine *mach)
{
    if (mach->buzzer_control_sink)
        mach->buzzer_control_sink(mach->mad2.rtc_mono, mach->mad2.buzz_div,
                                  mach->mad2.buzz_on);
}

// --- dbgcon: emulator-only developer console (mad2.h DCT3_DBGCON_*) -----------
// Diagnostic patches print to the host console without changing machine state.
// Enabling one therefore leaves unpatched boot behavior unchanged.
static void dbgcon_flush(Mad2* m) {
    if (!m->dbgcon_len) return;
    printf("[dbgcon] %.*s\n", (int)m->dbgcon_len, m->dbgcon_buf);
    fflush(stdout);
    m->dbgcon_len = 0;
}
static void dbgcon_write(Mad2* m, uint32_t pc, uint32_t addr, int size, uint32_t value) {
    m->dbgcon_writes++;
    switch (addr) {
        case DCT3_DBGCON_CHAR:
            for (int i = size - 1; i >= 0; --i) {          // MSB-first = BE store order
                char c = (char)(value >> (8 * i));
                if (c == '\n') { dbgcon_flush(m); continue; }
                if (c == '\0') continue;
                m->dbgcon_buf[m->dbgcon_len++] = c;
                if (m->dbgcon_len >= sizeof(m->dbgcon_buf) - 1) dbgcon_flush(m);
            }
            break;
        case DCT3_DBGCON_HEX:
            dbgcon_flush(m);                               // keep line/value order coherent
            printf("[dbgcon] pc=%06X val=%0*X (%u)\n", pc & 0xFFFFFFu,
                   size * 2, value & (size >= 4 ? 0xFFFFFFFFu : size >= 2 ? 0xFFFFu : 0xFFu),
                   value & (size >= 4 ? 0xFFFFFFFFu : size >= 2 ? 0xFFFFu : 0xFFu));
            fflush(stdout);
            break;
        case DCT3_DBGCON_FLUSH:
            dbgcon_flush(m);
            break;
        default: break;                                    // reserved slots: swallow
    }
}

/* T5d controller-blocked local window (threaded-sync-audit-20261117):
 * these operations touch only MCU-owned state. Both controller fabrics
 * must stay disabled; pending/ACK/mask and enabling control writes join,
 * so the unmasking write admits all due edges before enabling
 * delivery. A completed horizon also publishes the backend's initial
 * bind before consulting its otherwise generation-stable classifier. */
static int controller_blocked_local_access(Dct3Machine *mach, const DspOps *d,
                                 void *ctx, const ModelProfile *model,
                          uint32_t addr, int write, uint32_t value, int blocked)
{
    uint32_t off = addr - MMIO_BASE;
    int local = write
        ? (off == model->lcd.io_data || off == model->lcd.io_cmd ||
           off == IO_T0_DIV || off == IO_T0_DEST || off == IO_T0_DEST + 1u ||
           (off == IO_INT_CTRL && (value & 0x0Au) == 0x0Au))
        : (off == IO_T0_DIV || off == IO_T0_VAL || off == IO_T0_VAL + 1u ||
           off == IO_T0_DEST || off == IO_T0_DEST + 1u || off == IO_INT_CTRL);
    if (!local || !blocked || mach->dsp_composition != DSP_COMPOSITION_C54X ||
        !d->crossing || !dsp_domain_threaded(mach) ||
        !dsp_domain_causal_horizon(mach))
        return 0;
    return !d->crossing(ctx, addr, write);
}
