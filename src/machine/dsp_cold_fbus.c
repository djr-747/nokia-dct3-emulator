/* Event-driven AccIF. The ARM firmware handles PhoNet, AT commands,
 * sequences, retries and replies. The wire clocks are shared by the two routes. */
#include "machine/dsp_boot_mdi_internal.h"

#if DCT3_HAS_C54X
#include "machine/dsp_cold_internal.h"
#include "dsp/host/dsp_fbus.h"
#include "dsp/host/dsp_irda.h"
#include "dsp/mdi/mdi.h"
#include "gsm/radio/clocks.h"

static uint32_t word_ticks(void)
{
    return mu4_fbus_word_clocks(FBUS_BAUD, GSM_MCU_HZ);
}

bool dsp_cold_fbus_attach(void *context, DspFbus *bus)
{
    ColdBoot *boot = context;
    if (!boot)
        return false;
    if (bus && bus->rs232) {
        if (boot->version != 4 || !boot->owner || !boot->owner->mad2.model ||
            !boot->owner->mad2.model->asic.has_rs232)
            return false;
    } else if (boot->version != 6 && (bus || !boot->fbus || !boot->fbus->rs232)) {
        return false;
    }
    if (bus && dsp_cold_sir(boot))
        dsp_fbus_reset_rx(bus);
    boot->fbus = bus;
    return true;
}

/* 4D carries a count of characters. In the final word the low octet
 * belongs to the wire only if the MDI length is even. */
bool dsp_cold_rs232_take(ColdBoot *boot, uint64_t now)
{
    uint16_t *shared = boot->state.shared;
    const unsigned head = shared[BOOT_MDI_SEND_HEAD], tail = shared[BOOT_MDI_SEND_TAIL];
    if (head >= BOOT_MDI_SEND_TAIL || tail >= BOOT_MDI_SEND_TAIL ||
        mdi_frame_opcode(shared[head]) != 0x4du)
        return false;
    const unsigned length = mdi_frame_len(shared[head]);
    const unsigned words = 1u + (length + 1u) / 2u;
    if (!length || mdi_ring_avail(tail, head, BOOT_MDI_SEND_TAIL) < words)
        return false;
    DspFbus *bus = boot->fbus;
    if (bus && bus->rs232 && atomic_load(&bus->rx_enabled)) {
        const unsigned ticks = irda_char_clocks(GSM_MCU_HZ, RS232_BAUD);
        if (bus->tx_due < now)
            bus->tx_due = now;
        for (unsigned i = 0; i < length; i++) {
            const uint16_t word = ring_word(shared, head, 1u + i / 2u);
            bus->tx_due += ticks;
            dsp_fbus_output(bus, bus->tx_due, (uint8_t)(i & 1u ? word : word >> 8));
        }
    }
    shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((head + words) % BOOT_MDI_SEND_TAIL);
    return true;
}

/* Accumulate the characters completed by the next GSM frame boundary.
 * ROM4 can split a command or its line ending across multiple 9A reports. */
static uint64_t rs232_report(const ColdBoot *boot, const FbusInput *span, unsigned *count)
{
    const DspFbus *bus = boot->fbus;
    const uint64_t ticks = irda_char_clocks(GSM_MCU_HZ, RS232_BAUD);
    const uint64_t start = span->start > bus->rx_due ? span->start : bus->rx_due;
    const uint64_t origin = boot->state.receiver.rom4_clock_rtc % DSP_FRAME_RTC;
    const uint64_t first = start + ticks;
    const uint64_t due = first + (origin + DSP_FRAME_RTC - first % DSP_FRAME_RTC) % DSP_FRAME_RTC;
    const unsigned ready = (unsigned)((due - start) / ticks);
    const unsigned left = span->size - bus->rx_offset;
    *count = ready < left ? ready : left;
    return due;
}

static void rs232_receive(ColdBoot *boot, const FbusInput *span, uint64_t now)
{
    DspFbus *bus = boot->fbus;
    unsigned count;
    if (rs232_report(boot, span, &count) > now || !count)
        return;
    if (boot->mdi_reply || !dsp_cold_post_mdi_reply(boot, 0x9a,
            span->bytes + bus->rx_offset, (uint8_t)count)) {
        bus->rx_due = now;
        return;
    }
    const uint64_t start = span->start > bus->rx_due ? span->start : bus->rx_due;
    bus->rx_offset += count;
    if (bus->rx_offset == span->size)
        dsp_fbus_consume(bus, 0);
    bus->rx_due = start + count * irda_char_clocks(GSM_MCU_HZ, RS232_BAUD);
}

/* Validate the complete outgoing MDI record before moving its head. The
 * byte beyond the declared payload may contain old mailbox contents. */
static unsigned send_length(const uint16_t *shared, unsigned head)
{
    const unsigned tail = shared[BOOT_MDI_SEND_TAIL];
    if (head >= BOOT_MDI_SEND_TAIL || tail >= BOOT_MDI_SEND_TAIL ||
        mdi_frame_opcode(shared[head]) != 0x05u)
        return 0;
    const unsigned n = mdi_frame_len(shared[head]);
    const unsigned words = 1u + (n + 1u) / 2u;
    if (n < FBUS_HEADER || mdi_ring_avail(tail, head, BOOT_MDI_SEND_TAIL) < words ||
        ring_word(shared, head, 1) >> 8 != 0x1eu)
        return 0;
    const unsigned length = FBUS_HEADER + ring_word(shared, head, 3);
    return n == length || n == length + 1 ? length : 0;
}

bool dsp_cold_fbus_take(uint16_t *shared)
{
    const unsigned head = shared[BOOT_MDI_SEND_HEAD];
    if (!send_length(shared, head))
        return false;
    const unsigned words = 1u + (mdi_frame_len(shared[head]) + 1u) / 2u;
    shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((head + words) % BOOT_MDI_SEND_TAIL);
    return true;
}

void dsp_cold_fbus_transmit(ColdBoot *boot, unsigned head, uint64_t now)
{
    if (boot->fbus->rs232)
        return; /* the startup F-Bus frames use the service baud rate */
    const uint16_t *shared = boot->state.shared;
    const unsigned length = send_length(shared, head);
    if (!length)
        return;
    DspFbus *bus = boot->fbus;
    /* In the event backend the first serial transfer marks AccIF setup. */
    atomic_store(&bus->rx_enabled, true);
    if (now > bus->tx_due)
        bus->tx_due = now;
    uint16_t checksum = 0;
    for (unsigned i = 0; i < length; i += 2u) {
        uint16_t word = ring_word(shared, head, 1u + i / 2u);
        if (i + 1u == length)
            word &= 0xff00u;
        checksum ^= word;
        bus->tx_due += word_ticks();
        dsp_fbus_output(bus, bus->tx_due, word);
    }
    bus->tx_due += word_ticks();
    dsp_fbus_output(bus, bus->tx_due, checksum);
}

uint64_t dsp_cold_fbus_deadline(const ColdBoot *boot)
{
    const DspFbus *bus = boot->fbus;
    if (boot->state.phase != RUN_SETUP)
        return UINT64_MAX;
    if (bus->rs232) {
        const FbusInput *span = dsp_fbus_input(bus);
        unsigned count;
        return span ? rs232_report(boot, span, &count) : UINT64_MAX;
    }
    if (bus->rx_due)
        return bus->rx_due;
    const FbusInput *frame = dsp_fbus_input(bus);
    return frame ? frame->start + (frame->size / 2u) * word_ticks() : UINT64_MAX;
}

void dsp_cold_fbus_receive(ColdBoot *boot, uint64_t now)
{
    DspFbus *bus = boot->fbus;
    if (dsp_cold_fbus_deadline(boot) > now)
        return;
    const FbusInput *frame = dsp_fbus_input(bus);
    if (!frame)
        return;
    if (bus->rs232) {
        rs232_receive(boot, frame, now);
        return;
    }
    const unsigned length = FBUS_HEADER + fbus_body_size(frame->bytes);
    const uint16_t checksum = fbus_input_checksum(frame);
    /* ROM6 reports checksum failure as 8D/01, never as a received frame. */
    const uint8_t error = 1;
    if ((checksum || length <= sizeof boot->mdi_reply_data) &&
        (boot->mdi_reply || !dsp_cold_post_mdi_reply(boot, checksum ? 0x8d : 0x8e,
            checksum ? &error : frame->bytes, checksum ? 1u : (uint8_t)length))) {
        bus->rx_due = now + word_ticks();
        return;
    }
    const bool shared = boot->mu4_controller.ready && !checksum && length <= sizeof boot->mdi_reply_data;
    dsp_fbus_consume(bus, shared ? now : 0);
}
#endif
