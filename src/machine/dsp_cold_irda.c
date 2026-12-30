/* The 6100 family sends complete SIR bursts in MDI. Later uploads handle
 * framing in the DSP. The phone owns discovery and all data services. */
#include "machine/dsp_boot_mdi_internal.h"

#if DCT3_HAS_C54X
#include "machine/dsp_cold_internal.h"
#include "dsp/c54x/dsp54_bridge_cobba.h"
#include "dsp/host/dsp_fbus.h"
#include "dsp/host/dsp_irda.h"
#include "dsp/mdi/mdi.h"
#include "gsm/radio/clocks.h"

enum { SIR_XBOF = 0xff, SIR_BOF = 0xc0, SIR_EOF = 0xc1, SIR_ESC = 0x7d, SIR_XOR = 0x20 };

static uint16_t fcs_step(uint16_t fcs, uint8_t byte)
{
    fcs ^= byte;
    for (unsigned bit = 0; bit < 8; bit++)
        fcs = (uint16_t)((fcs >> 1) ^ ((fcs & 1u) ? 0x8408u : 0));
    return fcs;
}

/* The serial latch selects SIR even while the external module has
 * no supply. In that state neither the cable nor the optics can receive. */
static void update_receiver(ColdBoot *boot)
{
    DspIrda *wire = boot->irda.wire;
    if (!wire)
        return;
    const bool powered = !boot->owner->mad2.model->asic.irda_vr1_sw || boot->irda_vr1_on;
    const uint16_t mode = boot->state.mdi.parallel.latch[DSP54_ACCIF_CONTROL - 0x30];
    const unsigned baud = powered && dsp_cold_sir(boot) ? irda_baud_from_control(mode) : 0;
    if (baud != atomic_load(&wire->baud)) {
        boot->irda = (DspColdIrda){.wire = wire};
        irda_set_baud(wire, baud);
    }
}

void dsp_cold_irda_power(void *context, bool on)
{
    ColdBoot *boot = context;
    boot->irda_vr1_on = on;
    update_receiver(boot);
}

static void set_mode(ColdBoot *boot, uint16_t mode)
{
    const unsigned baud = mode ? irda_baud_from_control(mode) : 0;
    cobba_parallel_latch_write(&boot->state.mdi.parallel, DSP54_ACCIF_CONTROL,
                                cobba_parallel_control_read() | DSP54_ACCIF_TX_IDLE | mode);
    update_receiver(boot);
    if (boot->fbus) {
        if (baud)
            dsp_fbus_reset_rx(boot->fbus);
        else
            atomic_store(&boot->fbus->rx_enabled, true);
    }
}

void dsp_cold_irda_off(ColdBoot *boot)
{
    if (dsp_cold_sir(boot))
        set_mode(boot, 0);
}

bool dsp_cold_irda_attach(void *context, DspIrda *wire)
{
    ColdBoot *boot = context;
    if (!boot || !boot->owner->mad2.model->asic.has_irda)
        return false;
    irda_set_baud(boot->irda.wire, 0);
    boot->irda = (DspColdIrda){.wire = wire};
    dsp_cold_irda_power(boot, ccont_vr1_on(&boot->owner->mad2.ccont));
    return true;
}

static void send_byte(DspColdIrda *ir, unsigned clocks, uint8_t byte)
{
    ir->tx_due += clocks;
    irda_output(ir->wire, ir->tx_due, byte);
}

static void send_escaped(DspColdIrda *ir, unsigned clocks, uint8_t byte)
{
    if (byte == SIR_BOF || byte == SIR_EOF || byte == SIR_ESC) {
        send_byte(ir, clocks, SIR_ESC);
        byte ^= SIR_XOR;
    }
    send_byte(ir, clocks, byte);
}

static uint8_t payload_byte(const uint16_t *shared, unsigned head, unsigned offset)
{
    const uint16_t word = ring_word(shared, head, 1u + offset / 2u);
    return (uint8_t)(offset & 1u ? word : word >> 8);
}

static void transmit(ColdBoot *boot, unsigned head, unsigned length, uint64_t now)
{
    DspColdIrda *ir = &boot->irda;
    const unsigned clocks = irda_char_clocks(GSM_MCU_HZ, atomic_load(&ir->wire->baud));
    const uint16_t *shared = boot->state.shared;
    if (ir->tx_due < now)
        ir->tx_due = now;
    if (boot->owner->mad2.model->dsp_irda_mcu_framing) {
        for (unsigned i = 0; i < length; i++)
            send_byte(ir, clocks, payload_byte(shared, head, i));
        return;
    }
    /* The leading count includes the final C0. The unused octet of
     * an odd-length MDI record never goes on the wire. */
    for (unsigned n = ring_word(shared, head, 1); n > 1; n--)
        send_byte(ir, clocks, SIR_XBOF);
    send_byte(ir, clocks, SIR_BOF);
    uint16_t fcs = 0xffffu;
    for (unsigned i = 2; i < length; i++) {
        const uint8_t byte = payload_byte(shared, head, i);
        fcs = fcs_step(fcs, byte);
        send_escaped(ir, clocks, byte);
    }
    fcs = (uint16_t)~fcs;
    send_escaped(ir, clocks, (uint8_t)fcs);
    send_escaped(ir, clocks, (uint8_t)(fcs >> 8));
    send_byte(ir, clocks, SIR_EOF);
}

bool dsp_cold_irda_take(ColdBoot *boot, uint64_t now)
{
    uint16_t *shared = boot->state.shared;
    const unsigned head = shared[BOOT_MDI_SEND_HEAD], tail = shared[BOOT_MDI_SEND_TAIL];
    if (head >= BOOT_MDI_SEND_TAIL || tail >= BOOT_MDI_SEND_TAIL)
        return false;
    const unsigned length = mdi_frame_len(shared[head]);
    const unsigned words = 1u + (length + 1u) / 2u;
    if (!length || mdi_ring_avail(tail, head, BOOT_MDI_SEND_TAIL) < words)
        return false;
    const bool raw = boot->owner->mad2.model->dsp_irda_mcu_framing;
    const uint16_t first = ring_word(shared, head, 1);
    if (shared[head] == mdi_frame_word(0x4c, 4)) {
        const uint16_t hold = ring_word(shared, head, 2);
        /* The 6100 upload sets bit 10 on entry to the negotiated rate. */
        const uint16_t flags = raw ? 0x041cu : 0x001cu;
        if ((first & ~flags) != 0x0322u || !irda_baud_from_control(first) || hold != 0x00ffu)
            return false;
        set_mode(boot, 0x0180u | (first & 0x7eu));
    } else if (mdi_frame_opcode(shared[head]) == 0x4e && dsp_cold_sir(boot) &&
               (raw || (length >= 4 && first && first <= 0xffu))) {
        if (boot->irda.wire && atomic_load(&boot->irda.wire->baud))
            transmit(boot, head, length, now);
    } else {
        return false;
    }
    shared[BOOT_MDI_SEND_HEAD] = (uint16_t)((head + words) % BOOT_MDI_SEND_TAIL);
    return true;
}

/* A new BOF always resynchronises, even after an overlong or truncated
 * frame. Only a complete frame with a good residue reaches MDI 9B. */
static void receive_byte(DspColdIrda *ir, uint8_t byte)
{
    if (byte == SIR_BOF) {
        ir->length = 0;
        ir->collecting = true;
        ir->escaped = false;
    } else if (!ir->collecting) {
        return;
    } else if (byte == SIR_EOF) {
        ir->collecting = false;
        if (ir->escaped || ir->length < 4)
            return;
        uint16_t fcs = 0xffffu;
        for (unsigned i = 0; i < ir->length; i++)
            fcs = fcs_step(fcs, ir->bytes[i]);
        ir->pending = fcs == 0xf0b8u;
    } else if (ir->length >= sizeof ir->bytes) {
        ir->collecting = false;
    } else if (!ir->escaped && byte == SIR_ESC) {
        ir->escaped = true;
    } else {
        ir->bytes[ir->length++] = ir->escaped ? byte ^ SIR_XOR : byte;
        ir->escaped = false;
    }
}

/* The earlier upload reports the buffered octets on a DSP frame
 * boundary after C1 or a high water mark. With neither condition,
 * three more frames of silence end the burst. Host polling may split
 * one SIR packet across any number of input calls. */
static void receive_octet(ColdBoot *boot, uint8_t byte, uint64_t due)
{
    DspColdIrda *ir = &boot->irda;
    ir->bytes[ir->length++] = byte;
    if (ir->length == DSP_BOOT_SWEEP_REPORT_BYTES) {
        ir->pending = true;
        return;
    }
    const uint64_t origin = boot->state.receiver.rom4_clock_rtc % DSP_FRAME_RTC;
    const uint64_t edge = due + DSP_FRAME_RTC - (due + DSP_FRAME_RTC - origin) % DSP_FRAME_RTC;
    if (!ir->report_due || ir->report_due > edge)
        ir->report_due = edge + (byte == SIR_EOF || ir->length >= 95u ? 0 : 3u * DSP_FRAME_RTC);
}

uint64_t dsp_cold_irda_deadline(const DspColdIrda *ir)
{
    if (ir->pending)
        return ir->rx_due;
    const uint64_t start = irda_next(&ir->wire->rx);
    const uint64_t report = ir->report_due ? ir->report_due : UINT64_MAX;
    if (start == UINT64_MAX)
        return report;
    const unsigned clocks = irda_char_clocks(GSM_MCU_HZ, atomic_load(&ir->wire->baud));
    const uint64_t ready = (start > ir->rx_due ? start : ir->rx_due) + clocks;
    return ready < report ? ready : report;
}

void dsp_cold_irda_receive(ColdBoot *boot, uint64_t now)
{
    DspColdIrda *ir = &boot->irda;
    const bool raw = boot->owner->mad2.model->dsp_irda_mcu_framing;
    uint64_t due;
    while ((due = dsp_cold_irda_deadline(ir)) <= now) {
        if (ir->report_due == due)
            ir->pending = true;
        if (!ir->pending) {
            const int byte = irda_pop(&ir->wire->rx, now);
            if (byte < 0)
                return;
            ir->rx_due = due;
            if (raw)
                receive_octet(boot, (uint8_t)byte, due);
            else
                receive_byte(ir, (uint8_t)byte);
            if (!ir->pending)
                continue;
        }
        const uint8_t length = (uint8_t)(raw ? ir->length : ir->length - 2u);
        if (!boot->mdi_reply && dsp_cold_post_mdi_reply(boot, 0x9b, ir->bytes, length)) {
            ir->pending = false;
            ir->length = 0;
            ir->report_due = 0;
        } else {
            ir->rx_due = now + irda_char_clocks(GSM_MCU_HZ, atomic_load(&ir->wire->baud));
        }
        return;
    }
}
#endif
