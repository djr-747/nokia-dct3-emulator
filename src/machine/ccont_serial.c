/* GENSIO delivers bytes to the CCONT register file. Supply changes and
 * conversions also reach the other devices wired to those pins. */
#include "machine/machine.h"
#include "machine/dsp_domain.h"

uint8_t gensio_read_register(CcontState *cc, const RtcState *rtc, const GensioState *port)
{
    return ccont_read(cc, rtc, port->deadline);
}

static void write_byte(Dct3Machine *mach, uint32_t pc, uint8_t value)
{
    CcontState *cc = &mach->mad2.ccont;
    const bool ir_supply = cc->have_addr && cc->addr == CCONT_VR1_REG &&
                           mach->mad2.model->asic.irda_vr1_sw;
    const DspOps *ir = ir_supply ? machine_irda_dsp(mach) : NULL;
    void *ir_ctx = ir && ir->irda_power ? machine_dsp_ctx(&mach->mad2, ir) : NULL;
    // Retire serial transfers at the old voltage before changing the rail.
    if (ir_ctx) {
        dsp_domain_materialize(mach);
        if (dsp_domain_sync(mach) != 0)
            return;
    }
    if (cc->have_addr && cc->addr == 0 && (value & 0x78u) == 0x08u)
        machine_sample_accessory_adc(mach);
    const bool pwm_change = cc->have_addr &&
        ((cc->addr == 0 && ((cc->regs[0] ^ value) & 0x80u)) ||
         (cc->addr == 1 && cc->regs[1] != value));
    const CcontPorts ports = {
        .irq_pending = &mach->mad2.irq_pending, .power_off = &mach->mad2.power_off,
        .io_pc = pc, .adc_route = mach->mad2.model->adc_route,
    };
    ccont_byte(cc, &mach->mad2.rtc, &mach->mad2.wdt, mach->mad2.rtc_mono, &ports, value);
    peripheral_schedule(&mach->mad2.peripherals, mach->mad2.wdt.deadline_cyc);
    if (ir_ctx)
        ir->irda_power(ir_ctx, ccont_vr1_on(cc));
    if (pwm_change)
        machine_charger_control_changed(mach);
}

const CcontSerialOps machine_ccont_serial = { gensio_read_register, write_byte };

void machine_write_ccont_serial(Dct3Machine *mach, uint8_t value)
{
    mach->mad2.ccont_serial->write(mach, 0, value);
}

void gensio_advance(GensioState *port, CcontState *cc, const RtcState *rtc,
                    uint8_t rx_ready, uint64_t now, const CcontSerialOps *ops)
{
    if (now < port->deadline) return;
    if (port->status == GENSIO_TX) {
        port->status = GENSIO_RX;
        port->deadline += GENSIO_PERIODS_PER_PHASE * port->period;
        if (now < port->deadline) return;
    }
    if (port->status == GENSIO_RX) {
        port->data = ops->read(cc, rtc, port);
        port->status = rx_ready ? rx_ready : GENSIO_READY;
    } else if (port->status == GENSIO_DRAIN) {
        port->status = GENSIO_IDLE;
    }
    port->deadline = 0;
}
