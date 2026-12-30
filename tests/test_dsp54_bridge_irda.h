/* Shared AccIF and the control lines fitted to different boards. */
#include "dsp/host/dsp_irda.h"

static void test_accif_vr1(void)
{
    Dct3Machine mach = {.dsp_selected = &mad2_dsp_c54x};
    mach.mad2.model = model_by_name("6250");
    mach.mad2.ccont_serial = &machine_ccont_serial;
    mach.dsp_image.protocol = DSP54_RF_PROTOCOL_ROM6;
    Dsp54BridgeCtx c = {.owner = &mach.mad2, .selected_image_protocol_valid = 1,
                        .selected_image_protocol = DSP54_RF_PROTOCOL_ROM6};
    mach.mad2.dsp_backend = &c;
    DspIrda wire;
    irda_init(&wire);
    dsp54_bridge_accif_start(&c);
    CHECK(c.accessory.ir_fitted && mad2_dsp_c54x.irda_attach(&c, &wire));
    dsp54_accessory_control_write(&c.accessory, 0x51b2);
    CHECK(!atomic_load(&wire.baud));
    machine_write_ccont_serial(&mach, 0x04 << 3);
    machine_write_ccont_serial(&mach, 0x24);
    CHECK(atomic_load(&wire.baud) == 9600);
    /* A DSP reset stops AccIF. CCONT and the external supply survive. */
    dsp54_bridge_accif_start(&c);
    CHECK(!atomic_load(&wire.baud));
    dsp54_accessory_control_write(&c.accessory, 0x51a2);
    CHECK(atomic_load(&wire.baud) == 115200);
    machine_write_ccont_serial(&mach, 0x04 << 3);
    machine_write_ccont_serial(&mach, 0x20);
    CHECK(!atomic_load(&wire.baud));
}

static void test_accif_control(void)
{
    test_accif_vr1();
    /* Check the full board roster, including cable-only relatives. */
    static const char *const equipped[] = {
        "5210", "6110", "6130", "6150", "6210", "6250", "7110",
        "8210", "8250", "8290", "8810", "8850", "8855", "8890"
    };
    unsigned count = 0;
    for (int i = 0; i < model_count(); ++i) {
        const ModelProfile *model = model_at(i);
        bool expected = false;
        for (size_t j = 0; j < sizeof equipped / sizeof *equipped; ++j)
            expected |= !strcmp(model->name, equipped[j]);
        CHECK(model->asic.has_irda == expected);
        const bool rom5 = !strcmp(model->name, "8210") || !strcmp(model->name, "8290") ||
                          !strcmp(model->name, "8850") || !strcmp(model->name, "8890");
        CHECK(model_supports_irda(model, DSP54_RF_PROTOCOL_ROM5) == rom5);
        CHECK(!model_supports_irda(model, DSP54_RF_PROTOCOL_UNKNOWN));
        count += expected;
    }
    CHECK(count == sizeof equipped / sizeof *equipped);

    Mad2 owner = {.model = model_by_name("8210")};
    Dsp54BridgeCtx c = {.owner = &owner, .selected_image_protocol_valid = 1,
                        .selected_image_protocol = DSP54_RF_PROTOCOL_ROM6};
    Dsp54AccessoryPort *port = &c.accessory;
    DspIrda wire;
    irda_init(&wire);
    dsp54_bridge_accif_start(&c);
    CHECK(port->ir_fitted && !port->external);
    CHECK(mad2_dsp_c54x.irda_attach(&c, &wire));
    CHECK(dsp54_accessory_control_read(port) == 0x5000);
    /* No service cable is needed for the shift clock. */
    dsp54_accessory_control_write(port, 0x0080);
    CHECK(dsp54_accessory_write(port, 0, 0x1eff, 100));
    CHECK(dsp54_accessory_control_read(port) == 0x4080);
    CHECK(dsp54_accessory_deadline(port) == 2357);
    CHECK(!dsp54_accessory_service(port, 0, 2356, 0));
    CHECK(dsp54_accessory_service(port, 0, 2357, 0) == DSP54_ACCIF_P1_TX);
    CHECK(dsp54_accessory_control_read(port) == 0x5080);
    /* A read/modify/write must not latch the status or command strobe. */
    dsp54_accessory_control_write(port, 0xd1b2);
    CHECK(dsp54_accessory_control_read(port) == 0x51b2);
    dsp54_accessory_ir_shutdown(port, false);
    const unsigned rates[] = {115200, 57600, 38400, 19200, 9600};
    for (unsigned i = 0; i < 5; ++i) {
        dsp54_accessory_control_write(port, 0x01a2u | (i << 2));
        CHECK(atomic_load(&wire.baud) == rates[i]);
    }
    /* No FBUS cable, MU4 board or pending shift. An optical burst
     * still wakes AccIF, and losing the peer cannot recall a byte
     * that has already reached the receive shifter. */
    CHECK(dsp54_accessory_deadline(port) == UINT64_MAX);
    const uint8_t first = 0xc0;
    const uint64_t start = 5000, ready = start + 13542; /* 9600 bit/s */
    CHECK(irda_input(&wire, start, &first, 1));
    CHECK(dsp54_accessory_deadline(port) == start);
    CHECK(!dsp54_accessory_service(port, 0, start, 0));
    CHECK(mad2_dsp_c54x.irda_attach(&c, NULL));
    CHECK(!atomic_load(&wire.baud) && !port->infrared);
    CHECK(dsp54_accessory_deadline(port) == ready);
    CHECK(dsp54_accessory_service(port, 0, ready, 0) == DSP54_ACCIF_P1_RX);
    uint16_t word = 0;
    CHECK(dsp54_accessory_read(port, 0, &word) && word == 0xc000);
    dsp54_accessory_ack_rx(port, 0, ready);
    CHECK(dsp54_accessory_deadline(port) == UINT64_MAX);
    dsp54_bridge_accif_start(&c);
    CHECK(dsp54_accessory_control_read(port) == 0x5000);
    c.selected_image_protocol = DSP54_RF_PROTOCOL_ROM5;
    dsp54_bridge_accif_start(&c);
    CHECK(port->ir_fitted && mad2_dsp_c54x.irda_attach(&c, &wire));
    CHECK(dsp54_accessory_control_read(port) == 0x5000);
    dsp54_accessory_control_write(port, 0x51b2);
    CHECK(!atomic_load(&wire.baud));
    c54x_port_write(&c, 0x0c, 0x28);
    CHECK(!atomic_load(&wire.baud));
    c54x_port_write(&c, 0x1c, 0);
    CHECK(atomic_load(&wire.baud) == 9600);
    dsp54_accessory_control_write(port, 0x51a2);
    CHECK(atomic_load(&wire.baud) == 115200);
    c54x_port_write(&c, 0x1c, 0x0200);
    CHECK(!atomic_load(&wire.baud));
    CHECK(mad2_dsp_c54x.irda_attach(&c, NULL));
    owner.model = model_by_name("3390");
    dsp54_bridge_accif_start(&c);
    CHECK(!port->ir_fitted && !mad2_dsp_c54x.irda_attach(&c, &wire));
    owner.model = model_by_name("8210");
    c.selected_image_protocol = DSP54_RF_PROTOCOL_ROM4;
    dsp54_bridge_accif_start(&c);
    CHECK(!port->ir_fitted && !mad2_dsp_c54x.irda_attach(&c, &wire));
    owner.model = model_by_name("6110");
    dsp54_bridge_accif_start(&c);
    CHECK(port->ir_fitted && mad2_dsp_c54x.irda_attach(&c, &wire));
    dsp54_accessory_control_write(port, 0x51b2);
    c54x_port_write(&c, 0x1c, 0);
    CHECK(!atomic_load(&wire.baud));
    c54x_port_write(&c, 0x0c, 0x28);
    CHECK(atomic_load(&wire.baud) == 9600);
    c54x_port_write(&c, 0x0c, 0x38);
    CHECK(atomic_load(&wire.baud) == 9600);
    c54x_port_write(&c, 0x0c, 0x30);
    CHECK(!atomic_load(&wire.baud));
    CHECK(mad2_dsp_c54x.irda_attach(&c, NULL));
    c.selected_image_protocol = DSP54_RF_PROTOCOL_ROM3;
    dsp54_bridge_accif_start(&c);
    CHECK(!port->ir_fitted && !mad2_dsp_c54x.irda_attach(&c, &wire));
    c.selected_image_protocol = DSP54_RF_PROTOCOL_ROM6;
    owner.model = model_by_name("3310");
    dsp54_bridge_accif_start(&c);
    dsp54_accessory_control_write(port, 0x01b2);
    CHECK(!port->ir_fitted && !port->control);
    CHECK(!mad2_dsp_c54x.irda_attach(&c, &wire));
    CHECK(dsp54_accessory_control_read(port) == 0x4000);
    CHECK(!dsp54_accessory_write(port, 0, 0x1eff, 100));
}

static void test_accif_infrared(void)
{
    const uint32_t clocks = 13542; /* 8N1, 13 MHz, 9.6 kbit/s */
    DspIrda ir;
    irda_init(&ir);
    DspFbus cable = {0};
    Dsp54AccessoryPort port = {.ir_fitted = true, .external = &cable, .infrared = &ir};
    dsp54_accessory_power_on(&port, 0);
    dsp54_accessory_set_mask(&port, 0);
    CHECK(atomic_load(&cable.rx_enabled));
    const uint8_t request[] = {0xc0, 0x7d};
    CHECK(!irda_input(&ir, 0, request, sizeof request));
    dsp54_accessory_control_write(&port, 0x51b2);
    CHECK(!atomic_load(&cable.rx_enabled));
    CHECK(!irda_input(&ir, 0, request, sizeof request));
    dsp54_accessory_ir_shutdown(&port, false);
    CHECK(atomic_load(&ir.baud) == 9600);
    CHECK(!dsp54_accessory_write(&port, 0, 0xffc0, UINT64_MAX - clocks - 1));
    CHECK(!irda_input(&ir, UINT64_MAX, request, sizeof request));
    CHECK(!irda_input(&ir, 0, request, IRDA_CAPACITY + 1));
    CHECK(irda_input(&ir, 200, request, sizeof request));
    CHECK(dsp54_accessory_deadline(&port) == 200);
    CHECK(!dsp54_accessory_service(&port, 0, 200, 0));
    uint64_t time = 200;
    for (unsigned i = 0; i < sizeof request; ++i) {
        time += clocks;
        CHECK(dsp54_accessory_deadline(&port) == time);
        CHECK(!dsp54_accessory_service(&port, 0, time - 1, 0));
        CHECK(dsp54_accessory_service(&port, 0, time, 0) == DSP54_ACCIF_P1_RX);
        uint16_t value = 0;
        CHECK(dsp54_accessory_read(&port, 0, &value));
        CHECK(value == request[i] << 8);
        dsp54_accessory_ack_rx(&port, 0, time);
    }
    CHECK(dsp54_accessory_deadline(&port) == UINT64_MAX);
    dsp54_accessory_control_write(&port, 0x51b3);
    CHECK(dsp54_accessory_write(&port, 0, 0xffc0, time));
    time += clocks;
    CHECK(dsp54_accessory_service(&port, 0, time, 0) == DSP54_ACCIF_P1_TX);
    CHECK(irda_pop(&ir.tx, time - 1) == -1);
    CHECK(irda_pop(&ir.tx, time) == 0xff);
    dsp54_accessory_control_write(&port, 0x50b3);
    CHECK(dsp54_accessory_write(&port, 0, 0xc100, time + 32));
    time += clocks;
    CHECK(dsp54_accessory_deadline(&port) == time);
    CHECK(!dsp54_accessory_service(&port, 0, time, 0));
    CHECK(irda_pop(&ir.tx, time) == 0xc0);
    time += clocks;
    CHECK(dsp54_accessory_service(&port, 0, time, 0) == DSP54_ACCIF_P1_TX);
    dsp54_accessory_control_write(&port, 0x51b3);
    CHECK(irda_pop(&ir.tx, time) == 0xc1);
    CHECK(dsp54_accessory_deadline(&port) == UINT64_MAX);
    CHECK(irda_pop(&ir.tx, time + clocks) == -1);
    CHECK(!atomic_load(&cable.tx_in) && !atomic_load(&cable.rx_enabled));
    dsp54_accessory_control_write(&port, 0x51b2);
    CHECK(irda_input(&ir, time, request, sizeof request));
    dsp54_accessory_ir_shutdown(&port, true);
    CHECK(!atomic_load(&ir.baud) && irda_next(&ir.rx) == UINT64_MAX);
    dsp54_accessory_control_write(&port, 0x5000);
    CHECK(atomic_load(&cable.rx_enabled));
    CHECK(dsp54_accessory_write(&port, 0, 0x1eff, time));
    CHECK(dsp54_accessory_service(&port, 0, time + 2257, 0) == DSP54_ACCIF_P1_TX);
    CHECK(atomic_load(&cable.tx_in) == 1 && cable.tx[0].word == 0x1eff);
}
