/* Machine bindings and derived state at the MCORE boundary. */
#include "harness/bus_observe.h"

static void test_bus_observer_rebind(void) {
    Dct3Machine m = {0};
    m.mad2.model = model_by_name("3310");
    assert(m.mad2.model);
    ObservationRequest request = {0};
    observation_request_declare(&request, OBS_FEATURE_DSP_BUS);
    harness_bind_bus(&m, &request);
    assert(m.bus.read != mad2_read && m.bus.write != mad2_write);
    assert(m.bus.read(&m, 12, DCT3_DBGCON_CHAR, 4, 0) == 0xdeadbeefu);
    assert(m.mad2.cur_io_pc == 12 && machine_dsp_services(&m).observer.mcu_pc == 12);
    m.bus.write(&m, 14, DCT3_DBGCON_FLUSH, 4, 0);
    assert(m.mad2.cur_io_pc == 14 && machine_dsp_services(&m).observer.mcu_pc == 14);

    observation_request_init(&request);
    harness_bind_bus(&m, &request);
    assert(m.bus.read == mad2_read && m.bus.write == mad2_write && !m.bus.write_count);
    m.bus.read(&m, 16, DCT3_DBGCON_CHAR, 4, 0);
    m.bus.write(&m, 18, DCT3_DBGCON_FLUSH, 4, 0);
    assert(m.mad2.cur_io_pc == 14 && machine_dsp_services(&m).observer.mcu_pc == 14);
}

static void dummy_pcm_sink(struct Mad2* m, int ch, int16_t sample) {
    (void)m; (void)ch; (void)sample;
}

static void test_mad2_rebind(void) {
    Dct3Machine live, pod, m;
    memset(&live, 0, sizeof live);
    memset(&pod, 0x22, sizeof pod);
    live.mad2.model = (const ModelProfile*)0xA0000001u;
    live.mad2.dsp_override = (const struct DspOps*)0xA0000002u;
    live.mad2.mem = (uint8_t*)0xA0000003u;
    live.mad2.dsp_backend = (void*)0xA0000004u;
    live.mad2.dsp_hle_quiet = 1;
    live.mad2.intctrl_gate = 1;
    pod.mad2.dsp_hle_quiet = 0;
    pod.mad2.intctrl_gate = 0;
    ObservationRequest request = {0};
    observation_request_declare(&request, OBS_FEATURE_CCONT);
    observation_request_declare(&request, OBS_FEATURE_CCONT_WRITES);
    harness_bind_bus(&live, &request);
    live.bus.ccont_writes[13] = 0x118;
    live.mad2.pcm_sink = dummy_pcm_sink;
    live.mad2.pcm_source = (void*)0xA0000006u;
    live.dsp_selected = (const struct DspOps*)0xA0000007u;
    live.dsp_image.id = DSP54_IMAGE_ROM6_PROGRAM;
    live.dsp_image.has_program_identity = 1u;
    memcpy(live.dsp_image.program_path, "pinned/program.be16", 20u);
    memcpy(live.dsp_image.program_sha1, "0123456789012345678901234567890123456789", 41u);
    live.runtime_identity.has_msid = 1u;
    live.runtime_identity.msid[0] = 0x83u;
    live.runtime_identity.msid[1] = 0x42u;
    live.runtime_identity.has_cobba_serial = 1u;
    live.runtime_identity.cobba_serial[0] = 0x12u;
    live.mad2.rtc_mono = 0x1122334455667788ull;
    pod.mad2.model = NULL; pod.mad2.dsp_override = NULL;
    pod.mad2.dsp_backend = NULL; pod.mad2.mem = NULL;
    pod.mad2.pcm_sink = NULL; pod.mad2.pcm_source = NULL;
    pod.dsp_selected = NULL;
    pod.runtime_identity.has_msid = 1u;
    pod.runtime_identity.msid[0] = 0x83u;
    pod.runtime_identity.msid[1] = 0x77u;
    pod.runtime_identity.has_cobba_serial = 1u;
    pod.runtime_identity.cobba_serial[0] = 0x56u;
    pod.mad2.rtc_mono = 0x8877665544332211ull;
    memset(pod.mad2.pcm_source_latch, 0x33, sizeof pod.mad2.pcm_source_latch);
    pod.mad2.pcm_source_valid_mask = 0xFFu;
    /* A live one-tick handoff left in the pod must not survive the rebind. */
    pod.native_d2m.supplied_owner = (struct Dct3Machine*)0xB0000001u;
    pod.native_d2m.supplied_valid = 1;
    memset(&m, 0, sizeof m);
    live.mcu_mdi_trace.valid = pod.mcu_mdi_trace.valid = m.mcu_mdi_trace.valid = 1;
    mach_machine_rebind(&m, &pod, &live);
    assert(m.mad2.peripherals.next == 0);
    assert(m.bus.read == mad2_read);
    assert(m.bus.write == mad2_write);
    assert(!m.mcu_mdi_trace.valid);
    /* Image bytes win ... */
    assert(m.mad2.rtc_mono == 0x8877665544332211ull);
    assert(memcmp(&m.native_d2m.queue, &pod.native_d2m.queue,
                  sizeof m.native_d2m.queue) == 0);
    assert(memcmp(&m.mdi_gsm, &pod.mdi_gsm, sizeof m.mdi_gsm) == 0);
    assert(memcmp(&m.diag, &pod.diag, sizeof m.diag) == 0);
    /* ... live pointers win ... */
    assert(m.mad2.model == live.mad2.model);
    assert(m.mad2.dsp_override == live.mad2.dsp_override);
    assert(m.mad2.mem == live.mad2.mem);
    assert(m.mad2.dsp_backend == live.mad2.dsp_backend);
    assert(m.mad2.dsp_hle_quiet == 1);
    assert(m.mad2.intctrl_gate == 1);
    assert(m.mad2.ccont_serial == live.mad2.ccont_serial);
    assert(m.mad2.ccont_serial != &machine_ccont_serial);
    assert(m.bus.ccont_writes[13] == 0x118);
    assert(m.mad2.ports.read_ram == live.mad2.ports.read_ram);
    assert(m.mad2.ports.write_ram == live.mad2.ports.write_ram);
    assert(m.mad2.ports.display == mad2_display_write);
    assert(m.mad2.pcm_sink == live.mad2.pcm_sink);
    assert(m.mad2.pcm_source == live.mad2.pcm_source);
    assert(m.dsp_selected == live.dsp_selected);
    assert(m.dsp_image.id == live.dsp_image.id);
    assert(m.dsp_image.has_program_identity == 1u);
    assert(memcmp(m.dsp_image.program_path, live.dsp_image.program_path,
                  sizeof m.dsp_image.program_path) == 0);
    assert(memcmp(m.dsp_image.program_sha1, live.dsp_image.program_sha1,
                  sizeof m.dsp_image.program_sha1) == 0);
    assert(m.runtime_identity.has_msid == 1u);
    assert(m.runtime_identity.msid[1] == 0x77u);
    assert(m.runtime_identity.has_cobba_serial == 1u);
    assert(m.runtime_identity.cobba_serial[0] == 0x56u);
    assert(m.dsp_svc_valid == 0u);
    /* ... transport latch is cleared, never snapshot state. */
    assert(m.mad2.pcm_source_valid_mask == 0u);
    for (size_t i = 0; i < sizeof m.mad2.pcm_source_latch / sizeof m.mad2.pcm_source_latch[0]; i++)
        assert(m.mad2.pcm_source_latch[i] == 0);
    /* ... and the one-tick observer handoff is cleared, never image state. */
    assert(m.native_d2m.supplied_owner == NULL);
    assert(m.native_d2m.supplied_valid == 0);
    for (size_t i = 0; i < sizeof m.native_d2m.supplied_snapshot; i++)
        assert(((const uint8_t*)&m.native_d2m.supplied_snapshot)[i] == 0);
}

// Canary machine: every owned component gets a distinct fill byte, flat
// scheduler fields get sentinel values, pointers stay NULL (podded).
static void canary_machine(Dct3Machine* pod) {
    Dct3Machine m;
    memset(&m, 0, sizeof m);
    memset(&m.mad2.mbus, 0xB0, sizeof m.mad2.mbus);
    memset(&m.mad2.keypad, 0xB1, sizeof m.mad2.keypad);
    memset(&m.mad2.flash, 0xB2, sizeof m.mad2.flash);
    memset(&m.mad2.display, 0xB3, sizeof m.mad2.display);
    memset(&m.mad2.ccont, 0xB4, sizeof m.mad2.ccont);
    memset(&m.mad2.rtc, 0xB5, sizeof m.mad2.rtc);
    memset(&m.mad2.wdt, 0xB6, sizeof m.mad2.wdt);
    memset(&m.mad2.sim, 0xB7, sizeof m.mad2.sim);
    memset(&m.native_d2m, 0xC0, sizeof m.native_d2m);
    memset(&m.mdi_gsm, 0xC1, sizeof m.mdi_gsm);
    memset(&m.diag, 0xD1, sizeof m.diag);
    m.runtime_identity.has_msid = 1u;
    m.runtime_identity.msid[0] = 0x83u;
    m.runtime_identity.msid[12] = 0x5Au;
    m.runtime_identity.has_cobba_serial = 1u;
    m.runtime_identity.cobba_serial[3] = 0xC3u;
    m.mad2.rtc_mono = 0x1122334455667788ull;
    m.mad2.ccont_serial = &machine_ccont_serial;
    m.mad2.ports = mad2_register_ports();
    m.mad2.t0.matches = 23;
    m.mad2.power_off = 1;
    m.mad2.irq_pending = 0x5Au;
    m.mad2.fiq_pending = 0xA5u;
    m.mad2.peripherals.next = UINT64_MAX;
    mach_machine_pod(&m, pod);
    assert(!pod->mad2.peripherals.next && m.mad2.peripherals.next == UINT64_MAX);
    assert(pod->mad2.ccont_serial == NULL);
    assert(!pod->mad2.ports.read_ram && !pod->mad2.ports.write_ram && !pod->mad2.ports.display);
}

static void test_rtc_second_rebind(void) {
    Mad2 saved = {0}, live = {0}, restored;
    const uint64_t quarter = DCT3_ARM_HZ / 4u;
    saved.rtc.base_cyc = 0u - quarter;
    saved.peripherals.next = 2u * DCT3_ARM_HZ;
    mach_mad2_rebind(&restored, &saved, &live);
    assert(!restored.peripherals.next && restored.rtc_sec_next == 3u * quarter);
    saved.rtc_sec_next = DCT3_ARM_HZ;
    mach_mad2_rebind(&restored, &saved, &live);
    assert(restored.rtc_sec_next == 3u * quarter);
    saved.rtc_mono = saved.rtc_sec_next = 3u * quarter;
    mach_mad2_rebind(&restored, &saved, &live);
    assert(restored.rtc_sec_next == saved.rtc_mono);
}
