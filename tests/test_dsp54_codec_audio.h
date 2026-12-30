/* Physical COBBA serial audio format and receive-transfer contracts. */
#include "hw/cobba/cobba_audio.h"
#include "host/audio.h"

static int codec_source_silence(Mad2 *m, int channel, uint64_t sample_cycle,
                                int16_t *sample)
{
    CHECK(channel == 1);
    CHECK(sample_cycle == 1625u && m->rtc_mono == 3250u);
    *sample = 0;
    return 1;
}

static int codec_source_absent(Mad2 *m, int channel, uint64_t sample_cycle,
                               int16_t *sample)
{
    (void)m;
    (void)sample_cycle;
    CHECK(channel == 1);
    *sample = 123;
    return DCT3_PCM_SOURCE_ABSENT;
}

static void test_codec_input_source_presence(void)
{
    Mad2 m = { .rtc_mono = 3250u };
    int16_t sample = 100;
    m.pcm_source_latch[1] = 456;
    m.pcm_source_valid_mask = 3;
    emu_set_pcm_source(&m, codec_source_absent);
    CHECK(emu_audio_codec_sample_input(&m, 1625u, &sample) == 0);
    CHECK(sample == 100 && m.pcm_source_latch[1] == 456 && m.pcm_source_valid_mask == 3);
    emu_set_pcm_source(&m, codec_source_silence);
    CHECK(emu_audio_codec_sample_input(&m, 1625u, &sample) == 1);
    CHECK(sample == 0 && m.pcm_source_latch[1] == 0 && m.pcm_source_valid_mask == 3);
}

/* ---- COBBA microphone ADC format ------------------------------------ */

static void test_codec_adc_word(void)
{
    /* NSE-1 System Module p3-32 and NHM-5NX Fig16: PCM has payload
     * bits12..0, sign-extended through15..13. The 12-bit parallel RFI
     * bus is a separate interface; firmware's LD shift is not its width. */
    CHECK(cobba_audio_adc_word(32767) == 0x0fffu);
    CHECK(cobba_audio_adc_word(-32768) == 0xf000u);
    CHECK(cobba_audio_adc_word(12000) == 0x05dcu);
    CHECK(cobba_audio_adc_word(-12000) == 0xfa24u);
    CHECK(cobba_audio_adc_word(0) == 0u);
    /* ROM4's alternate serial path uses the low byte, independent of
     * the upper bits that the DSP retains in the transmit register. */
    CHECK(cobba_audio_alaw_sample(0xffeau) == 2016);
    CHECK(cobba_audio_alaw_sample(0x0066u) == -1248);
    CHECK(cobba_audio_alaw_word(2039) == 0xffeau);
    CHECK(cobba_audio_alaw_word(-1225) == 0x0066u);
    CHECK(cobba_audio_alaw_word(0) == 0xffd5u);
    for (unsigned code = 0; code < 256u; ++code)
        CHECK((cobba_audio_alaw_word(cobba_audio_alaw_sample((uint16_t)code)) & 255u) == code);
    /* Every physical code survives host presentation and a new ADC
     * conversion exactly, including both signed full-scale endpoints. */
    for (int code = -4096; code <= 4095; ++code) {
        int16_t host = cobba_audio_dac_sample((uint16_t)code);
        CHECK(host == code * 8);
        CHECK(cobba_audio_adc_word(host) == (uint16_t)code);
    }
    /* Quantization discards at most the host's three extra precision bits. */
    for (int host = -32768; host <= 32767; ++host) {
        uint16_t word = cobba_audio_adc_word((int16_t)host);
        int delta = host - cobba_audio_dac_sample(word);
        CHECK(delta >= -7 && delta <= 7);
    }
}

/* ---- Sourceless codec frame still completes the McBSP0 RX transfer -------- */

static void test_codec_frame_rx_word_sourceless(void)
{
    /* A fired frame with no host PCM source delivers the ADC idle word
     * (silent-line conversion = zero code), so BDRR0/data[0x20] never
     * freezes at stale residue.  A sourced frame passes the live sample
     * through the ADC quantizer unchanged. */
    CHECK(dsp54_codec_input(true, false, 12000) == 0xffd5u);
    CHECK(dsp54_codec_input(true, true, 2039) == 0xffeau);
    CHECK(dsp54_codec_input(false, 0, 0) == 0u);
    CHECK(dsp54_codec_input(false, 0, 12000) == 0u);
    CHECK(dsp54_codec_input(false, 1, 12000) == 0x05dcu);
    CHECK(dsp54_codec_input(false, 1, -12000) == 0xfa24u);
    CHECK(dsp54_codec_input(false, 1, 0) == 0u);
}

static void test_cobba_arm_next(void)
{
    const uint64_t P = 1625u;   /* 8 kHz codec at 13 MHz host */

    CHECK(c54x_cobba_quiet_deadline(0, 0u) == UINT64_MAX);
    CHECK(c54x_cobba_quiet_deadline(0, P) == 0u);
    CHECK(c54x_cobba_quiet_deadline(1, 0u) == 0u);
    CHECK(c54x_cobba_quiet_deadline(1, P) == P);

    Dsp54CodecEvent event = dsp54_codec_schedule(false, P, P, P);
    CHECK(!event.due && !event.next);
    event = dsp54_codec_schedule(true, P, P - 1, P);
    CHECK(!event.due && event.next == P);
    event = dsp54_codec_schedule(true, P, P, P);
    CHECK(event.due == P && event.next == 2 * P);
    event = dsp54_codec_schedule(true, P, 4 * P + 42, P);
    CHECK(event.due == P && event.next == 5 * P);
    event = dsp54_codec_schedule(true, 0, 4 * P + 42, P);
    CHECK(!event.due && event.next == 5 * P);

    /* Arming catches the next rtc=0-anchored grid edge, never enable+period:
     * enabling the receiver cannot rephase the external free-running clock. */
    CHECK(dsp54_codec_schedule(true, 0, 1000u, P).next == 1625u);
    CHECK(dsp54_codec_schedule(true, 0, 1625u, P).next == 3250u);
    CHECK(dsp54_codec_schedule(true, 0, 1626u, P).next == 3250u);
    CHECK(dsp54_codec_schedule(true, 0, 0u, P).next == 1625u);

    /* Grid alignment + strictly-after + within one period, over samples. */
    {
        static const uint64_t NOWS[] = { 1u, 1624u, 1625u, 5000u, 12345678u,
                                         28044395u, 100000000u };
        unsigned i;
        for (i = 0; i < sizeof NOWS / sizeof NOWS[0]; i++) {
            uint64_t edge = dsp54_codec_schedule(true, 0, NOWS[i], P).next;
            CHECK(edge % P == 0u);
            CHECK(edge > NOWS[i]);
            CHECK(edge - NOWS[i] <= P);
        }
    }
}

static int16_t hub_sink_samples[4];
static unsigned hub_sink_n;
static void hub_sink_recorder(Mad2 *m, int ch, int16_t sample)
{
    (void)m;
    if (ch == 1 && hub_sink_n < 4u)
        hub_sink_samples[hub_sink_n++] = sample;
}

static void hub_buzzer_control(uint64_t cycle, uint16_t divider, uint8_t enabled)
{
    (void)cycle;
    (void)divider;
    (void)enabled;
}

/* Hold CPU execution at the end of its grant. Drive the clock and serial
 * interface independently so every sample and interrupt is observable. */
static void codec_tick(Dsp54BridgeCtx *c, DspTickServices *svc, uint64_t now)
{
    svc->clock.rtc_mono = now;
    c->sem.host_cycle = c->sem.dsp_advanced_cycle = now;
    dsp54_install_tick_services(c, svc);
    c54x_tick(c, svc);
}

static unsigned timed_pcm_n;
static uint64_t timed_pcm_cycle;
static uint32_t timed_pcm_rate;
static int16_t timed_pcm_sample;

static void timed_pcm_record(uint64_t cycle, uint32_t rate, int16_t sample)
{
    ++timed_pcm_n;
    timed_pcm_cycle = cycle;
    timed_pcm_rate = rate;
    timed_pcm_sample = sample;
}

static void timed_pcm_commit(uint64_t cycle)
{
    (void)cycle;
}

static void test_codec_clock(int enabled, int record)
{
    static Dct3Machine mach;
    char path[1024];
    int fd = -1;
    if (!enabled) {
        setenv("DSP54_RFMODEL", "0", 1);
        setenv("DSP54_P27", "0x5ac3", 1);
    }
    if (record) {
        fd = dsp54_test_tmp_path(path, sizeof path, "pcm");
        CHECK(fd >= 0);
        if (fd < 0)
            return;
        CHECK(setenv("DSP54_PCMCAP", path, 1) == 0);
        CHECK(setenv("DSP54_PCMRATE", "12000", 1) == 0);
        CHECK(setenv("DSP54_PCMWIN", "1", 1) == 0);
    }
    CHECK(machine_init(&mach, &model_6110) == DSP54_IMAGE_RESOLVE_OK);
    Mad2 *m = &mach.mad2;
    mad2_dsp_c54x_ensure_init(m);
    Dsp54BridgeCtx *c = m->dsp_backend;
    CHECK(c && c->dsp);
    if (!c || !c->dsp) {
        if (record) {
            close(fd);
            unlink(path);
        }
        return;
    }

    DspTickServices svc = machine_dsp_tick_services(&mach);
    Dsp54Status status;
    const uint64_t period = 1625u;
    const uint16_t rint0 = 1u << (20 - 16);
    c->dsp_run = 1;
    emu_set_pcm_sink(m, hub_sink_recorder);
    hub_sink_n = 0;
    cobba_serial_select(&c->cobba_regs, 8u, COBBA_AUDIO_EAR);
    cobba_serial_select(&c->cobba_regs, 9u, 0u);
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x22u, 0xc0c8u));
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x21u, 0x0aaau));
    CHECK(dsp54_serial_rx_enabled(c->dsp, 0));
    codec_tick(c, &svc, 10u);
    if (!enabled) {
        codec_tick(c, &svc, period);
        dsp54_status(c->dsp, &status);
        CHECK(!c->sem.cobba_cb_next && !c->sem.cobba_loopback_echo_cycle);
        CHECK(!(status.ifr & rint0) && !hub_sink_n);
        CHECK(c54x_port_read(c, 0x27u) == 0u);
        mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
        return;
    }

    CHECK(c54x_port_read(c, 0x21u) == 0u);
    CHECK(c->sem.cobba_cb_next == period);
    CHECK(c->sem.cobba_loopback_echo_cycle == 10u);
    CHECK(dsp54_serial_rx_word(c->dsp, 0) == 0x0aaau);
    codec_tick(c, &svc, period - 1u);
    dsp54_status(c->dsp, &status);
    CHECK(!(status.ifr & rint0) && !hub_sink_n);
    codec_tick(c, &svc, period);
    dsp54_status(c->dsp, &status);
    CHECK((status.ifr & rint0) && hub_sink_n == 1u);
    CHECK(m->audio_last_codec_cyc == period && c->sem.cobba_cb_next == 2u * period);
    dsp54_interrupt_clear(c->dsp, 20);
    codec_tick(c, &svc, period);
    dsp54_status(c->dsp, &status);
    CHECK(!(status.ifr & rint0) && hub_sink_n == 1u);

    /* A late service reports the original edge once, then rejoins the
     * free-running grid. A held DXR is still one sample per frame. */
    codec_tick(c, &svc, 4u * period + 1u);
    dsp54_status(c->dsp, &status);
    CHECK((status.ifr & rint0) && hub_sink_n == 2u);
    CHECK(hub_sink_samples[0] == hub_sink_samples[1]);
    CHECK(m->audio_last_codec_cyc == 2u * period && c->sem.cobba_cb_next == 5u * period);
    dsp54_interrupt_clear(c->dsp, 20);
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x22u, 0xc008u));
    codec_tick(c, &svc, 5u * period);
    dsp54_status(c->dsp, &status);
    CHECK(!c->sem.cobba_cb_next && !(status.ifr & rint0) && hub_sink_n == 2u);
    codec_tick(c, &svc, 2000010u);
    CHECK(!c->sem.cobba_loopback_done);
    codec_tick(c, &svc, 2000011u);
    CHECK(c->sem.cobba_loopback_done);
    CHECK(dsp54_fixture_guest_store(c->dsp, 0x22u, 0xc0c8u));
    codec_tick(c, &svc, 2000012u);
    CHECK(c->sem.cobba_cb_next == (2000012u / period + 1u) * period);

    if (record) {
        CHECK(m->pcm_rate == DCT3_CODEC_HZ);
        CHECK(dsp_domain_set_codec_playback(&mach, timed_pcm_record, timed_pcm_commit));
        const uint64_t edge = c->sem.cobba_cb_next;
        codec_tick(c, &svc, edge);
        CHECK(timed_pcm_n == 1u && timed_pcm_cycle == edge);
        CHECK(timed_pcm_rate == DCT3_CODEC_HZ && timed_pcm_sample == hub_sink_samples[0]);
        CHECK(hub_sink_n == 2u);
        dsp_domain_detach(&mach);

        int16_t samples[4] = {0};
        CHECK(fflush(NULL) == 0);
        CHECK(read(fd, samples, sizeof samples) == 3 * (ssize_t)sizeof(int16_t));
        CHECK(samples[0] == hub_sink_samples[0]);
        CHECK(samples[1] == samples[0] && samples[2] == samples[0]);
        close(fd);
        unlink(path);
        char sidecar[sizeof path + 4];
        snprintf(sidecar, sizeof sidecar, "%s.ch0", path);
        CHECK(access(sidecar, F_OK) != 0);
    }
    mad2_dsp_backend_destroy(m, mad2_active_dsp(m));
}

static void test_hub_pcm_external_buzzer(void)
{
    Dct3Machine mach = {0};
    Mad2 *m = &mach.mad2;
    emu_set_pcm_sink(m, hub_sink_recorder);
    emu_set_buzzer_sink(m, hub_buzzer_control);
    m->buzz_div = 9856;
    m->buzz_on = 1;
    hub_sink_n = 0;
    emu_audio_deliver_codec_frame(m, 1625u, 1234);
    CHECK(hub_sink_n == 1u && hub_sink_samples[0] == 1234);
    CHECK(m->audio_last_codec_cyc == 1625u);
}

/* Bench-controlled execution of the ROM6 speech post-filter (0xC6B2)
 * matches this core word-exact, so the ROM6 chain's negated DXR
 * presentation is firmware behaviour. The hub inverts it back for the
 * selected ROM6 image only; both expose physical13-bit words as host S16. */
static int16_t ear_output;

static void record_ear_output(int16_t ear, int16_t handsfree)
{
    ear_output = ear;
    CHECK(handsfree == 0);
}

static void test_hub_pcm_presentation_polarity(void)
{
    {
        Dct3Machine mach;
        setenv("DSP54_COSIM", "1", 1);
        machine_init(&mach, &model_3310);
        Mad2 *m = &mach.mad2;
        Dsp54BridgeCtx *c = (Dsp54BridgeCtx *)m->dsp_backend;
        CHECK(c != NULL);
        c->selected_image_protocol = (uint8_t)DSP54_RF_PROTOCOL_ROM6;
        c->selected_image_protocol_valid = 1u;
        cobba_serial_select(&c->cobba_regs, 8u, COBBA_AUDIO_EAR);
        cobba_serial_select(&c->cobba_regs, 9u, 0u); /* 0 dB isolates polarity. */
        m->pcm_sink = hub_sink_recorder;
        hub_sink_n = 0;
        m->rtc_mono = 4875u;
        dsp54_codec_output(dsp54_bridge_codec_port(c), 0x0234u, 1625u);
        dsp54_codec_output(dsp54_bridge_codec_port(c), 0xf000u, 3250u);
        CHECK(hub_sink_n == 2u);
        CHECK(m->audio_last_codec_cyc == 3250u && m->rtc_mono == 4875u);
        CHECK(hub_sink_samples[0] == (int16_t)-0x11a0);
        CHECK(hub_sink_samples[1] == INT16_MAX);
    }
    {
        Dct3Machine mach;
        setenv("DSP54_COSIM", "1", 1);
        machine_init(&mach, &model_5110);
        Mad2 *m = &mach.mad2;
        Dsp54BridgeCtx *c = (Dsp54BridgeCtx *)m->dsp_backend;
        CHECK(c != NULL);
        cobba_serial_select(&c->cobba_regs, 9u, 0u);
        m->pcm_sink = hub_sink_recorder;
        /* The NSE-1 earpiece is silent until COBBA drives EAR. */
        cobba_serial_select(&c->cobba_regs, 8u, 0u);
        hub_sink_n = 0;
        dsp54_codec_output(dsp54_bridge_codec_port(c), 0x0234u, 0);
        CHECK(hub_sink_n == 1u && hub_sink_samples[0] == 0);
        cobba_serial_select(&c->cobba_regs, 8u, COBBA_AUDIO_EAR);
        hub_sink_n = 0;
        dsp54_codec_output(dsp54_bridge_codec_port(c), 0x0234u, 0);
        dsp54_codec_output(dsp54_bridge_codec_port(c), 0xf000u, 0);
        CHECK(hub_sink_n == 2u);
        CHECK(hub_sink_samples[0] == (int16_t)0x11a0);
        CHECK(hub_sink_samples[1] == INT16_MIN);
        /* The physical earpiece remains observable without a host PCM
         * sink or a diagnostic file. No mixer sample may be duplicated. */
        emu_set_pcm_sink(m, NULL);
        emu_set_codec_output_sink(m, record_ear_output);
        dsp54_codec_output(dsp54_bridge_codec_port(c), 0x0234u, 0);
        CHECK(ear_output == 0x11a0 && hub_sink_n == 2u);
        emu_set_codec_output_sink(m, NULL);
        emu_set_pcm_sink(m, hub_sink_recorder);
        /* Independent rounded ideal amplitudes for a 16000-unit input at
         * 0, -2, ... -30 dB. Exercise the serial commit -> actual sink,
         * including both signs and unrelated high register bits. */
        static const int16_t ideal[16] = {
            16000, 12709, 10095, 8019, 6370, 5060, 4019, 3192,
            2536, 2014, 1600, 1271, 1010, 802, 637, 506
        };
        for (unsigned code = 0; code < 16u; ++code) {
            CHECK(cobba_audio_ear_gain_db((uint16_t)code) == 6 - 2*(int)code);
            CHECK(cobba_audio_ear_gain_db((uint16_t)code) -
                  COBBA_AUDIO_EAR_HOST_FS_DB == -2*(int)code);
            cobba_serial_select(&c->cobba_regs, 9u, (uint16_t)(0x9b0u | code));
            hub_sink_n = 0;
            dsp54_codec_output(dsp54_bridge_codec_port(c), 2000u, 0);
            dsp54_codec_output(dsp54_bridge_codec_port(c), (uint16_t)-2000, 0);
            CHECK(hub_sink_n == 2u);
            CHECK(abs(hub_sink_samples[0] - ideal[code]) <= 1);
            CHECK(hub_sink_samples[0] == -hub_sink_samples[1]);
            CHECK(cobba_audio_ear_sample(0, code) == 0);
            CHECK(cobba_audio_ear_sample(INT16_MIN, code) <= 0);
            CHECK(cobba_audio_ear_sample(INT16_MAX, code) >= 0);
            /* Every physical DAC word stays ordered and within the
             * normalized host range, including the two FS endpoints. */
            int previous = INT16_MIN;
            for (int word = -4096; word <= 4095; ++word) {
                int input = cobba_audio_dac_sample((uint16_t)word);
                int output = cobba_audio_ear_sample((int16_t)input, code);
                CHECK(output >= previous);
                CHECK(abs(output) <= abs(input));
                if (code == 0u) CHECK(output == input);
                previous = output;
            }
        }
    }
}
