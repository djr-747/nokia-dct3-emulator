/* Physical COBBA serial audio format and receive-transfer contracts. */
#include "hw/cobba/cobba_audio.h"

/* ---- COBBA microphone ADC format ------------------------------------ */

static void test_codec_adc_word(void)
{
    /* NSE-1 System Module p3-32 and NHM-5NX Fig16: PCM has payload
     * bits12..0, sign-extended through15..13. The 12-bit parallel RFI
     * bus is a separate interface; firmware's LD shift is not its width. */
    CHECK(mad2_dsp_c54x_test_codec_adc_word(32767) == 0x0fffu);
    CHECK(mad2_dsp_c54x_test_codec_adc_word(-32768) == 0xf000u);
    CHECK(mad2_dsp_c54x_test_codec_adc_word(12000) == 0x05dcu);
    CHECK(mad2_dsp_c54x_test_codec_adc_word(-12000) == 0xfa24u);
    CHECK(mad2_dsp_c54x_test_codec_adc_word(0) == 0u);
    /* Every physical code survives host presentation and a new ADC
     * conversion exactly, including both signed full-scale endpoints. */
    for (int code = -4096; code <= 4095; ++code) {
        int16_t host = cobba_audio_dac_sample((uint16_t)code);
        CHECK(host == code * 8);
        CHECK(mad2_dsp_c54x_test_codec_adc_word(host) == (uint16_t)code);
    }
    /* Quantization discards at most the host's three extra precision bits. */
    for (int host = -32768; host <= 32767; ++host) {
        uint16_t word = mad2_dsp_c54x_test_codec_adc_word((int16_t)host);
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
    CHECK(mad2_dsp_c54x_test_codec_frame_rx_word(0, 0) == 0u);
    CHECK(mad2_dsp_c54x_test_codec_frame_rx_word(0, 12000) == 0u);
    CHECK(mad2_dsp_c54x_test_codec_frame_rx_word(1, 12000) == 0x05dcu);
    CHECK(mad2_dsp_c54x_test_codec_frame_rx_word(1, -12000) == 0xfa24u);
    CHECK(mad2_dsp_c54x_test_codec_frame_rx_word(1, 0) == 0u);
}

static int16_t hub_sink_samples[4];
static unsigned hub_sink_n;
static void hub_sink_recorder(Mad2 *m, int ch, int16_t sample)
{
    (void)m;
    if (ch == 1 && hub_sink_n < 4u)
        hub_sink_samples[hub_sink_n++] = sample;
}

/* Bench-controlled execution of the ROM6 speech post-filter (0xC6B2)
 * matches this core word-exact, so the ROM6 chain's negated DXR
 * presentation is firmware behaviour. The hub inverts it back for the
 * selected ROM6 image only; both expose physical13-bit words as host S16. */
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
        cobba_serial_select(&c->cobba_regs, 9u, 0u); /* 0 dB isolates polarity. */
        m->pcm_sink = hub_sink_recorder;
        hub_sink_n = 0;
        c54x_hub_pcm_capture(c, 0, 0x0234u, 0, DCT3_CODEC_HZ);
        c54x_hub_pcm_capture(c, 0, 0xf000u, 0, DCT3_CODEC_HZ);
        CHECK(hub_sink_n == 2u);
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
        hub_sink_n = 0;
        c54x_hub_pcm_capture(c, 0, 0x0234u, 0, DCT3_CODEC_HZ);
        c54x_hub_pcm_capture(c, 0, 0xf000u, 0, DCT3_CODEC_HZ);
        CHECK(hub_sink_n == 2u);
        CHECK(hub_sink_samples[0] == (int16_t)0x11a0);
        CHECK(hub_sink_samples[1] == INT16_MIN);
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
            c54x_hub_pcm_capture(c, 0, 2000u, 0, DCT3_CODEC_HZ);
            c54x_hub_pcm_capture(c, 0, (uint16_t)-2000, 0, DCT3_CODEC_HZ);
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
