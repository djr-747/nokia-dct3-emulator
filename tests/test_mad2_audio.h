// --- Audio: unified buzzer -> PCM mixer (emu_audio.c) -----------------------
// Capture sink: count total + non-zero (tone) samples and the first tone index.
static long  g_au_total, g_au_tone, g_au_first = -1;
static void au_sink(struct Mad2* m, int ch, int16_t s) {
    (void)m;
    if (ch != 1) return;
    if (s != 0 && g_au_first < 0) g_au_first = g_au_total;
    if (s != 0) g_au_tone++;
    g_au_total++;
}
static unsigned separate_codec_count, separate_side_count, separate_side_nonzero;
static int separate_codec_changed;
static unsigned separate_control_count;
static uint16_t separate_control_divider;
static uint8_t separate_control_on;
static void separate_buzzer_control(uint64_t cycle, uint16_t divider, uint8_t enabled)
{
    (void)cycle;
    ++separate_control_count;
    separate_control_divider = divider;
    separate_control_on = enabled;
}
static void separate_buzzer_sink(Mad2 *m, int channel, int16_t sample)
{
    (void)m;
    if (channel == 1) {
        ++separate_codec_count;
        separate_codec_changed |= sample != 1234;
    } else if (channel == 2) {
        ++separate_side_count;
        separate_side_nonzero += sample != 0;
    }
}
static void test_independent_buzzer(void)
{
    machine_fixture();
    Mad2 *m = &g_mach.mad2;
    emu_set_audio_sink(m, separate_buzzer_sink);
    emu_set_buzzer_sink(m, separate_buzzer_control);
    separate_codec_count = separate_side_count = separate_side_nonzero = 0;
    separate_control_count = 0;
    separate_codec_changed = 0;
    mad2_write(&g_mach, 0, MMIO_BASE + 0x1C, 2, 9856);
    mad2_write(&g_mach, 0, MMIO_BASE + 0x15, 1, 0x20);
    for (unsigned i = 1; i <= 1000; ++i) {
        m->rtc_mono = i * 1625u;
        emu_audio_mix_codec_frame(m, m->rtc_mono, 8000, 1234);
        emu_audio_render(m, machine_active_dsp(&g_mach));
    }
    CHECK_EQ("separate buzzer preserves every codec sample", separate_codec_count, 1000);
    CHECK_EQ("separate buzzer never adds to codec words", separate_codec_changed, 0);
    CHECK_EQ("separate buzzer does not use the RF PCM sideband", separate_side_count, 0);
    CHECK("separate buzzer publishes control writes", separate_control_count >= 2);
    CHECK_EQ("separate buzzer control retains divider", separate_control_divider, 9856);
    CHECK_EQ("separate buzzer control retains enable", separate_control_on, 1);
    CHECK_EQ("separate buzzer preserves the codec rate", (unsigned)m->pcm_rate, 8000);
    CHECK_EQ("separate buzzer does not rewrite divider", m->buzz_div, 9856);
    emu_set_buzzer_sink(m, NULL);
}
static void test_audio_mixer(void) {
    printf("[audio] unified buzzer -> PCM mixer (sample-accurate onset)\n");
    fixture();
    g_m.pcm_sink = au_sink;
    g_au_total = g_au_tone = 0; g_au_first = -1;

    // A ~30 ms chirp at divider 13000 (freq = 13 MHz / 13000 = 1 kHz). Timeline in rtc_mono
    // cycles (13 MHz): boot to 100k, divider set, buzzer ON, +390k cyc (30 ms) ON, then OFF.
    // The mixer streams CONSTANTLY (idle = silence samples), so the pre-ON span is zeros.
    const uint64_t ARM = 13000000ull, CODEC = EMU_AUDIO_HZ;   // mixer renders at 48 kHz
    g_m.rtc_mono = 100000;
    mad2_write(&g_tm, 0, MMIO_BASE + 0x1C, 2, 13000);   // divider (word write) -> 1 kHz
    mad2_write(&g_tm, 0, MMIO_BASE + 0x15, 1, 0x20);    // PUP bit5 = buzzer ON (stamps onset here)
    CHECK_EQ("no tone emitted before the ON edge", g_au_tone, 0);
    long onset_expect = g_au_total;                    // stream position at the ON write

    uint64_t on_cyc = 390000;                          // ~30 ms
    g_m.rtc_mono += on_cyc;
    mad2_write(&g_tm, 0, MMIO_BASE + 0x15, 1, 0x00);    // OFF -> flushes the exact ON span as PCM
    long want = (long)((on_cyc * CODEC) / ARM);        // 1440 samples @48k
    long span = g_au_total - onset_expect;             // stream positions are exact (constant stream)
    CHECK("ON span matches duration on the stream grid (+/-1)",
          span >= want - 1 && span <= want + 1);
    // The low-passed square crosses zero, so count nonzero loosely: most of the span voiced.
    CHECK("waveform present for most of the ON span", g_au_tone > want / 2);
    CHECK("onset lands exactly at the ON-write stream position", g_au_first == onset_expect);

    // The stream keeps flowing after the OFF edge (constant stream, no stop): a short
    // release ramp (<= ~64 samples, the anti-click envelope ring-down) then pure silence.
    g_m.rtc_mono += 400000;
    long tone_before = g_au_tone, total_before = g_au_total;
    emu_audio_render(&g_m, mad2_active_dsp(&g_m));
    CHECK("post-OFF: only the release ramp is non-silent (<= 70 samples)",
          g_au_tone - tone_before >= 1 && g_au_tone - tone_before <= 70);
    CHECK("stream continues (silence) after the tone", g_au_total > total_before);

    // REGRESSION (buzzer permanently muted once the DSP codec speaks): the first
    // ch1 codec sample of a cosim session — DSP boot self-test loopback, long
    // before any keypress — latches pcm_codec_seen. The HLE *tone* still stands
    // down under codec ownership (cosim plays tones via the codec DXR; doubling
    // must be avoided), but the *buzzer* keeps mixing — at codec frame cadence,
    // saturating-added into each captured ch1 frame (see pcm_capture_codec_frame).
    // A mixer-grid 48 kHz render post-latch would play ~6x slow and flood the
    // ring, so the buzzer rides the 8 kHz codec frames instead.
    fixture();
    g_m.pcm_sink = au_sink;
    g_au_total = g_au_tone = 0; g_au_first = -1;
    // Pre-codec baseline: a 30 ms chirp emits voiced ch1 samples.
    g_m.rtc_mono = 100000;
    mad2_write(&g_tm, 0, MMIO_BASE + 0x1C, 2, 13000);   // divider -> 1 kHz
    mad2_write(&g_tm, 0, MMIO_BASE + 0x15, 1, 0x20);     // ON
    g_m.rtc_mono += 390000;
    mad2_write(&g_tm, 0, MMIO_BASE + 0x15, 1, 0x00);     // OFF
    CHECK("pre-codec buzz emits voiced ch1 samples", g_au_tone > 0);
    // First codec frame of the session via the production path (c54x DXR tap):
    // latches codec ownership. Silent frame, so any later nonzero is the buzz.
    long latched_base = g_au_total;
    pcm_capture_codec_frame(&g_m, 0x21u, 0, g_m.rtc_mono, DCT3_CODEC_HZ);
    CHECK_EQ("codec frame reaches the ch1 sink", g_au_total, latched_base + 1);
    // Buzz again with the codec streaming: 240 silent 8 kHz frames across a
    // 30 ms ON span (13 MHz / 8000 Hz = 1625 cycles/frame).
    g_au_tone = 0;
    mad2_write(&g_tm, 0, MMIO_BASE + 0x1C, 2, 13000);
    mad2_write(&g_tm, 0, MMIO_BASE + 0x15, 1, 0x20);     // ON
    for (int i = 0; i < 240; i++) {
        g_m.rtc_mono += 1625;
        pcm_capture_codec_frame(&g_m, 0x21u, 0, g_m.rtc_mono, DCT3_CODEC_HZ);
    }
    mad2_write(&g_tm, 0, MMIO_BASE + 0x15, 1, 0x00);     // OFF
    CHECK("post-codec buzz still mixes into codec frames", g_au_tone > 120);
    // Buzz OFF + codec still streaming: frames return to silence (no stuck
    // voice). Drain the short release ring-down first, then assert pure silence.
    for (int i = 0; i < 32; i++) {
        g_m.rtc_mono += 1625;
        pcm_capture_codec_frame(&g_m, 0x21u, 0, g_m.rtc_mono, DCT3_CODEC_HZ);
    }
    g_au_tone = 0; long silent_base = g_au_total;
    for (int i = 0; i < 80; i++) {
        g_m.rtc_mono += 1625;
        pcm_capture_codec_frame(&g_m, 0x21u, 0, g_m.rtc_mono, DCT3_CODEC_HZ);
    }
    CHECK_EQ("buzz-off codec frames are silent again", g_au_tone, 0);
    CHECK_EQ("codec stream keeps flowing while buzz is off", g_au_total - silent_base, 80);

    // STALE CARRIER (live failure: ring/composer on idle DSP — standby delivers no
    // codec frames, so the buzz had no carrier and stayed silent despite BZ lit).
    // With the frame clock gated off, the mixer must drive the 8 kHz voice itself.
    g_au_tone = 0; long stale_base = g_au_total;
    mad2_write(&g_tm, 0, MMIO_BASE + 0x1C, 2, 13000);
    mad2_write(&g_tm, 0, MMIO_BASE + 0x15, 1, 0x20);     // ON (no frames flow)
    g_m.rtc_mono += 1625u * 240u;                        // 30 ms standby, no capture
    emu_audio_render(&g_m, mad2_active_dsp(&g_m));
    mad2_write(&g_tm, 0, MMIO_BASE + 0x15, 1, 0x00);     // OFF
    // 30 ms at codec cadence = 240 samples (a 48 kHz mixer-grid render would emit
    // 1440 and play ~6x slow — the count pins the cadence, not just presence).
    CHECK_EQ("stale carrier: 8 kHz buzz with no codec frames", g_au_total - stale_base, 240);
    CHECK("stale buzz is voiced", g_au_tone > 120);
    // Release ring-down through flowing frames again, then silence (as before).
    for (int i = 0; i < 32; i++) {
        g_m.rtc_mono += 1625;
        pcm_capture_codec_frame(&g_m, 0x21u, 0, g_m.rtc_mono, DCT3_CODEC_HZ);
    }
    // HLE tone stands down under codec ownership (no double beep): tone regs
    // set + silent codec frames -> still silence.
    g_m.mem[DCT3_TONE_AMP]      = 0x00; g_m.mem[DCT3_TONE_AMP + 1]  = 0x40;
    g_m.mem[DCT3_TONE_OSC1]     = 0x0E; g_m.mem[DCT3_TONE_OSC1 + 1] = 0x10;
    g_au_tone = 0;
    for (int i = 0; i < 80; i++) {
        g_m.rtc_mono += 1625;
        pcm_capture_codec_frame(&g_m, 0x21u, 0, g_m.rtc_mono, DCT3_CODEC_HZ);
    }
    CHECK_EQ("HLE tone stood down while codec owns the sink", g_au_tone, 0);

    // DSP HLE tone producer: writing the COBBA tone registers (amp + osc1 freq in RAM)
    // makes the mixer synthesize a sine into the same PCM stream — the keypad beep the GUI
    // previously had no voice for. 900 Hz = reg 0x0E10 (1/4-Hz units) at amp != 0.
    fixture();
    g_m.pcm_sink = au_sink;
    g_au_total = g_au_tone = 0; g_au_first = -1;
    g_m.mem[DCT3_TONE_AMP]      = 0x00; g_m.mem[DCT3_TONE_AMP + 1]  = 0x40;  // amp != 0 (BE)
    g_m.mem[DCT3_TONE_OSC1]     = 0x0E; g_m.mem[DCT3_TONE_OSC1 + 1] = 0x10;  // 0x0E10 -> 900 Hz
    g_m.rtc_mono = 100000;
    emu_audio_render(&g_m, mad2_active_dsp(&g_m));                            // sync cursor (no output yet)
    long tone_total0 = g_au_total;
    g_m.rtc_mono += 390000;                            // ~30 ms of tone
    emu_audio_render(&g_m, mad2_active_dsp(&g_m));
    long want_tone = (long)((390000ull * (uint64_t)EMU_AUDIO_HZ) / 13000000ull);
    CHECK("HLE tone emits PCM for the tone duration",
          g_au_total - tone_total0 >= want_tone - 2 && g_au_total - tone_total0 <= want_tone + 2);
    CHECK("HLE tone is a non-trivial waveform (not all zero)", g_au_tone > 0);

    // Amplitude gate: amp == 0 -> the stream is pure silence (samples flow, all zero).
    fixture();
    g_m.pcm_sink = au_sink;
    g_au_total = g_au_tone = 0; g_au_first = -1;
    g_m.mem[DCT3_TONE_OSC1] = 0x0E; g_m.mem[DCT3_TONE_OSC1 + 1] = 0x10;      // freq set, amp = 0
    g_m.rtc_mono = 100000; emu_audio_render(&g_m, mad2_active_dsp(&g_m));
    g_m.rtc_mono += 390000; emu_audio_render(&g_m, mad2_active_dsp(&g_m));
    CHECK_EQ("HLE tone gated off when amplitude == 0 (silence only)", g_au_tone, 0);
    CHECK("constant stream still flows while gated", g_au_total > 0);
}
