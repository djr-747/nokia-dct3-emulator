// Unified audio mixer (refactor Phase 11, home src/host since 10.15) — buzzer +
// DSP HLE tone -> the shared pcm_sink PCM stream.
//
// THE PROBLEM this solves: the audio voices used to be synthesized inside each frontend
// by POLLING device/RAM state at frame cadence (SDL ~21 ms audio callback, web ~16.7 ms
// rAF), and each frontend did it DIFFERENTLY — the SDL GUI had only the PWM buzzer (as a
// device-clock square), the web page had the buzzer AND a pair of Web Audio sine
// oscillators for the DSP tone (keypad beep / DTMF), read from the COBBA tone registers.
// So the GUI had no keypad beep at all on non-cosim models, and a short buzzer chirp that
// enabled+disabled inside one frame-burst was rendered late, softly, or missed entirely.
//
// THE FIX: render every voice into PCM at EMULATED-TIME resolution, in ONE shared place.
// The buzzer onset is sample-accurate because emu_audio_render() is called at the TOP of
// every buzzer register write (before the state mutates), flushing the stream up to that
// exact rtc_mono at the old state; the DSP HLE tone is polled at the per-frame flush (a beep
// spans many frames, so frame-granular onset is inaudible). Both voices are mixed and
// delivered on the SAME pcm_sink channel the 5110 DSP codec uses — so every frontend plays
// ONE PCM stream and never branches on DSP type or model.
//
// VOICE OWNERSHIP: the buzzer is a MAD2 ASIC peripheral (PWM, I/O 0x15) and is synthesized
// HERE. The tone is a DSP function, so its HPI-register logic lives in the DSP layer, not
// here: the active DSP backend's DspOps.hle_tone reports the commanded frequencies (the HLE
// backends read the COBBA regs; the cosim backend leaves hle_tone NULL and plays the tone
// itself through the codec DXR tap). The mixer only asks "what tone?" and renders+mixes it.
// MIXING RULE once the real codec owns ch1 (pcm_codec_seen, latched by the DXR tap on the
// first codec frame): the HLE *tone* stands down — the codec already plays it, so a cosim
// run is never doubled — but the *buzzer* keeps mixing, at codec frame cadence,
// saturating-added into each captured ch1 frame (emu_audio_buzz_codec_step, called from
// pcm_capture_codec_frame). The two mix on real hardware too (ringer + earpiece). Optional
// nearby-speaker RF pickup is rendered independently on host-only ch2, including
// registration intervals with no codec PCM.
//
// Clocked off rtc_mono (the 13 MHz monotonic cycle accumulator) at EMU_AUDIO_HZ. No-op
// when pcm_sink is NULL, so headless boots (make guard / make test) stay byte-identical.

#include "hw/mad2/mad2.h"
#include "hw/mad2/mmio.h"
#include "hw/cobba/cobba_audio.h"
#include "host/audio.h"
#include "machine/machine.h"  // machine_from_mad2 + flipped (ctx,svc) dispatch (10C)

#include <string.h>

int emu_led_bits(Dct3Machine *mach)
{
    Mad2 *m = &mach->mad2;
    const LedSpec *led = m->model ? &m->model->led : NULL;
    if (!led || !led->cobba_lcd_mask)
        return (m->led_lcd ? 1 : 0) | (m->led_kbd ? 2 : 0);

    const DspOps *dsp = machine_active_dsp(mach);
    const void *ctx = dsp ? machine_dsp_ctx(m, dsp) : NULL;
    const uint8_t pins = ctx && dsp->cobba_pdata ? dsp->cobba_pdata(ctx) : 0;
    return (pins & led->cobba_lcd_mask ? 1 : 0) |
           (pins & led->cobba_kbd_mask ? 2 : 0);
}

// Buzzer square-wave amplitude (matches the legacy frontend synth level; below full-scale
// so the buzzer + tone sum without clipping: 8000 + 2*2600 = 13200 < 32767).
#define EMU_BUZZ_AMP  8000

// Buzzer tone-shaping low-pass coefficient (Q8, one-pole y += a*(x-y), two cascaded stages).
// a=96/256 -> fc ~= 3.6 kHz per stage at EMU_AUDIO_HZ (~12 dB/oct combined). Models the piezo
// disc + case grille rolling off the PWM square's high harmonics: ringtone fundamentals
// (<= ~2 kHz) pass intact, the hard edges round off — the real phone never sounded like a
// mathematically perfect square.
#define EMU_BUZZ_LP_A 96
// Same two stages re-tuned for codec frame cadence (DCT3_CODEC_HZ = 8 kHz): the 48 kHz
// coefficient would put the cutoff (~600 Hz) under ringtone fundamentals at an 8 kHz
// sample rate, so the frame-cadence voice uses this lighter coefficient — fundamentals
// pass nearly intact while the square's hard edges still round off.
#define EMU_BUZZ_LP_A_CODEC 192
// Envelope slew matched to the mixer grid: EMU_ENV_STEP/sample at 48 kHz is a full swing
// in 64 samples (~1.3 ms); the same slew at codec frame cadence is ~24/frame.
#define EMU_ENV_STEP_CODEC 24
// Stale-carrier threshold: codec frames older than this many frame periods mean the
// frame clock is gated off (idle DSP), so the mixer drives the 8 kHz buzz voice
// itself. 32 frames (~4 ms) is far past any single-skipped-edge jitter, far below
// any human-noticeable ring onset.
#define EMU_CODEC_STALE_FRAMES 32
// DSP HLE tone amplitude PER oscillator (~0.08 full-scale, matching the web sine gain).
#define EMU_TONE_AMP  2600

/* One transitional container recovery for this module; keep callers on the
 * local helper so adding host voices does not spread the compatibility seam. */
static Dct3Machine *emu_audio_machine(Mad2 *m)
{
    return machine_from_mad2(m);
}

bool emu_audio_cobba_mic_connected(Mad2 *m, uint16_t control, uint16_t gain, uint16_t pdata)
{
    Dct3Machine *mach = emu_audio_machine(m);
    const Dct3AudioConnector connector = machine_audio_connector(mach);
    if (connector == DCT3_AUDIO_CONNECTOR_NPM5_HEADSET) {
        // MA4 audio diagram: MBIAS supplies MIC2. XMIC feeds MIC1 and MIC3
        // and the headset microphone draws its bias from AUXOUT.
        const unsigned mic = (gain >> 10) & 3u;
        if (mic == 2u)
            return (control & COBBA_AUDIO_MBIAS) != 0;
        return mic != 0u && machine_audio_accessory(mach) == DCT3_ACCESSORY_HEADSET &&
               (control & (COBBA_AUDIO_AUX_1V5 | COBBA_AUDIO_AUX_2V1));
    }
    if (connector == DCT3_AUDIO_CONNECTOR_NSE6_HEADSET) {
        const unsigned mic = (gain >> 10) & 3u;
        if (mic == 2u) {
            // US8 sheets A3-7/8: MAD2 MCUGenOut5 drives MICBIAS via
            // R267 to V250 from the dedicated MCU output latch.
            return m->mem &&
                (m->mem[(MMIO_BASE + IO_PUP_GENOUT) & m->mem_mask] & 0x20u);
        }
        return mic == 3u && machine_audio_accessory(mach) == DCT3_ACCESSORY_HEADSET &&
               (control & (COBBA_AUDIO_AUX_1V5 | COBBA_AUDIO_AUX_2V1));
    }
    if (connector == DCT3_AUDIO_CONNECTOR_NSE5_SYSTEM ||
        connector == DCT3_AUDIO_CONNECTOR_MAD2WD1_SYSTEM) {
        const unsigned mic = (gain >> 10) & 3u;
        if (mic == 2u)
            return (control & COBBA_AUDIO_MBIAS) != 0;
        if (mic == 0u)
            return false;

        // Both MIC1 and MIC3 couple to XMIC. The headset hook loads XEAR
        // and leaves the microphone connected.
        const Dct3AudioAccessory accessory = machine_audio_accessory(mach);
        const bool mad2wd1 = connector == DCT3_AUDIO_CONNECTOR_MAD2WD1_SYSTEM;
        if (accessory == DCT3_ACCESSORY_HEADSET)
            return (control & (COBBA_AUDIO_AUX_1V5 | COBBA_AUDIO_AUX_2V1)) &&
                   (!mad2wd1 || mad2wd1_pd2_high(m->mem, m->mem_mask));
        if (mad2wd1)
            return accessory == DCT3_ACCESSORY_HANDSFREE &&
                   m->ccont.charger_present && mad2wd1_pd2_high(m->mem, m->mem_mask);
        return accessory == DCT3_ACCESSORY_HANDSFREE && (pdata & NSE5_HFU1_UNMUTE);
    }
    if (dct3_audio_connector_is_rm7_janette(connector)) {
        const unsigned mic = (gain >> 10) & 3u;
        if (mic == 2u)
            return (pdata & GENIO_JANETTE_MIC2_BIAS) != 0;
        if (mic == 0u)
            return false;
        if (m->audio_accessory == DCT3_ACCESSORY_HANDSFREE_EXTERNAL_MIC)
            return m->ccont.charger_present;
        // MIC1 and MIC3 reach the same XMIC pair. The closed hook shorts it.
        return m->audio_accessory == DCT3_ACCESSORY_HEADSET &&
            ((control & (COBBA_AUDIO_AUX_1V5 | COBBA_AUDIO_AUX_2V1)) ||
             machine_genio_janette_button_bias(mach)) &&
            !(pdata & GENIO_JANETTE_AUXOUT_PULLDOWN);
    }
    if (!dct3_audio_connector_is_janette(connector))
        return true;

    // Janette uses MIC1 for powered handsfree with HFM-8, MIC2 for internal
    // audio, and MIC3 for HDC-5.
    switch ((gain >> 10) & 3u) {
    case 1:
        return machine_audio_accessory(emu_audio_machine(m)) == DCT3_ACCESSORY_HANDSFREE_EXTERNAL_MIC &&
               m->ccont.charger_present;
    case 2:
        // UB4 V09 and V12 feed V101 from PData3 via R107. The optional
        // R113 link from the codec's MBIAS pin is not populated.
        if (connector == DCT3_AUDIO_CONNECTOR_NHM5_JANETTE)
            return (pdata & NHM5_MIC2_BIAS) != 0;
        return (control & COBBA_AUDIO_MBIAS) != 0;
    case 3:
        // Pressing the HDC-5 hook shorts its microphone.
        return m->audio_accessory == DCT3_ACCESSORY_HEADSET &&
            (connector == DCT3_AUDIO_CONNECTOR_NHM5_JANETTE
                ? machine_nhm5_headset_bias_mv(emu_audio_machine(m), control, pdata) != 0
                : (control & COBBA_AUDIO_AUX_2V1) != 0);
    default:
        return false;
    }
}

static bool external_speaker_connected(Dct3Machine *mach, Dct3AudioConnector connector, uint16_t pdata)
{
    Mad2 *m = &mach->mad2;
    const Dct3AudioAccessory accessory = machine_audio_accessory(mach);
    if (accessory == DCT3_ACCESSORY_HEADSET)
        return true;
    if (connector == DCT3_AUDIO_CONNECTOR_NSE6_HEADSET || connector == DCT3_AUDIO_CONNECTOR_NPM5_HEADSET)
        return false;
    // NSE-1 System Module pp. 3-29/30. HF feeds XEAR through a
    // coupling capacitor. The analogue kit loads the same output.
    if (connector == DCT3_AUDIO_CONNECTOR_NSE1_SYSTEM)
        return accessory == DCT3_ACCESSORY_HANDSFREE;
    if (connector == DCT3_AUDIO_CONNECTOR_NSE5_SYSTEM)
        return accessory == DCT3_ACCESSORY_HANDSFREE && (pdata & NSE5_HFU1_UNMUTE);
    if (connector == DCT3_AUDIO_CONNECTOR_MAD2WD1_SYSTEM)
        return accessory == DCT3_ACCESSORY_HANDSFREE &&
               m->ccont.charger_present && mbus_hfu2_speaker_on(&m->mbus);

    // A low XMIC+ control voltage unmutes the powered PPH-1.
    const uint16_t pulldown = dct3_audio_connector_is_rm7_janette(connector)
        ? GENIO_JANETTE_AUXOUT_PULLDOWN : connector == DCT3_AUDIO_CONNECTOR_NHM5_JANETTE
        ? NHM5_AUXOUT_PULLDOWN : NSE8_PPH1_UNMUTE;
    return dct3_audio_accessory_is_handsfree(accessory) && m->ccont.charger_present && (pdata & pulldown);
}

static unsigned cobba_outputs(Dct3Machine *mach, uint16_t control, uint16_t pdata)
{
    const Dct3AudioConnector connector = machine_audio_connector(mach);
    if (connector == DCT3_AUDIO_CONNECTOR_UNMODELED)
        return COBBA_AUDIO_EAR;

    unsigned outputs = control & COBBA_AUDIO_EAR;
    if ((control & COBBA_AUDIO_HF) && external_speaker_connected(mach, connector, pdata))
        outputs |= COBBA_AUDIO_HF;
    return outputs;
}

bool emu_audio_cobba_speaker_connected(Mad2 *m, uint16_t control, uint16_t pdata)
{
    return cobba_outputs(emu_audio_machine(m), control, pdata) != 0;
}

int16_t emu_audio_cobba_output(Mad2 *m, uint16_t control, uint16_t pdata, int16_t sample)
{
    Dct3Machine *mach = emu_audio_machine(m);
    const unsigned outputs = cobba_outputs(mach, control, pdata);
    if (mach->codec_output_sink)
        mach->codec_output_sink((outputs & COBBA_AUDIO_EAR) ? sample : 0,
                                (outputs & COBBA_AUDIO_HF) ? sample : 0);
    return outputs ? sample : 0;
}

void emu_set_codec_output_sink(Mad2 *m, void (*sink)(int16_t, int16_t))
{
    emu_audio_machine(m)->codec_output_sink = sink;
}

void emu_set_buzzer_sink(Mad2 *m, void (*sink)(uint64_t, uint16_t, uint8_t))
{
    emu_audio_machine(m)->buzzer_control_sink = sink;
}

void emu_audio_set_rf_interference(Mad2 *m, uint16_t strength)
{
    if (!m)
        return;
    rf_interference_init(&m->audio_rf_interference, strength);
    memset(&m->audio_rf_emission, 0, sizeof m->audio_rf_emission);
    m->audio_rf_emission_sequence = 0u;
    m->audio_rf_last_cyc = (m->rtc_mono * (uint64_t)EMU_AUDIO_HZ) /
                           DCT3_ARM_HZ;
}

static int emu_audio_rf_tx_active(Mad2 *m, uint64_t sample_cycle)
{
    const CobbaRadio *radio;

    if (!m->audio_rf_interference.strength)
        return 0;
    radio = &emu_audio_machine(m)->cobba_rf.radio;
    if (!radio->emissions.next_sequence)
        return 0;
    while (!m->audio_rf_emission.sequence ||
           sample_cycle >= m->audio_rf_emission.end_cycle) {
        CobbaRfTxEmission next;
        if (m->audio_rf_emission_sequence >=
            radio->emissions.next_sequence)
            break;
        if (!cobba_rf_tx_emission_after(radio,
                                        m->audio_rf_emission_sequence,
                                        &next))
            break;
        m->audio_rf_emission = next;
        m->audio_rf_emission_sequence = next.sequence;
    }
    return m->audio_rf_emission.sequence &&
           sample_cycle >= m->audio_rf_emission.start_cycle &&
           sample_cycle < m->audio_rf_emission.end_cycle;
}

int emu_audio_codec_sample_input(Mad2 *m, uint64_t sample_cycle,
                                  int16_t *sample)
{
    if (!m)
        return 0;
    Dct3AudioInput source = m->pcm_source;
    if (!source)
        return 0;
    int16_t input = 0;
    const uint8_t channel = 1u << 1;
    uint8_t *valid = &m->pcm_source_valid_mask;
    const uint8_t previous = *valid;
    *valid &= (uint8_t)~channel;
    const int result = source(m, 1, sample_cycle, &input);
    if (result == DCT3_PCM_SOURCE_ABSENT) {
        *valid = previous;
        return 0;
    }
    if (result)
        *valid |= channel;
    else
        input = 0;
    m->pcm_source_latch[1] = input;
    if (sample)
        *sample = input;
    return 1;
}

void emu_audio_mix_codec_frame(Mad2 *m, uint64_t cycle, uint32_t rate, int16_t sample)
{
    if (!rate) rate = (uint32_t)DCT3_CODEC_HZ;
    if (!m->pcm_codec_seen) m->pcm_rate = (double)rate;
    m->pcm_codec_seen = 1;
    m->audio_last_codec_cyc = cycle;
    int32_t mixed = (int32_t)sample;
    if (!emu_audio_machine(m)->buzzer_control_sink)
        mixed += emu_audio_buzz_codec_step(m);
    if (mixed > INT16_MAX) mixed = INT16_MAX;
    if (mixed < INT16_MIN) mixed = INT16_MIN;
    emu_audio_pcm_emit(m, 1, (int16_t)mixed, cycle, rate);
}

void emu_audio_pcm_emit(Mad2 *m, int ch, int16_t sample,
                        uint64_t sample_cycle, uint32_t sample_rate_hz)
{
    (void)sample_cycle;
    (void)sample_rate_hz;
    if (!m || !m->pcm_sink)
        return;
    m->pcm_sink(m, ch, sample);
}

static void emu_audio_render_rf_sideband(Mad2 *m, uint64_t target)
{
    uint64_t pos;
    uint64_t count;

    /* emu_audio_render() owns the single sink-availability check. */
    if (!m->audio_rf_interference.strength) {
        m->audio_rf_last_cyc = target;
        return;
    }
    pos = m->audio_rf_last_cyc;
    if (target < pos)
        pos = target;
    if (target <= pos) {
        m->audio_rf_last_cyc = target;
        return;
    }
    count = target - pos;
    if (count > (uint64_t)EMU_AUDIO_HZ)
        count = (uint64_t)EMU_AUDIO_HZ;
    for (uint64_t i = 0u; i < count; ++i) {
        uint64_t cycle = ((pos + i) * (uint64_t)DCT3_ARM_HZ) /
                         (uint64_t)EMU_AUDIO_HZ;
        int16_t side = rf_interference_mix(&m->audio_rf_interference, 0,
                                           emu_audio_rf_tx_active(m, cycle),
                                           EMU_AUDIO_HZ);
        emu_audio_pcm_emit(m, 2, side, cycle, EMU_AUDIO_HZ);
    }
    m->audio_rf_last_cyc = target;
}

// 256-point sine table (int16, ±EMU_TONE_AMP), built once via the Bhaskara I approximation
// sin(x deg) ≈ 4x(180-x) / (40500 - x(180-x)) — accurate to ~0.2%, and no libm dependency
// (emu_audio has none, matching the GUI WSOLA path's libm-free constraint).
static int16_t g_sin[256];
static int     g_sin_ready;
static void emu_sin_init(void) {
    for (int i = 0; i < 256; i++) {
        double d = 360.0 * i / 256.0;                    // phase in degrees
        double s;
        if (d <= 180.0) { double u = d * (180.0 - d);        s =  4.0 * u / (40500.0 - u); }
        else            { double e = d - 180.0, u = e*(180.0-e); s = -4.0 * u / (40500.0 - u); }
        g_sin[i] = (int16_t)(s * EMU_TONE_AMP);
    }
    g_sin_ready = 1;
}

void emu_audio_render(Mad2* m, const DspOps *dsp) {
    // The RF sideband is independent of the primary codec/HLE source and must
    // continue to flush after the real codec takes ownership of ch1.
    if (!m->pcm_sink)
        return;
    {
        uint64_t rf_target = (m->rtc_mono * (uint64_t)EMU_AUDIO_HZ) /
                             DCT3_ARM_HZ;
        emu_audio_render_rf_sideband(m, rf_target);
    }
    if (!m->pcm_codec_seen)
        m->pcm_rate = (double)EMU_AUDIO_HZ;   // publish the HLE rate (codec DXR overrides on takeover)

    // Absolute sample index on the mixer grid at "now". rtc_mono*EMU_AUDIO_HZ stays well
    // within uint64 for any realistic run (hours * 13e6 * 48000 << 2^64).
    uint64_t target = (m->rtc_mono * (uint64_t)EMU_AUDIO_HZ) / DCT3_ARM_HZ;
    uint64_t pos    = m->audio_last_cyc;
    if (target <= pos) { m->audio_last_cyc = target; return; }   // nothing new (or clock rebased back)
    if (m->pcm_codec_seen) {
        // Codec owns ch1 now: a codec-paced 8 kHz stream, so mixer-grid 48 kHz samples
        // here would play ~6x slow and flood the ring. The HLE tone stands down (the
        // codec already plays it). The buzz rides the 8 kHz voice either way: folded
        // into each captured frame (emu_audio_buzz_codec_step) while the codec frame
        // clock runs, or driven by the stale-carrier substitute below when the clock
        // is gated off — idle DSP standby (ring/composer with no TCH) delivers no
        // frames to carry the buzz, and without the substitute the latch would mute
        // it permanently. Both drivers advance the same voice state, so the handoff
        // is continuous; ch1 stays codec-cadence throughout and no consumer changes
        // resampler path. A mixer-grid 48 kHz render here would still play ~6x slow.
        uint64_t fper = (uint64_t)DCT3_ARM_HZ / (uint64_t)DCT3_CODEC_HZ;
        uint64_t now = m->rtc_mono;
        if (m->audio_last_codec_cyc > now)
            m->audio_last_codec_cyc = now;      // clock rebased back; resync
        if (!emu_audio_machine(m)->buzzer_control_sink &&
            now - m->audio_last_codec_cyc > (uint64_t)EMU_CODEC_STALE_FRAMES * fper) {
            // Debt beyond ~1 s (pause/gap): shed whole grid frames — the
            // substitute stays on the HW frame grid and the envelope/LP
            // reconverge during the rendered span. Normal per-render debt is a
            // few frames; the 1 s working cap mirrors the mixer-grid clamp.
            uint64_t maxspan = (uint64_t)DCT3_CODEC_HZ * fper;
            uint64_t f = m->audio_last_codec_cyc + fper;
            if (now - f > maxspan)
                f += (now - f - maxspan) / fper * fper;
            // Step the voice on the grid; emit while it is active (buzz on, or
            // release ring-down with env > 0). A quiet standby emits nothing,
            // so idle sample counts are unaffected.
            for (; f <= now; f += fper) {
                int16_t s = emu_audio_buzz_codec_step(m);
                if (m->buzz_on || m->audio_env != 0)
                    emu_audio_pcm_emit(m, 1, s, f, (uint32_t)DCT3_CODEC_HZ);
            }
            m->audio_last_codec_cyc = f - fper;
        }
        // Keep the mixer cursor advancing so it never freezes across the latch.
        m->audio_last_cyc = target;
        return;
    }

    uint64_t n = target - pos;
    // Clamp a giant first burst (sink attached mid-run, or a long fast-forward) to ~1 s so
    // we never flood the ring; steady-state per-frame n is only a few hundred samples.
    if (n > (uint64_t)EMU_AUDIO_HZ) n = (uint64_t)EMU_AUDIO_HZ;

    // --- Voice 1: PWM buzzer (I/O 0x15 bit5 + divider) -----------------------
    int      buzz_on  = (m->buzz_on && m->buzz_div &&
                        !emu_audio_machine(m)->buzzer_control_sink);
    uint32_t buzz_inc = 0;
    if (buzz_on) {
        uint32_t freq = 13000000u / m->buzz_div;                             // 13 MHz / divider
        buzz_inc = (uint32_t)(((uint64_t)freq << 16) / EMU_AUDIO_HZ);        // Q16 cycle per sample
    }

    // --- Voice 2: DSP HLE tone — the ACTIVE DSP backend decides (not the mixer) ----
    // Ask whichever DSP is bound what tone the MCU has commanded. HLE backends report it
    // from the COBBA regs; the cosim backend has no hle_tone (plays it via the codec DXR).
    int tone_on = 0; uint32_t t1_inc = 0, t2_inc = 0;
    const DspOps* d = dsp;
    int f1 = 0, f2 = 0;
    // Flipped hle_tone (10C): services only, no instance ctx.
    if (d && d->hle_tone) {
      DspHostServices svc = machine_dsp_services(emu_audio_machine(m));
      d->hle_tone(&svc, &f1, &f2);
    }
    if (f1 > 0) {
        tone_on = 1;
        if (!g_sin_ready) emu_sin_init();
        t1_inc = (uint32_t)(((uint64_t)(unsigned)f1 << 16) / EMU_AUDIO_HZ);
        if (f2 > 0) t2_inc = (uint32_t)(((uint64_t)(unsigned)f2 << 16) / EMU_AUDIO_HZ);
    }

    // CONSTANT STREAM: emit every sample on the codec grid, INCLUDING silence. The stream
    // never stops between tones, so the consumer's buffer level stays stable and it primes
    // exactly once — no stop/underrun/re-prime transient at every tone boundary (that
    // start/stop cycling was audible as scratch between tones). Idle silence is real samples.
    //
    // ENVELOPE: the firmware gates a voice on/off mid-phase (amp register cut), which is a
    // hard step = a click at every tone edge. A short Q8 attack/release (EMU_ENV_STEP/sample,
    // full swing ~64 samples ≈ 3.4 ms) smooths both edges; the release keeps the waveform
    // ringing down at its CACHED pitch (audio_c_*) after the registers already gate it off.
    int voiced = (buzz_on || tone_on);
    uint32_t c_buzz, c_t1, c_t2;
    if (voiced) {
        c_buzz = buzz_on ? buzz_inc : 0;
        c_t1   = tone_on ? t1_inc   : 0;
        c_t2   = tone_on ? t2_inc   : 0;
        m->audio_c_buzz = c_buzz; m->audio_c_t1 = c_t1; m->audio_c_t2 = c_t2;
    } else {                                               // release: ring down the last voice
        c_buzz = m->audio_c_buzz; c_t1 = m->audio_c_t1; c_t2 = m->audio_c_t2;
    }
    #define EMU_ENV_STEP 4
    for (uint64_t i = 0; i < n; i++) {
        if (voiced) { if (m->audio_env < 256) m->audio_env += EMU_ENV_STEP; }
        else        { if (m->audio_env > 0)   m->audio_env -= EMU_ENV_STEP; }
        // Buzzer voice: square -> two cascaded one-pole low-passes (tone shaping). The filter
        // runs EVERY sample (input 0 when the voice is off) so its state rings down naturally
        // and never carries a stale DC step into the next tone.
        int32_t bin = 0;
        if (c_buzz) { m->audio_buzz_phase += c_buzz; bin = (m->audio_buzz_phase & 0x8000) ? -EMU_BUZZ_AMP : EMU_BUZZ_AMP; }
        m->audio_buzz_lp1 += (EMU_BUZZ_LP_A * (bin - m->audio_buzz_lp1)) >> 8;
        m->audio_buzz_lp2 += (EMU_BUZZ_LP_A * (m->audio_buzz_lp1 - m->audio_buzz_lp2)) >> 8;
        uint64_t sample_cycle = ((pos + i) * (uint64_t)DCT3_ARM_HZ) /
                                (uint64_t)EMU_AUDIO_HZ;
        if (m->audio_env == 0) {
            emu_audio_pcm_emit(m, 1, 0, sample_cycle, EMU_AUDIO_HZ);
            continue;
        }
        int32_t tone = 0;
        if (c_t1)   { m->audio_tone_ph1  += c_t1;   tone += g_sin[(m->audio_tone_ph1 >> 8) & 0xFF]; }
        if (c_t2)   { m->audio_tone_ph2  += c_t2;   tone += g_sin[(m->audio_tone_ph2 >> 8) & 0xFF]; }
        // The legacy pre-codec HLE voice has only the earpiece output.
        if (tone && emu_audio_machine(m)->codec_output_sink)
            emu_audio_machine(m)->codec_output_sink((int16_t)((tone * (int32_t)m->audio_env) >> 8), 0);
        int32_t s = ((m->audio_buzz_lp2 + tone) * (int32_t)m->audio_env) >> 8;
        if (s >  32767) s =  32767;
        if (s < -32768) s = -32768;
        emu_audio_pcm_emit(m, 1, (int16_t)s, sample_cycle,
                           EMU_AUDIO_HZ); // ch1 = shared earpiece
    }
    m->audio_last_cyc = target;
}

// Advance the buzzer voice by one codec frame and return its current low-passed
// output (0 when off, past the release). Called once per captured ch1 codec frame
// after the codec takes ch1 ownership, so the buzzer keeps mixing under live codec
// audio at the codec's own cadence — saturating-add the result into the captured
// frame. Also the advance primitive for the stale-carrier substitute in
// emu_audio_render (idle DSP: the mixer drives the same voice when no frames flow).
// Shares phase/envelope/filter state with the mixer-grid voice, but the two never
// advance it concurrently: pre-latch only the mixer-grid voice runs; post-latch the
// HW frame stepper and the stale substitute alternate by frame recency.
int16_t emu_audio_buzz_codec_step(Mad2 *m)
{
    int      buzz_on;
    uint32_t inc;
    int32_t  bin;
    int32_t  s;

    if (!m)
        return 0;
    buzz_on = (m->buzz_on && m->buzz_div);
    inc = 0;
    if (buzz_on) {
        uint32_t freq = 13000000u / m->buzz_div;                    // 13 MHz / divider
        inc = (uint32_t)(((uint64_t)freq << 16) / DCT3_CODEC_HZ);   // Q16 cycles per frame
    }
    // Same attack/release slew as the mixer grid (clamped: the wider per-frame step
    // must not overshoot 256 the way the mixer's exact-divisor step cannot).
    if (buzz_on) {
        m->audio_env += EMU_ENV_STEP_CODEC;
        if (m->audio_env > 256) m->audio_env = 256;
    } else {
        if (m->audio_env > EMU_ENV_STEP_CODEC) m->audio_env -= EMU_ENV_STEP_CODEC;
        else m->audio_env = 0;
    }
    // Buzzer voice: square -> two cascaded one-pole low-passes (codec-cadence
    // coefficient, EMU_BUZZ_LP_A_CODEC). The filter runs EVERY frame (input 0 when
    // the voice is off) so its state rings down naturally and never carries a
    // stale DC step into the next tone.
    bin = 0;
    if (inc) {
        m->audio_buzz_phase += inc;
        bin = (m->audio_buzz_phase & 0x8000) ? -EMU_BUZZ_AMP : EMU_BUZZ_AMP;
    }
    m->audio_buzz_lp1 += (EMU_BUZZ_LP_A_CODEC * (bin - m->audio_buzz_lp1)) >> 8;
    m->audio_buzz_lp2 += (EMU_BUZZ_LP_A_CODEC * (m->audio_buzz_lp1 - m->audio_buzz_lp2)) >> 8;
    if (m->audio_env == 0)
        return 0;
    s = (m->audio_buzz_lp2 * (int32_t)m->audio_env) >> 8;
    if (s >  32767) s =  32767;
    if (s < -32768) s = -32768;
    return (int16_t)s;
}
