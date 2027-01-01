// EmuHost — the single typed surface a harness binds to.
// (Home src/host/audio.h since 10.15; was mad2/emu_host.h.)
//
// Every harness (web src/web/main.c, SDL tools/gui_sdl.c, headless tools/boot_trace.c,
// node tools/nav.mjs) observes the emulated phone through THESE accessors instead of
// reaching into Mad2 fields. The point is decoupling: a harness depends on this stable,
// enumerated contract — not the Mad2 struct layout — and a NEW harness reads one header
// to learn the complete hardware-facing surface. It is MODEL-AGNOSTIC: geometry, LED
// colour, keypad layout and capabilities all come from the active profile, so a harness
// drives any DCT3 model without hardcoding the 3310.
//
// Scope = the HARDWARE surface (display / LEDs / audio / vibra / lifecycle + input
// primitives). It is NOT the debug-instrumentation surface (trace rings, heap curve,
// wrwatch, …) — those stay harness/diagnostic-specific. It is NOT the control surface
// (the ~knob registry is a separate, still-pending consolidation).
//
// INPUT NOTE — timing is harness POLICY, not part of this contract. The KK_*->matrix
// resolution is shared (emu_keyline), but how a press is driven over time differs by
// harness by design: the web binding enqueues a logical key for an auto-release
// sequencer playing it over emulated time; the SDL GUI asserts/releases on real key
// up/down events; boot_trace injects at the raw-matrix level on a step schedule. So the
// façade exposes the key LOOKUP + the special-scan primitive, and each harness owns its
// down/hold/up timing.

#ifndef DCT3_EMU_HOST_H
#define DCT3_EMU_HOST_H

#include "hw/mad2/mad2.h"   // Mad2, ModelProfile, mad2_lcd_px, mad2_keypad_irq

// ---- Display (PCD8544 framebuffer) ------------------------------------------
static inline int      emu_lcd_w(const Mad2* m)     { return m->model ? m->model->lcd.width  : 84; }
static inline int      emu_lcd_h(const Mad2* m)     { return m->model ? m->model->lcd.height : 48; }
static inline int      emu_lcd_banks(const Mad2* m) { return m->model ? m->model->lcd.banks  : 6; }
static inline const uint8_t* emu_lcd_fb(const Mad2* m) { return m->display.fb; }   // raw DDRAM (bulk readers)
static inline int      emu_lcd_pixel(const Mad2* m, int x, int y) { return mad2_lcd_px(&m->display, x, y); }
static inline int      emu_lcd_mode(const Mad2* m)  { return m->display.mode; }  // 0 blank/1 all-on/2 normal/3 inverse
static inline uint64_t emu_lcd_dirty(const Mad2* m) { return m->display.data_writes; }  // dirty hint

// ---- Backlight LEDs ----------------------------------------------------------
// Packed state: bit0 = LCD backlight, bit1 = keypad backlight.
int emu_led_bits(struct Dct3Machine *mach);
// Period-correct backlight colour, 0xRRGGBB (0 = harness's classic yellow-green default).
// which: 0 = LCD glow, 1 = keypad buttons (falls back to the LCD colour).
static inline uint32_t emu_led_rgb(const Mad2* m, int which) {
    if (!m->model) return 0;
    uint32_t c = (which == 1 && m->model->led.kbd_rgb) ? m->model->led.kbd_rgb : m->model->led.lcd_rgb;
    return c;
}

// ---- Audio: buzzer (PWM tone) + DSP/COBBA PCM --------------------------------
static inline int      emu_buzzer_on(const Mad2* m)  { return m->buzz_on; }
static inline uint16_t emu_buzzer_div(const Mad2* m) { return m->buzz_div; }   // freq = 13 MHz / div
static inline uint8_t  emu_buzzer_vol(const Mad2* m) { return m->buzz_vol; }
// A capable frontend can render the independent ringer from timestamped
// controls. Binding transfers buzzer presentation away from codec mixing.
void emu_set_buzzer_sink(Mad2 *m, void (*sink)(uint64_t, uint16_t, uint8_t));
// Observe earpiece and external mono PCM before host mixing. This may run
// on the DSP thread. Binding leaves the playback and capture streams intact.
void emu_set_codec_output_sink(Mad2 *m, void (*sink)(int16_t earpiece, int16_t external));
// Sub-frame chirp latch (so a beep between two frame polls is never missed): rising-edge
// count (low byte) packed with the divider-at-edge (high 16); READS AND CLEARS the count.
static inline int      emu_buzzer_chirp_drain(Mad2* m) {
    int v = (m->buzz_edges & 0xFF) | ((m->buzz_div_at_edge & 0xFFFF) << 8);
    m->buzz_edges = 0;
    return v;
}
static inline int      emu_vibra_on(const Mad2* m)   { return m->vibra_on; }
static inline uint8_t  emu_vibra_ctrl(const Mad2* m) { return m->vibra_ctrl; }
// Register the host sink: ch1/ch0 are authoritative DSP codec PCM, while ch2 is the
// optional fixed-48-kHz nearby-speaker RF presentation sideband. emu_pcm_rate describes
// the authoritative PCM producer and does not apply to ch2.
static inline void     emu_set_pcm_sink(Mad2* m, void (*sink)(Mad2*, int, int16_t)) { m->pcm_sink = sink; }
// Frontends bind through this backend-neutral seam so reset rebinding does not
// reach into Mad2's callback storage directly.
static inline void     emu_set_audio_sink(Mad2* m, void (*sink)(Mad2*, int, int16_t)) { emu_set_pcm_sink(m, sink); }
// PCM microphone channel: the source callback supplies one signed-16 sample at the
// codec clock. Host-rate capture/resampling and live-latency policy stay in the
// harness-side pcm_input adapter; the device model owns ADC framing and conversion.
static inline void     emu_set_pcm_source(Mad2* m, Dct3AudioInput source) { m->pcm_source = source; }
static inline void     emu_clear_audio_input(Mad2 *m, Dct3AudioInput source)
{
    if (m->pcm_source == source) m->pcm_source = 0;
}
/* Clock one microphone sample. A present silent sample succeeds with zero;
 * an absent source leaves the existing host latch untouched. */
int emu_audio_codec_sample_input(Mad2 *m, uint64_t sample_cycle,
                                  int16_t *sample);
bool emu_audio_cobba_mic_connected(Mad2 *m, uint16_t control, uint16_t gain, uint16_t pdata);
bool emu_audio_cobba_speaker_connected(Mad2 *m, uint16_t control, uint16_t pdata);
// Route one sample to the board outputs and return a single copy for playback.
int16_t emu_audio_cobba_output(Mad2 *m, uint16_t control, uint16_t gain, uint16_t pdata, int16_t sample);
static inline double   emu_pcm_rate(const Mad2* m)   { return m->pcm_rate ? m->pcm_rate : (double)DCT3_CODEC_HZ; }
// Unified audio mixer (emu_audio.c): render the PWM buzzer voice into the pcm_sink stream
// up to the current rtc_mono, at DCT3_CODEC_HZ, so the buzzer and the DSP codec arrive on
// ONE PCM channel. The device model calls this at the top of every buzzer register write
// (before the state mutates) so a tone's onset/length land on the exact emulated-time
// sample; a harness calls it once per frame as a flush so a held tone keeps streaming.
// Once the DSP codec owns ch1 the HLE tone stands down (the codec plays it) while the
// buzzer keeps mixing at codec frame cadence (emu_audio_buzz_codec_step, folded into
// each captured frame); the independent RF sideband continues to render throughout.
// A NULL sink remains a complete no-op.
// `dsp` is the resolved backend (machine_active_dsp at the composition edge);
// the mixer never reads the dsp_override mirror itself (10A-8).
void emu_audio_render(Mad2* m, const struct DspOps *dsp);
// Post-takeover buzzer voice: advance by one codec frame and return the current
// low-passed buzzer output for saturating-add into the captured ch1 frame.
int16_t emu_audio_buzz_codec_step(Mad2* m);
void emu_audio_deliver_codec_frame(Mad2 *m, uint64_t cycle, int16_t sample);
void emu_audio_mix_codec_frame(Mad2 *m, uint64_t cycle, uint32_t rate, int16_t sample);

// Optional nearby-speaker GSM RF pickup. `strength` is the peak signed-PCM
// contribution (0 disables). Configuration is copied into per-machine state.
void emu_audio_set_rf_interference(Mad2 *m, uint16_t strength);

// Common producer boundary used by both HLE voices and the real DSP codec.
// `sample_cycle` is the sample's immutable 13 MHz emulated-time position.
void emu_audio_pcm_emit(Mad2 *m, int ch, int16_t sample,
                        uint64_t sample_cycle, uint32_t sample_rate_hz);

// ---- Lifecycle ---------------------------------------------------------------
static inline int emu_powered_off(const Mad2* m)  { return (int)m->power_off; }

// ---- Input primitives (timing is harness policy — see header note) -----------
// The model's matrix line for a logical key (NULL if the key is absent on this model);
// `.special` != 0 = a power/special-scan key. emu_key_present(m,id) is the boolean form.
const KeyLine* emu_keyline(const ModelProfile* prof, int key_id);   // src/models/model.c
static inline int emu_key_present(const Mad2* m, int key_id) {
    return m->model && emu_keyline(m->model, key_id) != NULL;
}
// Assert/release a power/special-scan key (PWR) + pulse the keypad IRQ. Normal matrix
// keys are harness-timed (queue/sequencer or immediate up/down), so they are NOT here.
static inline void emu_key_special(Mad2* m, uint8_t mask, int down) {
    if (down) m->keypad.special_cols |= mask;
    else      m->keypad.special_cols &= (uint8_t)~mask;
    mad2_keypad_irq(&m->keypad, m->mem, m->mem_mask,
                    m->model ? m->model->mem.mmio_base : 0, &m->irq_pending);
}

#endif // DCT3_EMU_HOST_H
