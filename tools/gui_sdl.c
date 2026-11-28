// SDL2 overlay implementation for the DCT3 boot-trace GUI (tools/gui.h).
//
// This is the ONLY SDL-touching translation unit. It is compiled (and linked
// against SDL2) ONLY for the build/dct3_boot_trace_gui target, under -DDCT3_SDL.
// The headless build/dct3_boot_trace never sees this file.
//
// What it does (and ONLY this — no boot/IO/harness/run-loop logic lives here):
//   * Open a window sized for the LCD (scaled ~7x) plus a diag side panel.
//   * Each gui_frame(): present the persistent mad2 LCD DDRAM (m->fb) as the
//     classic Nokia mono panel (ON = dark, OFF = light), tinted greenish when the
//     LCD backlight LED is on; draw a small text panel of live counters; poll SDL
//     events and translate physical-keyboard keys into mad2 keypad matrix edges
//     using the SAME (row,col) mapping as web/main.js (KMAP, keymap 0x32E718).
//   * Keypad injection mirrors src/web/main.c dct3_web_key_raw: on key DOWN set
//     m->kbd_norm_cols[row] |= 1<<col; on UP clear it; pulse m->irq_pending |= 0x01
//     on every change (the keypad is wake-on-keypress). On 5510 (bus ==
//     extui_bus_ops) daughterboard keys route to extui_key_event instead — the
//     MAD2 matrix is PWR-only there, so a matrix edge would decode 62 (none).
//
// It reimplements NOTHING from src/core, src/mad2, src/harness, src/models — it
// only reads mad2 state and pokes the same fields the existing keypad path pokes.

#ifdef DCT3_SDL

#include <SDL.h>
#include <stdint.h>
#include <stdatomic.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

#include "gui.h"
#include "hw/mad2/mad2.h"        // struct Mad2: fb, kbd_norm_cols, irq_pending, counters
#include "hw/extui/extui.h"      // 5510 daughterboard key bridge (extui_key_event)
#include "host/audio.h"    // EmuHost — shared HAL accessors (LED colour, pixel, ...)
#include "host/rf_sideband_queue.h"
#include "host/pcm_input.h"   // host microphone -> codec-rate adapter
#include "models/model.h"     // struct ModelProfile: lcd.width/height/banks
#include "models/5510/keymap.h"  // 5510 */# shift-aware raw selector
#include "harness/harness.h"  // heap_shadow_used_d() — the clean heap-used accessor
#include <mgba/internal/arm/arm.h>  // struct ARMCore: cycles
#include "gui_rf_monitor.h"
#include "gui_key_record.h"
#include "gui_audio_meter.h"
#include "gui_audio_playback.h"
#include "boot_trace_config.h"
#include "gui_mic.h"
#include "gui_buzzer_playback.h"
#ifndef DCT3_RELEASE
#include "gui_audio_timeline.h"
#include "machine/machine.h"
#endif

// Window title. The release build (make gui-release) passes -DDCT3_ATTRIB="..."
// (author attribution). The dev build keeps the plain title.
#ifndef DCT3_WIN_TITLE
#  if defined(DCT3_ATTRIB)
#    define DCT3_WIN_TITLE "Nokia 3310 Emulator — " DCT3_ATTRIB
#  else
#    define DCT3_WIN_TITLE "DCT3 emulator (boot_trace GUI)"
#  endif
#endif

// --- Layout ----------------------------------------------------------------
#define SCALE       7
#define PANEL_W     260      // diag panel width (px) to the right of the LCD
#define MARGIN      8
#define KEYPAD_TOP  12       // gap (px) between the LCD bottom and the keypad
#define KEY_W       54       // on-screen keypad button cell width (px)
#define KEY_H       40       // on-screen keypad button cell height (px)
#define KEY_GAP     6        // gap between buttons (px)

static SDL_Window*   g_win = NULL;
static SDL_Renderer* g_ren = NULL;
static int g_lcd_w = 84, g_lcd_h = 48, g_lcd_banks = 6;
static int g_win_w = 0, g_win_h = 0;

// The LCD is a tiny, bounded framebuffer.  Keep a texture at the actual
// destination resolution so the renderer sees exactly the same pixel
// partition as the old per-source-pixel FillRect loop (including shell-mode's
// non-integer LCD cutout).  If any allocation/update/copy fails, the caller
// falls back to that old loop for the current frame.
static SDL_Texture*  g_lcd_tex = NULL;
static SDL_PixelFormat* g_lcd_tex_fmt = NULL;
static uint32_t*     g_lcd_tex_px = NULL;
static size_t        g_lcd_tex_n = 0;
static int            g_lcd_tex_w = 0, g_lcd_tex_h = 0;
static int            g_lcd_dw = 0, g_lcd_dh = 0;
static int            g_lcd_tex_valid = 0;

// The framebuffer is sampled at most once per LCD generation.  gui_frame() is
// normally called at the presentation rate (about 60 Hz), while the firmware
// can leave the LCD untouched for millions of MCU/DSP steps.  Keep the full
// source identity here so an unchanged frame can go straight to RenderCopy:
// no 84x48 mad2_lcd_px() walk, scale expansion, or SDL_UpdateTexture call.
// `lcd_data_writes` is the producer generation; mode/geometry/colour are the
// other inputs which affect the rendered pixels.  The model/framebuffer pointer
// checks also make a warm reboot or backend rebind conservative.
static int                   g_lcd_cache_valid = 0;
static const struct Mad2*    g_lcd_cache_m = NULL;
static const struct ModelProfile* g_lcd_cache_model = NULL;
static const uint8_t*        g_lcd_cache_fb = NULL;
static uint64_t              g_lcd_cache_data_writes = 0;
static uint8_t               g_lcd_cache_mode = 0;
static int                   g_lcd_cache_w = 0, g_lcd_cache_h = 0,
                             g_lcd_cache_banks = 0;
static int                   g_lcd_cache_global_w = 0, g_lcd_cache_global_h = 0,
                             g_lcd_cache_global_banks = 0;
static int                   g_lcd_cache_dw = 0, g_lcd_cache_dh = 0;
static uint32_t              g_lcd_cache_off_rgb = 0;
static uint32_t              g_lcd_cache_on_rgb = 0;
static uint64_t              g_lcd_cache_rtc_mono = 0;

// Optional diagnostics are configured once at startup.  In particular, do not
// call getenv() from gui_frame() or the SDL audio callback: both are hot paths
// and the latter runs on a realtime-priority thread on some SDL backends.
static int g_gui_perf = 0;
static int g_gui_audio_stats = 0;
static int g_gui_realtime = -1;
static int g_gui_vsync = 1;
static int g_gui_render_hz = 0;       // 0 = render every emulation frame
static int g_gui_renderer = 0;        // 0=auto, 1=accelerated, 2=software
static int g_gui_lcd_cache = 1;       // GUILCDCACHE=0 restores the per-frame scan
static uint64_t g_gui_next_render = 0;
static Uint32 g_rt_t0 = 0;
static uint64_t g_rt_cyc0 = 0;
static int g_rt_anchored = 0;
// Real-time factor readout (diag panel "rtf"): emulated seconds per wall second
// over a ~0.5 s window, exponentially smoothed. Sampled per rendered frame while
// running; frozen while paused/halted/rebooting so those read as-is instead of
// decaying to zero. Re-anchors whenever the cycle clock jumps backwards.
static Uint32 g_rtf_wall_last = 0;
static uint64_t g_rtf_cyc_last = 0;
static double g_rtf_smooth = 1.0;
static int g_rtf_init = 0; static GuiRfMonitor g_rf_monitor;

static void rtf_sample(struct Mad2* m) {
    Uint32 now = SDL_GetTicks();
    uint64_t cyc = m->rtc_mono;
    if (!g_rtf_init || cyc < g_rtf_cyc_last) {
        g_rtf_init = 1; g_rtf_wall_last = now; g_rtf_cyc_last = cyc;
        return;
    }
    Uint32 dwall = now - g_rtf_wall_last;   // Uint32 arithmetic: wraps cleanly
    if (dwall >= 500) {
        double demu = (double)(cyc - g_rtf_cyc_last) / 13000.0;  // 13 MHz -> ms
        double inst = demu / (double)dwall;
        if (inst > 4.0) inst = 4.0;         // clamp spikes (first sample after a stall)
        if (inst < 0.0) inst = 0.0;
        g_rtf_smooth = 0.7 * g_rtf_smooth + 0.3 * inst;
        g_rtf_wall_last = now; g_rtf_cyc_last = cyc;
    }
}
static long long g_pwr_release_step = -2;
static long long g_gui_reboot_at = -1;
static int g_gui_reboot_fired = 0;
static long long g_guishot_at = -1;
static int g_guishot_done = 0;
static const char *g_guishot_out = NULL;
static int g_keylog = 0; static GuiKeyRecorder g_keyrecord;

static int env_enabled(const char *name, int default_value)
{
    const char *e = getenv(name);
    if (!e || !*e) return default_value;
    return atoi(e) != 0;
}

typedef struct {
    uint64_t freq;
    uint64_t started;
    uint64_t next_report;
    uint64_t frames;
    uint64_t frame_ticks;
    uint64_t max_frame_ticks;
    uint64_t render_ticks;
    uint64_t render_max_ticks;
    uint64_t upload_ticks;
    uint64_t upload_max_ticks;
    uint64_t present_ticks;
    uint64_t present_max_ticks;
    uint64_t rendered_frames;
    uint64_t emu_cycles;
    uint64_t last_emu;
    int have_emu;
    uint64_t lcd_upload_bytes;
    uint64_t lcd_full_uploads;
    uint64_t lcd_unchanged_frames;
    uint64_t lcd_dirty_frames;
    uint64_t lcd_dirty_pixels;
} GuiPerfState;

static GuiPerfState g_perf;

static void lcd_texture_destroy(void) {
    free(g_lcd_tex_px);
    g_lcd_tex_px = NULL;
    g_lcd_tex_n = 0;
    if (g_lcd_tex_fmt) { SDL_FreeFormat(g_lcd_tex_fmt); g_lcd_tex_fmt = NULL; }
    if (g_lcd_tex) { SDL_DestroyTexture(g_lcd_tex); g_lcd_tex = NULL; }
    g_lcd_tex_w = g_lcd_tex_h = 0;
    g_lcd_tex_valid = 0;
    g_lcd_cache_valid = 0;
    g_lcd_cache_m = NULL;
    g_lcd_cache_model = NULL;
    g_lcd_cache_fb = NULL;
    g_lcd_cache_global_w = g_lcd_cache_global_h = g_lcd_cache_global_banks = 0;
    g_lcd_cache_rtc_mono = 0;
}

static int lcd_texture_create(void) {
    if (!g_ren || g_lcd_dw <= 0 || g_lcd_dh <= 0) return 0;
    size_t w = (size_t)g_lcd_dw, h = (size_t)g_lcd_dh;
    if (h > SIZE_MAX / w || w * h > SIZE_MAX / sizeof(*g_lcd_tex_px)) return 0;
    g_lcd_tex_w = g_lcd_dw;
    g_lcd_tex_h = g_lcd_dh;
    g_lcd_tex_n = w * h;
    g_lcd_tex_px = (uint32_t*)malloc(g_lcd_tex_n * sizeof(*g_lcd_tex_px));
    g_lcd_tex_fmt = SDL_AllocFormat(SDL_PIXELFORMAT_ARGB8888);
    g_lcd_tex = SDL_CreateTexture(g_ren, SDL_PIXELFORMAT_ARGB8888,
                                  SDL_TEXTUREACCESS_STREAMING,
                                  g_lcd_tex_w, g_lcd_tex_h);
    if (!g_lcd_tex_px || !g_lcd_tex_fmt || !g_lcd_tex) {
        lcd_texture_destroy();
        return 0;
    }
    SDL_SetTextureBlendMode(g_lcd_tex, SDL_BLENDMODE_NONE);
    g_lcd_tex_valid = 0;
    g_lcd_cache_valid = 0;
    return 1;
}

static void lcd_texture_invalidate(void)
{
    // Keep the allocation alive across a warm reboot, but force the first
    // post-reset frame to rebuild it from the restored framebuffer.
    g_lcd_tex_valid = 0;
    g_lcd_cache_valid = 0;
    g_lcd_cache_global_w = g_lcd_cache_global_h = g_lcd_cache_global_banks = 0;
    g_lcd_cache_rtc_mono = 0;
}

// Build and submit the LCD at destination resolution.  Every destination
// pixel is explicitly written as opaque ON/OFF, matching the old background
// fill plus lit-pixel rectangles without relying on renderer scaling or blend
// state.  Return false on any SDL failure so gui_frame can use the exact old
// drawing path for this frame.
static int lcd_texture_frame(const struct Mad2* m, Uint8 off_r, Uint8 off_g,
                             Uint8 off_b, Uint8 on_r, Uint8 on_g, Uint8 on_b,
                             int lx, int ly) {
    if (!g_lcd_tex || !g_lcd_tex_px || !g_lcd_tex_fmt ||
        g_lcd_tex_w != g_lcd_dw || g_lcd_tex_h != g_lcd_dh)
        return 0;

    uint32_t off_rgb = ((uint32_t)off_r << 16) | ((uint32_t)off_g << 8) | off_b;
    uint32_t on_rgb  = ((uint32_t)on_r << 16) | ((uint32_t)on_g << 8) | on_b;
    int src_w = m->model ? m->model->lcd.width : g_lcd_w;
    int src_h = m->model ? m->model->lcd.height : g_lcd_h;
    int src_banks = m->model ? m->model->lcd.banks : g_lcd_banks;
    // A machine snapshot can replace Mad2 in-place without going through the
    // GUI warm-reboot hook.  Its monotonic clock normally moves backwards;
    // invalidate conservatively before considering the fast path.  (The first
    // frame after SNAPSHOT_IN is already uncached, so this costs only a compare.)
    if (g_lcd_cache_valid && m->rtc_mono < g_lcd_cache_rtc_mono)
        lcd_texture_invalidate();
    if (g_gui_lcd_cache && g_lcd_cache_valid && g_lcd_tex_valid &&
        g_lcd_cache_m == m && g_lcd_cache_model == m->model &&
        g_lcd_cache_fb == m->display.fb &&
        g_lcd_cache_data_writes == m->display.data_writes &&
        g_lcd_cache_mode == m->display.mode &&
        g_lcd_cache_w == src_w && g_lcd_cache_h == src_h &&
        g_lcd_cache_banks == src_banks &&
        g_lcd_cache_global_w == g_lcd_w && g_lcd_cache_global_h == g_lcd_h &&
        g_lcd_cache_global_banks == g_lcd_banks &&
        g_lcd_cache_dw == g_lcd_dw && g_lcd_cache_dh == g_lcd_dh &&
        g_lcd_cache_off_rgb == off_rgb && g_lcd_cache_on_rgb == on_rgb) {
        if (g_gui_perf) ++g_perf.lcd_unchanged_frames;
        g_lcd_cache_rtc_mono = m->rtc_mono;
        SDL_Rect dst = { lx, ly, g_lcd_dw, g_lcd_dh };
        return SDL_RenderCopy(g_ren, g_lcd_tex, NULL, &dst) == 0;
    }

    uint32_t off = SDL_MapRGBA(g_lcd_tex_fmt, off_r, off_g, off_b, 255);
    uint32_t on  = SDL_MapRGBA(g_lcd_tex_fmt, on_r, on_g, on_b, 255);
    int min_x = g_lcd_tex_w, min_y = g_lcd_tex_h, max_x = -1, max_y = -1;
    int was_valid = g_lcd_tex_valid;
    uint64_t dirty = 0;
    for (int y = 0; y < g_lcd_h; ++y) {
        int dy0 = (y * g_lcd_dh) / g_lcd_h;
        int dy1 = ((y + 1) * g_lcd_dh) / g_lcd_h;
        for (int x = 0; x < g_lcd_w; ++x) {
            int dx0 = (x * g_lcd_dw) / g_lcd_w;
            int dx1 = ((x + 1) * g_lcd_dw) / g_lcd_w;
            uint32_t px = mad2_lcd_px(&m->display, x, y) ? on : off;
            for (int dy = dy0; dy < dy1; ++dy) {
                for (int dx = dx0; dx < dx1; ++dx) {
                    size_t at = (size_t)dy * (size_t)g_lcd_tex_w + (size_t)dx;
                    if (!was_valid || g_lcd_tex_px[at] != px) {
                        g_lcd_tex_px[at] = px;
                        ++dirty;
                        if (dx < min_x) min_x = dx;
                        if (dy < min_y) min_y = dy;
                        if (dx > max_x) max_x = dx;
                        if (dy > max_y) max_y = dy;
                    }
                }
            }
        }
    }
    if (g_gui_perf) {
        if (dirty == 0) ++g_perf.lcd_unchanged_frames;
        else {
            ++g_perf.lcd_dirty_frames;
            g_perf.lcd_dirty_pixels += dirty;
        }
    }
    if (dirty != 0) {
        SDL_Rect update = { min_x, min_y, max_x - min_x + 1, max_y - min_y + 1 };
        uint64_t upload_started = g_gui_perf ? SDL_GetPerformanceCounter() : 0;
        if (SDL_UpdateTexture(g_lcd_tex, &update,
                              g_lcd_tex_px + (size_t)min_y * (size_t)g_lcd_tex_w + (size_t)min_x,
                              g_lcd_tex_w * (int)sizeof(*g_lcd_tex_px)) != 0) {
            g_lcd_tex_valid = 0;
            g_lcd_cache_valid = 0;
            return 0;
        }
        if (g_gui_perf) {
            uint64_t elapsed = SDL_GetPerformanceCounter() - upload_started;
            g_perf.upload_ticks += elapsed;
            g_perf.lcd_upload_bytes += (uint64_t)update.w * (uint64_t)update.h * sizeof(*g_lcd_tex_px);
            if (elapsed > g_perf.upload_max_ticks) g_perf.upload_max_ticks = elapsed;
            if (!was_valid || dirty == (uint64_t)g_lcd_tex_n)
                ++g_perf.lcd_full_uploads;
        }
    }
    // A valid texture may have had zero changed pixels (for example a command
    // that reasserted the current display mode).  It is still safe to cache the
    // generation after the scan; on the first frame `was_valid` is false and
    // every pixel was populated above, so the texture is valid even when its
    // value happened to equal the freshly allocated buffer.
    g_lcd_tex_valid = 1;
    g_lcd_cache_valid = 1;
    g_lcd_cache_m = m;
    g_lcd_cache_model = m->model;
    g_lcd_cache_fb = m->display.fb;
    g_lcd_cache_data_writes = m->display.data_writes;
    g_lcd_cache_mode = m->display.mode;
    g_lcd_cache_w = src_w;
    g_lcd_cache_h = src_h;
    g_lcd_cache_banks = src_banks;
    g_lcd_cache_global_w = g_lcd_w;
    g_lcd_cache_global_h = g_lcd_h;
    g_lcd_cache_global_banks = g_lcd_banks;
    g_lcd_cache_dw = g_lcd_dw;
    g_lcd_cache_dh = g_lcd_dh;
    g_lcd_cache_off_rgb = off_rgb;
    g_lcd_cache_on_rgb = on_rgb;
    g_lcd_cache_rtc_mono = m->rtc_mono;
    SDL_Rect dst = { lx, ly, g_lcd_dw, g_lcd_dh };
    return SDL_RenderCopy(g_ren, g_lcd_tex, NULL, &dst) == 0;
}

// --- PCM earpiece audio (HAL PCM channel -> SDL) ----------------------------
// The emulator's pcm_sink (gui_pcm_sink) writes ch1 codec samples into a single-
// producer/single-consumer ring; SDL's audio thread drains it in audio_cb. The
// GUI is ~realtime-paced (vsync), so production ~= consumption; on underrun we
// emit silence, on overrun we drop (never block the emulator step loop). The
// source runs at DCT3_CODEC_HZ (the documented 8 kHz COBBA PCM rate); host
// reconstruction preserves its pitch at the 48 kHz device clock. GUIAUDIO=0
// disables; a missing audio device degrades to
// silent (video unaffected).
#define PCMRING_SZ   32768u           // ~4.1 s at 8 kHz; power of two
#define PCMRING_MASK (PCMRING_SZ - 1u)
static int16_t g_pcm_ring[PCMRING_SZ];
// SPSC ring publication: the emulator thread is the producer, SDL's callback
// thread is the consumer.  Release/acquire makes the sample write visible before
// head advances and makes tail reclamation visible before the producer reuses a
// slot.  (The old volatile indices did not provide that C memory-order guarantee.)
static _Atomic unsigned g_pcm_head, g_pcm_tail;   // head=producer, tail=consumer
static SDL_AudioDeviceID g_audio_dev = 0;
static unsigned g_audio_queue_samples = 0; // requested/negotiated callback quantum (queue observable)
// SDL's default Linux driver order can select the PulseAudio compatibility
// client even when the server is PipeWire.  On this host that path can leave
// SDL_CloseAudioDevice waiting forever when the stream has never received a
// sample.  Prefer SDL's native PipeWire backend when it is compiled in, while
// leaving an explicit SDL_AUDIODRIVER choice untouched.  The hint is process
// setup state only; no audio callback reads it.
static int g_audio_pipewire_hint = 0;

int gui_audio_prefer_pipewire(void)
{
    const char *forced = SDL_GetHint(SDL_HINT_AUDIODRIVER);
    if (forced && *forced)
        return 0;
    for (int i = 0, n = SDL_GetNumAudioDrivers(); i < n; ++i) {
        const char *name = SDL_GetAudioDriver(i);
        if (name && strcmp(name, "pipewire") == 0) {
            if (SDL_SetHint(SDL_HINT_AUDIODRIVER, "pipewire"))
                g_audio_pipewire_hint = 1;
            break;
        }
    }
    return g_audio_pipewire_hint;
}

void gui_audio_clear_pipewire_hint(void)
{
    if (!g_audio_pipewire_hint)
        return;
    SDL_SetHint(SDL_HINT_AUDIODRIVER, NULL);
    g_audio_pipewire_hint = 0;
}
// Callback-local source mode and the producer's publication boundary.  The
// callback uses these to discard samples from the previous source when the
// immutable audio configuration switches (HLE <-> codec), without dereferencing
// the live Mad2 object.
static int g_audio_last_codec_seen = 0;
static int g_audio_published_codec_seen = -1;
static _Atomic unsigned g_audio_source_anchor;
// The device opens at a native host rate (48 kHz). The codec stream is
// reconstructed at the device rate by the host playback adapter in audio_cb.
// The buzzer is synthesized at the device clock, so its phase
// increment uses AUDIO_DEV_HZ too.
#define AUDIO_DEV_HZ 48000u

typedef struct {
    _Atomic uint64_t produced;
    _Atomic uint64_t dropped;
    _Atomic uint64_t ring_overruns;
    _Atomic uint64_t callbacks;
    _Atomic uint64_t callback_samples;
    _Atomic uint64_t consumer_samples;
    _Atomic uint64_t underrun_samples;
    _Atomic uint64_t underrun_nonempty_samples;
    _Atomic uint64_t underrun_postprime_samples;
    _Atomic uint64_t underrun_preprime_samples;
    // No host latency-drop path exists for this output ring; this remains zero
    // unless such a policy is deliberately added and counted at that branch.
    _Atomic uint64_t latency_drop_events;
    _Atomic uint64_t fill_sum;
    _Atomic uint64_t fill_observations;
    _Atomic unsigned queue_max_samples;
    _Atomic uint64_t callback_ticks;
    _Atomic uint64_t callback_max_ticks;
    _Atomic unsigned min_fill;
    _Atomic unsigned max_fill;
    // Activity counters are classified only by gui_pcm_activity().  They are
    // deliberately separate from the honest all-time counters above.
    _Atomic uint64_t active_windows;
    _Atomic uint64_t active_callbacks;
    _Atomic uint64_t active_callback_samples;
    _Atomic uint64_t active_postprime_underrun_samples;
    _Atomic uint64_t active_dropped;
    _Atomic uint64_t active_ring_overruns;
    _Atomic uint64_t active_callback_ticks;
    _Atomic uint64_t active_callback_max_ticks;
    _Atomic uint64_t source_transition_discards;
    _Atomic uint64_t active_source_transition_discards;
} PcmAudioStats;

static PcmAudioStats g_pcm_stats;
static uint64_t g_pcm_stats_freq = 0;
static uint64_t g_pcm_stats_next_report = 0;
// Host-observer activity is an explicit classification supplied by the call
// adapter.  Do not infer it from pcm_codec_seen, sample values, or silence.
static _Atomic int g_pcm_activity_active;

static inline int pcm_activity_load(void)
{
    return atomic_load_explicit(&g_pcm_activity_active, memory_order_relaxed) != 0;
}

void gui_pcm_activity(int active)
{
    int want = active ? 1 : 0;
    int previous = atomic_exchange_explicit(&g_pcm_activity_active, want,
                                            memory_order_acq_rel);
    if (want && !previous && g_gui_audio_stats)
        atomic_fetch_add_explicit(&g_pcm_stats.active_windows, 1u,
                                  memory_order_relaxed);
}

static inline unsigned pcm_head_load(void)
{
    return atomic_load_explicit(&g_pcm_head, memory_order_acquire);
}

static inline unsigned pcm_tail_load(void)
{
    return atomic_load_explicit(&g_pcm_tail, memory_order_acquire);
}

static inline void pcm_head_store(unsigned value)
{
    atomic_store_explicit(&g_pcm_head, value, memory_order_release);
}

static inline void pcm_tail_store(unsigned value)
{
    atomic_store_explicit(&g_pcm_tail, value, memory_order_release);
}

// Reset diagnostics while the SDL output callback is excluded by the caller's
// SDL_LockAudioDevice() (the emulation producer is quiescent at reset points).
// Ring indices are intentionally not reset here; gui_reset discards queued
// samples by advancing tail to the current producer head after this helper.
static void pcm_stats_reset_counters(void)
{
    atomic_store_explicit(&g_pcm_activity_active, 0, memory_order_release);
    g_audio_last_codec_seen = 0;
    g_audio_published_codec_seen = -1;
    atomic_store_explicit(&g_audio_source_anchor,
                          atomic_load_explicit(&g_pcm_head, memory_order_relaxed),
                          memory_order_relaxed);
    atomic_store_explicit(&g_pcm_stats.produced, 0u, memory_order_relaxed);
    atomic_store_explicit(&g_pcm_stats.dropped, 0u, memory_order_relaxed);
    atomic_store_explicit(&g_pcm_stats.ring_overruns, 0u, memory_order_relaxed);
    atomic_store_explicit(&g_pcm_stats.callbacks, 0u, memory_order_relaxed);
    atomic_store_explicit(&g_pcm_stats.callback_samples, 0u, memory_order_relaxed);
    atomic_store_explicit(&g_pcm_stats.consumer_samples, 0u, memory_order_relaxed);
    atomic_store_explicit(&g_pcm_stats.underrun_samples, 0u, memory_order_relaxed);
    atomic_store_explicit(&g_pcm_stats.underrun_nonempty_samples, 0u, memory_order_relaxed);
    atomic_store_explicit(&g_pcm_stats.underrun_postprime_samples, 0u, memory_order_relaxed);
    atomic_store_explicit(&g_pcm_stats.underrun_preprime_samples, 0u, memory_order_relaxed);
    atomic_store_explicit(&g_pcm_stats.latency_drop_events, 0u, memory_order_relaxed);
    atomic_store_explicit(&g_pcm_stats.fill_sum, 0u, memory_order_relaxed);
    atomic_store_explicit(&g_pcm_stats.fill_observations, 0u, memory_order_relaxed);
    atomic_store_explicit(&g_pcm_stats.queue_max_samples, 0u, memory_order_relaxed);
    atomic_store_explicit(&g_pcm_stats.callback_ticks, 0u, memory_order_relaxed);
    atomic_store_explicit(&g_pcm_stats.callback_max_ticks, 0u, memory_order_relaxed);
    atomic_store_explicit(&g_pcm_stats.min_fill, PCMRING_SZ, memory_order_relaxed);
    atomic_store_explicit(&g_pcm_stats.max_fill, 0u, memory_order_relaxed);
    atomic_store_explicit(&g_pcm_stats.active_windows, 0u, memory_order_relaxed);
    atomic_store_explicit(&g_pcm_stats.active_callbacks, 0u, memory_order_relaxed);
    atomic_store_explicit(&g_pcm_stats.active_callback_samples, 0u, memory_order_relaxed);
    atomic_store_explicit(&g_pcm_stats.active_postprime_underrun_samples, 0u,
                          memory_order_relaxed);
    atomic_store_explicit(&g_pcm_stats.active_dropped, 0u, memory_order_relaxed);
    atomic_store_explicit(&g_pcm_stats.active_ring_overruns, 0u, memory_order_relaxed);
    atomic_store_explicit(&g_pcm_stats.active_callback_ticks, 0u, memory_order_relaxed);
    atomic_store_explicit(&g_pcm_stats.active_callback_max_ticks, 0u, memory_order_relaxed);
    atomic_store_explicit(&g_pcm_stats.source_transition_discards, 0u, memory_order_relaxed);
    atomic_store_explicit(&g_pcm_stats.active_source_transition_discards, 0u,
                          memory_order_relaxed);
    g_pcm_stats_next_report = 0;
}

static void pcm_stats_fill(unsigned fill)
{
    unsigned old;
    if (!g_gui_audio_stats) return;
    atomic_fetch_add_explicit(&g_pcm_stats.fill_sum, fill, memory_order_relaxed);
    atomic_fetch_add_explicit(&g_pcm_stats.fill_observations, 1u, memory_order_relaxed);
    old = atomic_load_explicit(&g_pcm_stats.min_fill, memory_order_relaxed);
    while (fill < old && !atomic_compare_exchange_weak_explicit(
               &g_pcm_stats.min_fill, &old, fill, memory_order_relaxed,
               memory_order_relaxed)) { }
    old = atomic_load_explicit(&g_pcm_stats.max_fill, memory_order_relaxed);
    while (fill > old && !atomic_compare_exchange_weak_explicit(
               &g_pcm_stats.max_fill, &old, fill, memory_order_relaxed,
               memory_order_relaxed)) { }
}

static void pcm_stats_queue(unsigned samples)
{
    unsigned old;
    if (!g_gui_audio_stats) return;
    old = atomic_load_explicit(&g_pcm_stats.queue_max_samples, memory_order_relaxed);
    while (samples > old && !atomic_compare_exchange_weak_explicit(
               &g_pcm_stats.queue_max_samples, &old, samples, memory_order_relaxed,
               memory_order_relaxed)) { }
}

static void pcm_stats_report(const char *where)
{
    uint64_t callbacks, samples, consumers, underruns, nonempty, postprime, preprime;
    uint64_t produced, dropped, overruns, latency_drop_events, ticks, max_ticks;
    uint64_t fill_sum, fill_obs;
    uint64_t active_windows, active_callbacks, active_samples, active_postprime;
    uint64_t active_dropped, active_overruns, active_ticks, active_max_ticks;
    uint64_t transition_discards, active_transition_discards;
    unsigned min_fill, max_fill, queue_max;
    double avg_ms = 0.0, max_ms = 0.0, active_avg_ms = 0.0, active_max_ms = 0.0;
    double avg_fill = 0.0, ring_latency_ms = 0.0;
    if (!g_gui_audio_stats) return;
    callbacks = atomic_load_explicit(&g_pcm_stats.callbacks, memory_order_relaxed);
    samples = atomic_load_explicit(&g_pcm_stats.callback_samples, memory_order_relaxed);
    consumers = atomic_load_explicit(&g_pcm_stats.consumer_samples, memory_order_relaxed);
    underruns = atomic_load_explicit(&g_pcm_stats.underrun_samples, memory_order_relaxed);
    nonempty = atomic_load_explicit(&g_pcm_stats.underrun_nonempty_samples, memory_order_relaxed);
    postprime = atomic_load_explicit(&g_pcm_stats.underrun_postprime_samples, memory_order_relaxed);
    preprime = atomic_load_explicit(&g_pcm_stats.underrun_preprime_samples, memory_order_relaxed);
    produced = atomic_load_explicit(&g_pcm_stats.produced, memory_order_relaxed);
    dropped = atomic_load_explicit(&g_pcm_stats.dropped, memory_order_relaxed);
    overruns = atomic_load_explicit(&g_pcm_stats.ring_overruns, memory_order_relaxed);
    latency_drop_events = atomic_load_explicit(&g_pcm_stats.latency_drop_events, memory_order_relaxed);
    fill_sum = atomic_load_explicit(&g_pcm_stats.fill_sum, memory_order_relaxed);
    fill_obs = atomic_load_explicit(&g_pcm_stats.fill_observations, memory_order_relaxed);
    queue_max = atomic_load_explicit(&g_pcm_stats.queue_max_samples, memory_order_relaxed);
    ticks = atomic_load_explicit(&g_pcm_stats.callback_ticks, memory_order_relaxed);
    max_ticks = atomic_load_explicit(&g_pcm_stats.callback_max_ticks, memory_order_relaxed);
    min_fill = atomic_load_explicit(&g_pcm_stats.min_fill, memory_order_relaxed);
    max_fill = atomic_load_explicit(&g_pcm_stats.max_fill, memory_order_relaxed);
    active_windows = atomic_load_explicit(&g_pcm_stats.active_windows, memory_order_relaxed);
    active_callbacks = atomic_load_explicit(&g_pcm_stats.active_callbacks, memory_order_relaxed);
    active_samples = atomic_load_explicit(&g_pcm_stats.active_callback_samples, memory_order_relaxed);
    active_postprime = atomic_load_explicit(&g_pcm_stats.active_postprime_underrun_samples,
                                            memory_order_relaxed);
    active_dropped = atomic_load_explicit(&g_pcm_stats.active_dropped, memory_order_relaxed);
    active_overruns = atomic_load_explicit(&g_pcm_stats.active_ring_overruns, memory_order_relaxed);
    active_ticks = atomic_load_explicit(&g_pcm_stats.active_callback_ticks, memory_order_relaxed);
    active_max_ticks = atomic_load_explicit(&g_pcm_stats.active_callback_max_ticks, memory_order_relaxed);
    transition_discards = atomic_load_explicit(&g_pcm_stats.source_transition_discards,
                                               memory_order_relaxed);
    active_transition_discards = atomic_load_explicit(
        &g_pcm_stats.active_source_transition_discards, memory_order_relaxed);
    if (g_pcm_stats_freq) {
        avg_ms = callbacks ? (1000.0 * (double)ticks /
                              ((double)g_pcm_stats_freq * (double)callbacks)) : 0.0;
        max_ms = 1000.0 * (double)max_ticks / (double)g_pcm_stats_freq;
        active_avg_ms = active_callbacks ? (1000.0 * (double)active_ticks /
                                             ((double)g_pcm_stats_freq * (double)active_callbacks)) : 0.0;
        active_max_ms = 1000.0 * (double)active_max_ticks / (double)g_pcm_stats_freq;
    }
    if (fill_obs) avg_fill = (double)fill_sum / (double)fill_obs;
    // SDL's callback API does not expose the host's internal device queue
    // depth.  This is only the emulated PCM ring's high-water latency.
    ring_latency_ms = 1000.0 * (double)max_fill / (double)DCT3_CODEC_HZ;
    fprintf(stderr,
            "GUIAUDIO_STATS[%s]: produced=%llu dropped=%llu ring_overruns=%llu "
            "callbacks=%llu callback_samples=%llu consumer_samples=%llu "
            "underrun=%llu nonempty=%llu postprime=%llu preprime=%llu "
            "latency_drop_events=%llu fill=%u..%u avg=%.1f ring_latency_max=%.1fms "
            "callback_quantum_max=%u device_callback_quantum=%u callback_ms=%.3f(avg)/%.3f(max) "
            "active_windows=%llu active_callbacks=%llu active_callback_samples=%llu "
            "active_underrun_postprime=%llu active_dropped=%llu active_ring_overruns=%llu "
            "active_callback_ms=%.3f(avg)/%.3f(max) "
            "source_transition_discards=%llu active_source_transition_discards=%llu\n",
            where ? where : "summary", (unsigned long long)produced,
            (unsigned long long)dropped, (unsigned long long)overruns,
            (unsigned long long)callbacks, (unsigned long long)samples,
            (unsigned long long)consumers, (unsigned long long)underruns,
            (unsigned long long)nonempty, (unsigned long long)postprime,
            (unsigned long long)preprime, (unsigned long long)latency_drop_events,
            min_fill, max_fill, avg_fill, ring_latency_ms, queue_max, g_audio_queue_samples,
            avg_ms, max_ms, (unsigned long long)active_windows,
            (unsigned long long)active_callbacks, (unsigned long long)active_samples,
            (unsigned long long)active_postprime, (unsigned long long)active_dropped,
            (unsigned long long)active_overruns, active_avg_ms, active_max_ms,
            (unsigned long long)transition_discards,
            (unsigned long long)active_transition_discards);
}

static void pcm_stats_underrun(int postprime, int nonempty)
{
    int active;
    if (!g_gui_audio_stats) return;
    active = pcm_activity_load();
    atomic_fetch_add_explicit(&g_pcm_stats.underrun_samples, 1u, memory_order_relaxed);
    if (nonempty)
        atomic_fetch_add_explicit(&g_pcm_stats.underrun_nonempty_samples, 1u, memory_order_relaxed);
    if (postprime) {
        atomic_fetch_add_explicit(&g_pcm_stats.underrun_postprime_samples, 1u, memory_order_relaxed);
        if (active)
            atomic_fetch_add_explicit(&g_pcm_stats.active_postprime_underrun_samples, 1u,
                                      memory_order_relaxed);
    }
}

static void pcm_stats_preprime(unsigned samples)
{
    if (!g_gui_audio_stats || !samples) return;
    atomic_fetch_add_explicit(&g_pcm_stats.underrun_samples, samples, memory_order_relaxed);
    atomic_fetch_add_explicit(&g_pcm_stats.underrun_preprime_samples, samples, memory_order_relaxed);
}

static void pcm_stats_maybe_report(void)
{
    uint64_t now;
    if (!g_gui_audio_stats || !g_pcm_stats_freq) return;
    now = SDL_GetPerformanceCounter();
    if (!g_pcm_stats_next_report) g_pcm_stats_next_report = now + g_pcm_stats_freq * 5u;
    if (now < g_pcm_stats_next_report) return;
    pcm_stats_report("interval");
    do { g_pcm_stats_next_report += g_pcm_stats_freq * 5u; }
    while (g_pcm_stats_next_report <= now);
}

/* Host callback meters are opt-in with the co-simulation panel. */
static int g_gui_audio_meters;
static double g_gui_speaker_gain = 1.0;
static GuiAudioMeter g_speaker_meter;
static GuiInternetStatus g_internet_status;
static char g_internet_extension[33];

// Audio callback configuration is published as immutable atomic snapshots. The
// callback never dereferences the live Mad2 object while the emulation thread
// may be restoring/resetting it.
static _Atomic uint64_t g_audio_rate_bits;
static _Atomic int g_audio_codec_seen;
static _Atomic unsigned g_audio_cfg_seq;
static int g_audio_codec_published = 0;
static const Mad2* g_pcm_mixer_bound = NULL;
static GuiBuzzerPlayback g_buzzer_playback;
#ifndef DCT3_RELEASE
static GuiAudioTimeline g_timed_playback;
/* The audio callback may be running before attach. Use the SDL audio lock
 * whenever the main thread rebases or switches this host-bound state. */
static int g_timed_playback_active;
static int g_timed_buzzer_pending;
static uint32_t g_timed_mix_rate;
static void gui_timed_buzzer(uint64_t cycle, uint16_t divider, uint8_t enabled);
#endif

static void gui_buzzer_control(uint64_t cycle, uint16_t divider, uint8_t enabled)
{
    if (!gui_buzzer_playback_push(&g_buzzer_playback,
                                  (BuzzerControl){cycle, divider, enabled}) && g_gui_audio_stats)
        atomic_fetch_add_explicit(&g_pcm_stats.dropped, 1u, memory_order_relaxed);
#ifndef DCT3_RELEASE
    if (g_timed_playback_active)
        gui_timed_buzzer(cycle, divider, enabled);
#endif
}

void gui_buzzer_playback_attach(Mad2 *m)
{
    if (!m || !g_audio_dev) return;
    SDL_LockAudioDevice(g_audio_dev);
    gui_buzzer_playback_reset(&g_buzzer_playback, m->rtc_mono);
    emu_set_buzzer_sink(m, gui_buzzer_control);
    (void)gui_buzzer_playback_push(&g_buzzer_playback,
        (BuzzerControl){m->rtc_mono, emu_buzzer_div(m), (uint8_t)emu_buzzer_on(m)});
    m->audio_last_cyc = (m->rtc_mono * (uint64_t)EMU_AUDIO_HZ) / 13000000u;
    g_pcm_mixer_bound = m;
    SDL_UnlockAudioDevice(g_audio_dev);
}
// emu_audio_render() owns an emulated-time cursor. A GUI sink may be attached
// after restoring a snapshot whose cursor predates the restored clock; establish
// the cursor at the attach point so the host does not replay stale PCM in a burst.
static void pcm_mixer_sync_on_attach(Mad2* m)
{
    uint64_t target;
    if (!m || m->pcm_sink != gui_pcm_sink) return;
    target = (m->rtc_mono * (uint64_t)EMU_AUDIO_HZ) / 13000000u;
    if (g_pcm_mixer_bound != m) {
        m->audio_last_cyc = target;
        gui_buzzer_playback_attach(m);
        g_pcm_mixer_bound = m;
    } else if (m->audio_last_cyc > target) {
        // Warm-reboot/snapshot restore can move rtc_mono backwards while the
        // host mixer cursor remains from the previous run.
        m->audio_last_cyc = target;
        gui_buzzer_playback_attach(m);
    }
}

// Codec playback is a host-only time stretcher and resampler. At realtime,
// waveform alignment preserves speech without chasing ordinary producer bursts.
// The 60ms base cushion grows for measured bursts, up to 150ms. HLE keeps its
// independent plain resampler; the buzzer remains a device-clock voice.
#define PLAIN_PRIME 2048u  // ~43ms at the 48kHz HLE rate
static GuiAudioPlayback g_codec_playback;
static int16_t  g_plain_last = 0;
static int      g_plain_primed = 0;
static double   g_plain_rphase = 0.0;

// Reset the host consumer at a source-mode epoch boundary.  `anchor` is the
// value captured by audio_cfg_snapshot() under the same seqlock as codec_seen;
// never reload the mutable publication anchor after that snapshot.
static unsigned audio_source_transition_reset(int codec_seen, unsigned anchor,
                                              unsigned *head, unsigned *tail,
                                              unsigned *tail_start)
{
    // The initial head snapshot may have preceded the producer's config
    // publication.  Refresh it after the seqlock snapshot so the anchor is
    // never mistaken for a wrapped/future position.
    *head = pcm_head_load();
    unsigned old_tail = *tail;
    unsigned available = *head - anchor;

    // The publication anchor is the producer head immediately before the new
    // source's first sample.  If a callback raced far enough behind that the
    // anchor is no longer in the bounded ring window, use the current head;
    // never walk backwards into wrapped/overwritten data.
    if (available > PCMRING_SZ)
        anchor = *head;
    *tail = anchor;
    *tail_start = anchor;       // skipped old-source samples are not consumers

    gui_audio_playback_reset(&g_codec_playback, anchor);
    g_plain_last = 0;
    g_plain_primed = 0;
    g_plain_rphase = 0.0;
    g_audio_last_codec_seen = codec_seen ? 1 : 0;
    {
        unsigned skipped = anchor - old_tail;
        return skipped <= PCMRING_SZ ? skipped : 0u;
    }
}

static void audio_cfg_publish(double rate, int codec_seen)
{
    uint64_t bits;
    int mode = codec_seen ? 1 : 0;
    memcpy(&bits, &rate, sizeof bits);
    atomic_fetch_add_explicit(&g_audio_cfg_seq, 1u, memory_order_acq_rel);
    // The source boundary is immutable for this mode epoch.  gui_frame()
    // republishes the rate every frame, so updating the anchor unconditionally
    // would let the callback discard a valid prefix of the current stream.
    if (mode != g_audio_published_codec_seen) {
        unsigned anchor = atomic_load_explicit(&g_pcm_head, memory_order_acquire);
        atomic_store_explicit(&g_audio_source_anchor, anchor, memory_order_relaxed);
        g_audio_published_codec_seen = mode;
    }
    atomic_store_explicit(&g_audio_rate_bits, bits, memory_order_relaxed);
    atomic_store_explicit(&g_audio_codec_seen, mode, memory_order_relaxed);
    atomic_fetch_add_explicit(&g_audio_cfg_seq, 1u, memory_order_release);
}

static void audio_ring_push(int16_t sample);

#ifndef DCT3_RELEASE
static void gui_timed_buzzer(uint64_t cycle, uint16_t divider, uint8_t enabled)
{
    g_timed_buzzer_pending = !gui_audio_timeline_buzz(
        &g_timed_playback, (GuiTimelineBuzz){cycle, divider, enabled});
    if (g_timed_buzzer_pending && g_gui_audio_stats)
        atomic_fetch_add_explicit(&g_pcm_stats.dropped, 1u, memory_order_relaxed);
}

int gui_timed_playback_available(int codec_capture_requested)
{
    return g_audio_dev && env_enabled("GUI_AUDIO_TIMELINE", 0) &&
           !codec_capture_requested && !gui_speaker_interference_strength();
}

void gui_timed_playback_attach(struct Dct3Machine *mach)
{
    Mad2 *m = &mach->mad2;
    SDL_LockAudioDevice(g_audio_dev);
    gui_audio_timeline_reset(&g_timed_playback, m->rtc_mono);
    g_timed_playback.external_buzzer = 1;
    g_pcm_mixer_bound = m;
    g_timed_mix_rate = 0;
    emu_set_buzzer_sink(m, gui_buzzer_control);
    gui_timed_buzzer(m->rtc_mono, m->buzz_div, m->buzz_on);
    g_timed_playback_active = 1;
    SDL_UnlockAudioDevice(g_audio_dev);
}

void gui_timed_codec_sample(uint64_t cycle, uint32_t rate, int16_t sample)
{
    if (!gui_audio_timeline_codec(&g_timed_playback,
                                  (GuiTimelineCodec){cycle, rate, sample}) &&
        g_gui_audio_stats)
        atomic_fetch_add_explicit(&g_pcm_stats.dropped, 1u, memory_order_relaxed);
}

void gui_timed_codec_frontier(uint64_t cycle)
{
    gui_audio_timeline_commit_codec(&g_timed_playback, cycle);
}

static void gui_mix_timed_playback(unsigned device_samples)
{
    /* Use the existing time-stretch buffer and its normal resampling path.
     * The audio thread owns both ends of this mixed ring in timed mode. */
    unsigned fill = pcm_head_load() - pcm_tail_load();
    unsigned target = device_samples * 3u;
    unsigned budget = fill < target ? target - fill : 0u;
    if (budget > 4096u)
        budget = 4096u;
    for (unsigned i = 0; i < budget; ++i) {
        int16_t sample;
        uint32_t rate;
        int codec_seen;
        if (!gui_audio_timeline_sample(&g_timed_playback, &sample,
                                       &rate, &codec_seen))
            break;
        if (rate != g_timed_mix_rate ||
            codec_seen != g_audio_published_codec_seen) {
            audio_cfg_publish(rate, codec_seen);
            g_timed_mix_rate = rate;
        }
        audio_ring_push(sample);
    }
}
#endif

static void audio_cfg_snapshot(double *rate, int *codec_seen, unsigned *anchor)
{
    unsigned a, b;
    uint64_t bits;
    do {
        a = atomic_load_explicit(&g_audio_cfg_seq, memory_order_acquire);
        bits = atomic_load_explicit(&g_audio_rate_bits, memory_order_relaxed);
        *codec_seen = atomic_load_explicit(&g_audio_codec_seen, memory_order_relaxed);
        *anchor = atomic_load_explicit(&g_audio_source_anchor, memory_order_relaxed);
        b = atomic_load_explicit(&g_audio_cfg_seq, memory_order_acquire);
    } while ((a != b) || (a & 1u));
    memcpy(rate, &bits, sizeof *rate);
}

static void audio_cb(void* ud, Uint8* stream, int len) {
    (void)ud;
    int16_t* out = (int16_t*)stream;
    int n = len / (int)sizeof(int16_t);
    uint64_t cb_started = g_gui_audio_stats ? SDL_GetPerformanceCounter() : 0;
    int active = g_gui_audio_stats ? pcm_activity_load() : 0;
#ifndef DCT3_RELEASE
    if (g_timed_playback_active)
        gui_mix_timed_playback((unsigned)n);
#endif
    unsigned head = pcm_head_load();                     // producer snapshot (published with the data)
    unsigned tail = pcm_tail_load();                     // consumer-owned; publish once per callback
    unsigned tail_start = tail;
    // These were callback-local statics; globals let gui_reset re-arm them while
    // SDL_LockAudioDevice excludes the callback.

    if (g_gui_audio_stats) {
        atomic_fetch_add_explicit(&g_pcm_stats.callbacks, 1u, memory_order_relaxed);
        atomic_fetch_add_explicit(&g_pcm_stats.callback_samples, (uint64_t)(n > 0 ? n : 0),
                                  memory_order_relaxed);
        if (active) {
            atomic_fetch_add_explicit(&g_pcm_stats.active_callbacks, 1u, memory_order_relaxed);
            atomic_fetch_add_explicit(&g_pcm_stats.active_callback_samples,
                                      (uint64_t)(n > 0 ? n : 0), memory_order_relaxed);
        }
        pcm_stats_queue((unsigned)(n > 0 ? n : 0));
        pcm_stats_fill(head - tail);
    }

    double in_rate;
    int codec_seen;
    unsigned source_anchor;
    audio_cfg_snapshot(&in_rate, &codec_seen, &source_anchor);
    if (codec_seen != g_audio_last_codec_seen) {
        unsigned skipped = audio_source_transition_reset(codec_seen, source_anchor,
                                                         &head, &tail, &tail_start);
        if (skipped && g_gui_audio_stats) {
            atomic_fetch_add_explicit(&g_pcm_stats.source_transition_discards,
                                      skipped, memory_order_relaxed);
            if (active)
                atomic_fetch_add_explicit(
                    &g_pcm_stats.active_source_transition_discards,
                    skipped, memory_order_relaxed);
        }
    }
    if (in_rate <= 0.0) in_rate = (double)DCT3_CODEC_HZ;
    double rr = in_rate / (double)AUDIO_DEV_HZ;          // input samples per device sample

    // --- Realtime HLE source (buzzer / DSP tone): plain resample, no WSOLA ---------------
    if (!codec_seen) {
        if (!g_plain_primed) {                            // small cushion so per-frame burst jitter can't underrun
            if ((unsigned)(head - tail) >= PLAIN_PRIME) g_plain_primed = 1;
            else {
                for (int i = 0; i < n; i++) out[i] = 0;
                pcm_stats_preprime((unsigned)(n > 0 ? n : 0));
                pcm_tail_store(tail);
                goto audio_stats_done;
            }
        }
        for (int i = 0; i < n; i++) {
            if ((unsigned)(head - tail) >= 2u) {
                int16_t a = g_pcm_ring[tail & PCMRING_MASK];
                int16_t b = g_pcm_ring[(tail + 1u) & PCMRING_MASK];
                int32_t s = (int32_t)(a + (int32_t)((double)(b - a) * g_plain_rphase));
                g_plain_last = (int16_t)s; out[i] = (int16_t)s;
                g_plain_rphase += rr;
                while (g_plain_rphase >= 1.0 && (unsigned)(head - tail) >= 2u) { g_plain_rphase -= 1.0; tail++; }
            } else {                                     // stall (source streams constantly, so an empty
                g_plain_last = (int16_t)((g_plain_last * 31) / 32); // ring = emulator paused/behind: fade + re-prime
                out[i] = g_plain_last;
                pcm_stats_underrun(1, (unsigned)(head - tail) != 0u);
                if (g_plain_last == 0) { g_plain_primed = 0; g_plain_rphase = 0.0; }
            }
        }
        pcm_tail_store(tail);
        goto audio_stats_done;
    }

    GuiAudioPlaybackMetrics metrics;
    tail = gui_audio_playback_render(&g_codec_playback, g_pcm_ring, PCMRING_SZ,
        head, in_rate, AUDIO_DEV_HZ, out, (unsigned)(n > 0 ? n : 0), &metrics);
    pcm_tail_store(tail);
    pcm_stats_preprime(metrics.preprime_samples);
    if (g_gui_audio_stats && metrics.underrun_samples) {
        atomic_fetch_add_explicit(&g_pcm_stats.underrun_samples,
            metrics.underrun_samples, memory_order_relaxed);
        atomic_fetch_add_explicit(&g_pcm_stats.underrun_nonempty_samples,
            metrics.nonempty_underrun_samples, memory_order_relaxed);
        atomic_fetch_add_explicit(&g_pcm_stats.underrun_postprime_samples,
            metrics.underrun_samples, memory_order_relaxed);
        if (active)
            atomic_fetch_add_explicit(&g_pcm_stats.active_postprime_underrun_samples,
                metrics.underrun_samples, memory_order_relaxed);
    }

audio_stats_done: rf_sideband_queue_mix(out, (unsigned)(n > 0 ? n : 0));
    gui_buzzer_playback_mix(&g_buzzer_playback, out, (unsigned)(n > 0 ? n : 0));
    gui_audio_playback_gain(out, (unsigned)(n > 0 ? n : 0), g_gui_speaker_gain);
    if (g_gui_audio_meters)
        gui_audio_meter_push(&g_speaker_meter, out, (size_t)(n > 0 ? n : 0));
    if (g_gui_audio_stats) {
        atomic_fetch_add_explicit(&g_pcm_stats.consumer_samples,
                                  (uint64_t)(tail - tail_start), memory_order_relaxed);
        uint64_t elapsed = SDL_GetPerformanceCounter() - cb_started;
        uint64_t old = atomic_load_explicit(&g_pcm_stats.callback_max_ticks, memory_order_relaxed);
        atomic_fetch_add_explicit(&g_pcm_stats.callback_ticks, elapsed, memory_order_relaxed);
        while (elapsed > old && !atomic_compare_exchange_weak_explicit(
                   &g_pcm_stats.callback_max_ticks, &old, elapsed,
                   memory_order_relaxed, memory_order_relaxed)) { }
        if (active) {
            atomic_fetch_add_explicit(&g_pcm_stats.active_callback_ticks, elapsed,
                                      memory_order_relaxed);
            old = atomic_load_explicit(&g_pcm_stats.active_callback_max_ticks,
                                       memory_order_relaxed);
            while (elapsed > old && !atomic_compare_exchange_weak_explicit(
                       &g_pcm_stats.active_callback_max_ticks, &old, elapsed,
                       memory_order_relaxed, memory_order_relaxed)) { }
        }
        pcm_stats_fill(head - tail);
    }
}

static void audio_open(void) {
    const char* e = getenv("GUIAUDIO");
    int pipewire_hint;
    if (e && atoi(e) == 0) return;                   // explicitly disabled
    pipewire_hint = gui_audio_prefer_pipewire();
    if (SDL_InitSubSystem(SDL_INIT_AUDIO) != 0) {
        if (pipewire_hint) {
            gui_audio_clear_pipewire_hint();
            if (SDL_InitSubSystem(SDL_INIT_AUDIO) == 0)
                goto audio_subsystem_ready;
        }
        fprintf(stderr, "GUI: audio init failed (%s) — silent\n", SDL_GetError());
        return;
    }
audio_subsystem_ready:
    SDL_AudioSpec want, have;
    SDL_zero(want);
    want.freq = (int)AUDIO_DEV_HZ;   // native 48 kHz; resample codec->device in audio_cb
    want.format = AUDIO_S16SYS;
    want.channels = 1;
    want.samples = 1024;
    want.callback = audio_cb;
    g_audio_dev = SDL_OpenAudioDevice(NULL, 0, &want, &have, 0);
    if (!g_audio_dev && pipewire_hint) {
        // A compiled PipeWire backend may still have no runtime sink.  Retry
        // SDL's normal driver selection before degrading to silent output.
        SDL_QuitSubSystem(SDL_INIT_AUDIO);
        gui_audio_clear_pipewire_hint();
        if (SDL_InitSubSystem(SDL_INIT_AUDIO) == 0)
            g_audio_dev = SDL_OpenAudioDevice(NULL, 0, &want, &have, 0);
    }
    if (!g_audio_dev) {
        fprintf(stderr, "GUI: no audio device (%s) — silent\n", SDL_GetError());
        return;
    }
    g_audio_queue_samples = (unsigned)(have.samples > 0 ? have.samples : want.samples);
    SDL_PauseAudioDevice(g_audio_dev, 0);             // start pulling
    fprintf(stderr, "GUI: audio %d Hz mono S16 (PCM earpiece)\n", have.freq);
}

void gui_pcm_sink(struct Mad2* m, int ch, int16_t sample) {
    if (!g_audio_dev) return;
    if (ch == 2) { rf_sideband_queue_push(sample); return; } if (ch != 1) return; // earpiece (ch1)
    if (m && m->pcm_codec_seen && !g_audio_codec_published) {
        audio_cfg_publish(m->pcm_rate > 0.0 ? m->pcm_rate : (double)DCT3_CODEC_HZ, 1);
        g_audio_codec_published = 1;
    }
    audio_ring_push(sample);
}

static void audio_ring_push(int16_t sample)
{
    unsigned head = atomic_load_explicit(&g_pcm_head, memory_order_relaxed);
    unsigned tail = pcm_tail_load();
    if ((unsigned)(head - tail) >= PCMRING_SZ - 1u) { // full -> drop
        if (g_gui_audio_stats) {
            atomic_fetch_add_explicit(&g_pcm_stats.dropped, 1u, memory_order_relaxed);
            atomic_fetch_add_explicit(&g_pcm_stats.ring_overruns, 1u, memory_order_relaxed);
            if (pcm_activity_load()) {
                atomic_fetch_add_explicit(&g_pcm_stats.active_dropped, 1u,
                                          memory_order_relaxed);
                atomic_fetch_add_explicit(&g_pcm_stats.active_ring_overruns, 1u,
                                          memory_order_relaxed);
            }
        }
        return;
    }
    g_pcm_ring[head & PCMRING_MASK] = sample;
    pcm_head_store(head + 1u);                        // publish after the write
    if (g_gui_audio_stats)
        atomic_fetch_add_explicit(&g_pcm_stats.produced, 1u, memory_order_relaxed);
}

uint16_t gui_speaker_interference_strength(void) { static int v = -1; if (v < 0) v = env_enabled("GSM_SPEAKER_INTERFERENCE", 0); return v ? 2600u : 0u; }

void gui_internet_status(GuiInternetStatus status)
{
    g_internet_status = status; /* frontend presentation thread only */
}

static void gui_window_title_update(void)
{
    char title[sizeof DCT3_WIN_TITLE + sizeof g_internet_extension + 16u];
    snprintf(title, sizeof title, "%s%s%s%s",
             g_internet_extension[0] ? "Ext " : "", g_internet_extension,
             g_internet_extension[0] ? " - " : "", DCT3_WIN_TITLE);
    if (g_win) SDL_SetWindowTitle(g_win, title);
}

void gui_internet_extension(const char *extension)
{
    char clean[sizeof g_internet_extension] = {0};
    if (extension) for (unsigned i = 0; i + 1u < sizeof clean && extension[i]; ++i)
        clean[i] = (unsigned char)extension[i] >= 32u &&
                   (unsigned char)extension[i] < 127u ? extension[i] : '?';
    if (!strcmp(clean, g_internet_extension)) return;
    memcpy(g_internet_extension, clean, sizeof clean);
    gui_window_title_update();
}

static void gui_host_status_update(void)
{
    GuiHostStatus *host = &g_rf_monitor.host;
    gui_mic_status(host);
    host->speaker_peak = gui_audio_meter_take(&g_speaker_meter);
    host->speaker_enabled = g_audio_dev != 0;
    host->internet = g_internet_status;
    memcpy(host->internet_extension, g_internet_extension, sizeof host->internet_extension);
    g_rf_monitor.panel_dirty = 1;
}

// DIAGNOSTIC: GUI_PCMTEST=<file.pcm> plays a raw int16-LE codec-rate capture through the
// EXACT consumption path (ring -> feedback resampler -> SDL device) with NO emulator core
// running. It isolates "is the artefact in the GUI consumption, or in the core's bursty
// vsync-paced production?" The file is looped continuously. Production is emulated by a
// wall-clock feeder at the codec rate (emu_pcm_rate fallback DCT3_CODEC_HZ):
//   STEADY (default)        — smooth feed: ideal production. Clean here => consumption is fine.
//   GUI_PCMTEST_BURST=1     — push a ~16 ms chunk then idle 16 ms: mimics the GUI run-loop
//                             stepping ~a frame then blocking on vsync (the suspected starver).
// Returns 1 if the test ran (caller should exit without booting), 0 if GUI_PCMTEST is unset.
int gui_pcm_selftest(void) {
    const char* path = getenv("GUI_PCMTEST");
    if (!path || !*path) return 0;
    if (!g_audio_dev) { fprintf(stderr, "PCMTEST: no audio device — cannot run\n"); return 1; }
    FILE* f = fopen(path, "rb");
    if (!f) { fprintf(stderr, "PCMTEST: cannot open %s\n", path); return 1; }
    fseek(f, 0, SEEK_END); long bytes = ftell(f); fseek(f, 0, SEEK_SET);
    size_t N = (bytes > 0) ? (size_t)bytes / 2u : 0u;
    int16_t* buf = (N > 0) ? (int16_t*)malloc(N * sizeof(int16_t)) : NULL;
    if (!buf || fread(buf, 2, N, f) != N) { fprintf(stderr, "PCMTEST: read failed\n"); fclose(f); free(buf); return 1; }
    fclose(f);
    int burst = getenv("GUI_PCMTEST_BURST") ? 1 : 0;
    double rate = (double)DCT3_CODEC_HZ;                 // codec/producer rate
    audio_cfg_publish((double)DCT3_CODEC_HZ, 1); // force WSOLA path in test
    g_audio_codec_published = 1;
    fprintf(stderr, "PCMTEST: %zu samples from %s, looping at %.0f Hz%s. ESC / close window to stop.\n",
            N, path, rate, burst ? "  [BURST: mimics vsync-paced core]" : "  [STEADY production]");
    size_t pos = 0;
    double t0 = (double)SDL_GetTicks();
    double pushed = 0.0;                                 // samples fed so far
    int running = 1;
    while (running) {
        SDL_Event e;
        while (SDL_PollEvent(&e)) {
            if (e.type == SDL_QUIT) running = 0;
            if (e.type == SDL_KEYDOWN && e.key.keysym.sym == SDLK_ESCAPE) running = 0;
        }
        double now = (double)SDL_GetTicks();
        double due = (now - t0) * rate / 1000.0;         // samples that should have been produced by now
        long want = (long)(due - pushed);
        for (long i = 0; i < want; i++) {                // feed (one burst per wake in BURST mode)
            unsigned head = atomic_load_explicit(&g_pcm_head, memory_order_relaxed);
            unsigned tail = pcm_tail_load();
            if ((unsigned)(head - tail) < PCMRING_SZ - 1u) {
                g_pcm_ring[head & PCMRING_MASK] = buf[pos];
                pcm_head_store(head + 1u);
                if (g_gui_audio_stats)
                    atomic_fetch_add_explicit(&g_pcm_stats.produced, 1u, memory_order_relaxed);
            } else if (g_gui_audio_stats) {
                atomic_fetch_add_explicit(&g_pcm_stats.dropped, 1u, memory_order_relaxed);
                atomic_fetch_add_explicit(&g_pcm_stats.ring_overruns, 1u, memory_order_relaxed);
                if (pcm_activity_load()) {
                    atomic_fetch_add_explicit(&g_pcm_stats.active_dropped, 1u,
                                              memory_order_relaxed);
                    atomic_fetch_add_explicit(&g_pcm_stats.active_ring_overruns, 1u,
                                              memory_order_relaxed);
                }
            }
            pos = (pos + 1u) % N;
        }
        if (want > 0) pushed += (double)want;
        SDL_Delay(burst ? 16u : 2u);                     // STEADY: smooth; BURST: ~one vsync frame
    }
    free(buf);
    fprintf(stderr, "PCMTEST: stopped.\n");
    return 1;
}

// Track held keys so we only pulse the IRQ on a real edge (and release on keyup).
// Indexed by SDL scancode-ish small table built from KMAP below.

// --- Embedded 8x8 ASCII bitmap font (public domain, Daniel Hepper's font8x8,
// "basic" Latin set 0x20-0x7F). Each glyph is 8 bytes; bit set (LSB = leftmost
// column) = a lit pixel. Only the printable range we need is included. -------
static const unsigned char FONT8X8[96][8] = {
    {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00}, // U+0020 (space)
    {0x18,0x3C,0x3C,0x18,0x18,0x00,0x18,0x00}, // U+0021 (!)
    {0x36,0x36,0x00,0x00,0x00,0x00,0x00,0x00}, // U+0022 (")
    {0x36,0x36,0x7F,0x36,0x7F,0x36,0x36,0x00}, // U+0023 (#)
    {0x0C,0x3E,0x03,0x1E,0x30,0x1F,0x0C,0x00}, // U+0024 ($)
    {0x00,0x63,0x33,0x18,0x0C,0x66,0x63,0x00}, // U+0025 (%)
    {0x1C,0x36,0x1C,0x6E,0x3B,0x33,0x6E,0x00}, // U+0026 (&)
    {0x06,0x06,0x03,0x00,0x00,0x00,0x00,0x00}, // U+0027 (')
    {0x18,0x0C,0x06,0x06,0x06,0x0C,0x18,0x00}, // U+0028 (()
    {0x06,0x0C,0x18,0x18,0x18,0x0C,0x06,0x00}, // U+0029 ())
    {0x00,0x66,0x3C,0xFF,0x3C,0x66,0x00,0x00}, // U+002A (*)
    {0x00,0x0C,0x0C,0x3F,0x0C,0x0C,0x00,0x00}, // U+002B (+)
    {0x00,0x00,0x00,0x00,0x00,0x0C,0x0C,0x06}, // U+002C (,)
    {0x00,0x00,0x00,0x3F,0x00,0x00,0x00,0x00}, // U+002D (-)
    {0x00,0x00,0x00,0x00,0x00,0x0C,0x0C,0x00}, // U+002E (.)
    {0x60,0x30,0x18,0x0C,0x06,0x03,0x01,0x00}, // U+002F (/)
    {0x3E,0x63,0x73,0x7B,0x6F,0x67,0x3E,0x00}, // U+0030 (0)
    {0x0C,0x0E,0x0C,0x0C,0x0C,0x0C,0x3F,0x00}, // U+0031 (1)
    {0x1E,0x33,0x30,0x1C,0x06,0x33,0x3F,0x00}, // U+0032 (2)
    {0x1E,0x33,0x30,0x1C,0x30,0x33,0x1E,0x00}, // U+0033 (3)
    {0x38,0x3C,0x36,0x33,0x7F,0x30,0x78,0x00}, // U+0034 (4)
    {0x3F,0x03,0x1F,0x30,0x30,0x33,0x1E,0x00}, // U+0035 (5)
    {0x1C,0x06,0x03,0x1F,0x33,0x33,0x1E,0x00}, // U+0036 (6)
    {0x3F,0x33,0x30,0x18,0x0C,0x0C,0x0C,0x00}, // U+0037 (7)
    {0x1E,0x33,0x33,0x1E,0x33,0x33,0x1E,0x00}, // U+0038 (8)
    {0x1E,0x33,0x33,0x3E,0x30,0x18,0x0E,0x00}, // U+0039 (9)
    {0x00,0x0C,0x0C,0x00,0x00,0x0C,0x0C,0x00}, // U+003A (:)
    {0x00,0x0C,0x0C,0x00,0x00,0x0C,0x0C,0x06}, // U+003B (;)
    {0x18,0x0C,0x06,0x03,0x06,0x0C,0x18,0x00}, // U+003C (<)
    {0x00,0x00,0x3F,0x00,0x00,0x3F,0x00,0x00}, // U+003D (=)
    {0x06,0x0C,0x18,0x30,0x18,0x0C,0x06,0x00}, // U+003E (>)
    {0x1E,0x33,0x30,0x18,0x0C,0x00,0x0C,0x00}, // U+003F (?)
    {0x3E,0x63,0x7B,0x7B,0x7B,0x03,0x1E,0x00}, // U+0040 (@)
    {0x0C,0x1E,0x33,0x33,0x3F,0x33,0x33,0x00}, // U+0041 (A)
    {0x3F,0x66,0x66,0x3E,0x66,0x66,0x3F,0x00}, // U+0042 (B)
    {0x3C,0x66,0x03,0x03,0x03,0x66,0x3C,0x00}, // U+0043 (C)
    {0x1F,0x36,0x66,0x66,0x66,0x36,0x1F,0x00}, // U+0044 (D)
    {0x7F,0x46,0x16,0x1E,0x16,0x46,0x7F,0x00}, // U+0045 (E)
    {0x7F,0x46,0x16,0x1E,0x16,0x06,0x0F,0x00}, // U+0046 (F)
    {0x3C,0x66,0x03,0x03,0x73,0x66,0x7C,0x00}, // U+0047 (G)
    {0x33,0x33,0x33,0x3F,0x33,0x33,0x33,0x00}, // U+0048 (H)
    {0x1E,0x0C,0x0C,0x0C,0x0C,0x0C,0x1E,0x00}, // U+0049 (I)
    {0x78,0x30,0x30,0x30,0x33,0x33,0x1E,0x00}, // U+004A (J)
    {0x67,0x66,0x36,0x1E,0x36,0x66,0x67,0x00}, // U+004B (K)
    {0x0F,0x06,0x06,0x06,0x46,0x66,0x7F,0x00}, // U+004C (L)
    {0x63,0x77,0x7F,0x7F,0x6B,0x63,0x63,0x00}, // U+004D (M)
    {0x63,0x67,0x6F,0x7B,0x73,0x63,0x63,0x00}, // U+004E (N)
    {0x1C,0x36,0x63,0x63,0x63,0x36,0x1C,0x00}, // U+004F (O)
    {0x3F,0x66,0x66,0x3E,0x06,0x06,0x0F,0x00}, // U+0050 (P)
    {0x1E,0x33,0x33,0x33,0x3B,0x1E,0x38,0x00}, // U+0051 (Q)
    {0x3F,0x66,0x66,0x3E,0x36,0x66,0x67,0x00}, // U+0052 (R)
    {0x1E,0x33,0x07,0x0E,0x38,0x33,0x1E,0x00}, // U+0053 (S)
    {0x3F,0x2D,0x0C,0x0C,0x0C,0x0C,0x1E,0x00}, // U+0054 (T)
    {0x33,0x33,0x33,0x33,0x33,0x33,0x3F,0x00}, // U+0055 (U)
    {0x33,0x33,0x33,0x33,0x33,0x1E,0x0C,0x00}, // U+0056 (V)
    {0x63,0x63,0x63,0x6B,0x7F,0x77,0x63,0x00}, // U+0057 (W)
    {0x63,0x63,0x36,0x1C,0x1C,0x36,0x63,0x00}, // U+0058 (X)
    {0x33,0x33,0x33,0x1E,0x0C,0x0C,0x1E,0x00}, // U+0059 (Y)
    {0x7F,0x63,0x31,0x18,0x4C,0x66,0x7F,0x00}, // U+005A (Z)
    {0x1E,0x06,0x06,0x06,0x06,0x06,0x1E,0x00}, // U+005B ([)
    {0x03,0x06,0x0C,0x18,0x30,0x60,0x40,0x00}, // U+005C (\)
    {0x1E,0x18,0x18,0x18,0x18,0x18,0x1E,0x00}, // U+005D (])
    {0x08,0x1C,0x36,0x63,0x00,0x00,0x00,0x00}, // U+005E (^)
    {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0xFF}, // U+005F (_)
    {0x0C,0x0C,0x18,0x00,0x00,0x00,0x00,0x00}, // U+0060 (`)
    {0x00,0x00,0x1E,0x30,0x3E,0x33,0x6E,0x00}, // U+0061 (a)
    {0x07,0x06,0x06,0x3E,0x66,0x66,0x3B,0x00}, // U+0062 (b)
    {0x00,0x00,0x1E,0x33,0x03,0x33,0x1E,0x00}, // U+0063 (c)
    {0x38,0x30,0x30,0x3e,0x33,0x33,0x6E,0x00}, // U+0064 (d)
    {0x00,0x00,0x1E,0x33,0x3f,0x03,0x1E,0x00}, // U+0065 (e)
    {0x1C,0x36,0x06,0x0f,0x06,0x06,0x0F,0x00}, // U+0066 (f)
    {0x00,0x00,0x6E,0x33,0x33,0x3E,0x30,0x1F}, // U+0067 (g)
    {0x07,0x06,0x36,0x6E,0x66,0x66,0x67,0x00}, // U+0068 (h)
    {0x0C,0x00,0x0E,0x0C,0x0C,0x0C,0x1E,0x00}, // U+0069 (i)
    {0x30,0x00,0x30,0x30,0x30,0x33,0x33,0x1E}, // U+006A (j)
    {0x07,0x06,0x66,0x36,0x1E,0x36,0x67,0x00}, // U+006B (k)
    {0x0E,0x0C,0x0C,0x0C,0x0C,0x0C,0x1E,0x00}, // U+006C (l)
    {0x00,0x00,0x33,0x7F,0x7F,0x6B,0x63,0x00}, // U+006D (m)
    {0x00,0x00,0x1F,0x33,0x33,0x33,0x33,0x00}, // U+006E (n)
    {0x00,0x00,0x1E,0x33,0x33,0x33,0x1E,0x00}, // U+006F (o)
    {0x00,0x00,0x3B,0x66,0x66,0x3E,0x06,0x0F}, // U+0070 (p)
    {0x00,0x00,0x6E,0x33,0x33,0x3E,0x30,0x78}, // U+0071 (q)
    {0x00,0x00,0x3B,0x6E,0x66,0x06,0x0F,0x00}, // U+0072 (r)
    {0x00,0x00,0x3E,0x03,0x1E,0x30,0x1F,0x00}, // U+0073 (s)
    {0x08,0x0C,0x3E,0x0C,0x0C,0x2C,0x18,0x00}, // U+0074 (t)
    {0x00,0x00,0x33,0x33,0x33,0x33,0x6E,0x00}, // U+0075 (u)
    {0x00,0x00,0x33,0x33,0x33,0x1E,0x0C,0x00}, // U+0076 (v)
    {0x00,0x00,0x63,0x6B,0x7F,0x7F,0x36,0x00}, // U+0077 (w)
    {0x00,0x00,0x63,0x36,0x1C,0x36,0x63,0x00}, // U+0078 (x)
    {0x00,0x00,0x33,0x33,0x33,0x3E,0x30,0x1F}, // U+0079 (y)
    {0x00,0x00,0x3F,0x19,0x0C,0x26,0x3F,0x00}, // U+007A (z)
    {0x38,0x0C,0x0C,0x07,0x0C,0x0C,0x38,0x00}, // U+007B ({)
    {0x18,0x18,0x18,0x00,0x18,0x18,0x18,0x00}, // U+007C (|)
    {0x07,0x0C,0x0C,0x38,0x0C,0x0C,0x07,0x00}, // U+007D (})
    {0x6E,0x3B,0x00,0x00,0x00,0x00,0x00,0x00}, // U+007E (~)
    {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00}, // U+007F (del)
};

// --- Keypad model (single source of truth) ---------------------------------
// One logical keypad button = a label, a matrix (row,col), the SDL keys that
// drive it from the physical keyboard, and an on-screen rectangle (filled in at
// init). (row,col) mirror web/index.html data-row/data-col + web/main.js keymap
// table 0x32E718; verified against the handoff: Menu=(4,3), Up=(0,1),
// Down=(1,1), C/Clear=(0,4). Keyboard AND on-screen clicks share THIS table, so
// the two input surfaces can never diverge.
#define MAX_KEYS_PER_BTN 3
typedef struct {
    const char*  label;                  // panel/keypad glyph(s)
    uint8_t      id;                     // logical KeyId (KK_STAR seat + SHF-hold checks)
    int          row, col;               // mad2 keypad matrix position (normal scan)
    SDL_Keycode  keys[MAX_KEYS_PER_BTN]; // physical-keyboard bindings (0 = unused)
    SDL_Rect     rect;                   // on-screen hitbox (init-filled)
    int          held;                   // 1 while pressed (mouse or keyboard)
    uint8_t      special;                // if !=0: drive kbd_special_cols w/ this mask
                                         // (the power key, special scan) not the matrix
} KeyBtn;

// Per-KeyId GUI metadata: the on-screen glyph + host-keyboard bindings. The matrix
// (row,col)/special come from the MODEL profile (model->keypad.lines), NOT here, so
// the same key can sit on different lines for different models. Family B (3310)
// relabels SOFT1/SOFT2 to "MENU"/"C" in glyph_for().
#define GRID_COLS 3
typedef struct { const char* glyph; SDL_Keycode keys[MAX_KEYS_PER_BTN]; } KeyMeta;
// Digit rows are FLIPPED to match the phone's spatial layout (same convention as the
// web KMAP): a keyboard numpad/number-row has 7-8-9 on top and 1-2-3 on the bottom, but
// the phone is the reverse — so host 7/8/9 drive the phone's TOP row (1 2 3) and host
// 1/2/3 drive the phone's BOTTOM row (7 8 9). Middle row (4 5 6) and 0/*/# unchanged.
static const KeyMeta KEYMETA[KK_COUNT] = {
    [KK_0]={"0",{SDLK_0,SDLK_KP_0,0}},   [KK_1]={"1",{SDLK_7,SDLK_KP_7,0}},
    [KK_2]={"2",{SDLK_8,SDLK_KP_8,0}},   [KK_3]={"3",{SDLK_9,SDLK_KP_9,0}},
    [KK_4]={"4",{SDLK_4,SDLK_KP_4,0}},   [KK_5]={"5",{SDLK_5,SDLK_KP_5,0}},
    [KK_6]={"6",{SDLK_6,SDLK_KP_6,0}},   [KK_7]={"7",{SDLK_1,SDLK_KP_1,0}},
    [KK_8]={"8",{SDLK_2,SDLK_KP_2,0}},   [KK_9]={"9",{SDLK_3,SDLK_KP_3,0}},
    [KK_STAR]={"*",{SDLK_ASTERISK,SDLK_KP_MULTIPLY,0}},
    [KK_HASH]={"#",{SDLK_HASH,SDLK_KP_HASH,0}},
    [KK_UP]={"UP",{SDLK_UP,0,0}},        [KK_DOWN]={"DN",{SDLK_DOWN,0,0}},
    [KK_SOFT1]={"SL",{SDLK_RETURN,SDLK_F1,0}},     // left soft / 3310 Menu
    [KK_SOFT2]={"SR",{SDLK_BACKSPACE,SDLK_F2,0}},  // right soft / 3310 Names-C
    [KK_SEND]={"SND",{SDLK_F3,SDLK_HOME,0}},       // green / call
    [KK_END]={"END",{SDLK_ESCAPE,SDLK_F4,0}},      // red / hang-up
    [KK_VOLUP]={"V+",{SDLK_EQUALS,SDLK_KP_PLUS,SDLK_PAGEUP}},
    [KK_VOLDOWN]={"V-",{SDLK_MINUS,SDLK_KP_MINUS,SDLK_PAGEDOWN}},
    // Power: SPECIAL scan, held through boot to clear the power-on gate (auto-released
    // at GUIPWRHOLD); a press-and-HOLD re-asserts it -> firmware powers off, faithfully.
    [KK_PWR]={"PWR",{SDLK_p,0,0}},
    // 5510 QWERTY board (KP_FAMILY_5510): host letters drive phone letters
    // directly (no flip — QWERTY is positional). Shift = host shift (hold +
    // letter for uppercase, as on hardware); Chr/Radio/Player on F5-F7 (clear
    // of F1-F4 soft/send/end); punct on the matching host punctuation keys.
    [KK_A]={"A",{SDLK_a,0,0}}, [KK_B]={"B",{SDLK_b,0,0}},
    [KK_C]={"C",{SDLK_c,0,0}}, [KK_D]={"D",{SDLK_d,0,0}},
    [KK_E]={"E",{SDLK_e,0,0}}, [KK_F]={"F",{SDLK_f,0,0}},
    [KK_G]={"G",{SDLK_g,0,0}}, [KK_H]={"H",{SDLK_h,0,0}},
    [KK_I]={"I",{SDLK_i,0,0}}, [KK_J]={"J",{SDLK_j,0,0}},
    [KK_K]={"K",{SDLK_k,0,0}}, [KK_L]={"L",{SDLK_l,0,0}},
    [KK_M]={"M",{SDLK_m,0,0}}, [KK_N]={"N",{SDLK_n,0,0}},
    [KK_O]={"O",{SDLK_o,0,0}}, [KK_Q]={"Q",{SDLK_q,0,0}},
    [KK_R]={"R",{SDLK_r,0,0}}, [KK_S]={"S",{SDLK_s,0,0}},
    [KK_T]={"T",{SDLK_t,0,0}}, [KK_U]={"U",{SDLK_u,0,0}},
    [KK_V]={"V",{SDLK_v,0,0}}, [KK_W]={"W",{SDLK_w,0,0}},
    [KK_X]={"X",{SDLK_x,0,0}}, [KK_Y]={"Y",{SDLK_y,0,0}},
    [KK_Z]={"Z",{SDLK_z,0,0}}, [KK_P]={"P",{0,0,0}},
    // P has NO host binding: SDLK_p is the PWR key (boot hold + power menu).
    // Click the on-screen P button. (Same class of conflict as the digit flip:
    // the host keyboard is smaller than the union of phone boards.)
    [KK_SPACE]={"SPC",{SDLK_SPACE,0,0}},
    [KK_SHIFT]={"SHF",{SDLK_LSHIFT,SDLK_RSHIFT,0}},
    [KK_CHR]={"CHR",{SDLK_F5,SDLK_LCTRL,SDLK_RCTRL}},
    [KK_RADIO]={"RDO",{SDLK_F6,0,0}},
    [KK_PLAYER]={"PLY",{SDLK_F7,0,0}},
    [KK_PLUS]={"+",{SDLK_PLUS,0,0}},
    // KK_PLUS is unseated (bottom-right is / , . now, no # seat): the entry
    // keeps the raw-36 shift-select target mapped, but no button carries it so
    // the host binding is inert. The */# seat (KK_STAR) selects raw 36 while SHF is held.
    [KK_COMMA]={",",{SDLK_COMMA,0,0}},
    [KK_DOT]={".",{SDLK_PERIOD,0,0}},
    [KK_COLON]={";",{SDLK_SEMICOLON,SDLK_COLON,0}},
    [KK_QUESTION]={"?",{SDLK_SLASH,SDLK_QUESTION,0}},
    [KK_SLASH]={"/",{0,0,0}},   // dead seat (no raw producer): click-only, no
                                // host binding (SDLK_SLASH stays with '?').
};

// Per-family on-screen placement (matches the real phone): PWR above the LCD, the
// nav band + numeric grid below it, and (Family A only) the volume keys stacked to
// the LEFT of the LCD. The matrix (row,col) for each key still comes from the model
// profile; this only decides where the button is drawn. KK_NONE = empty pad cell.
#define PAD_COLS_5510 13
#define PAD_SPAN 0xFE   // wide-key continuation: stretch the row's previous button over this cell
typedef struct {
    const uint8_t* top;            int n_top;     // above the LCD (centered row)
    const uint8_t* side;           int n_side;    // left of the LCD (stacked, Family A)
    const uint8_t* pad;            int pad_rows;  // below the LCD, row-major grid ...
    int            pad_cols;                      // ... with this stride (3, or 13 on 5510)
    const uint8_t* bottom;         int n_bottom;  // below the pad (centered row, 5510 edge)
} FamilyLayout;

static const uint8_t TOP_PWR[]   = { KK_PWR };
static const uint8_t SIDE_VOL[]  = { KK_VOLUP, KK_VOLDOWN };
// 5510 bottom edge, left-to-right after the USB flap (user photo): music pair
// (round RADIO, play-triangle PLAYER) then the volume pair (-/+).
static const uint8_t BOTTOM_5510[] = { KK_RADIO, KK_PLAYER, KK_VOLDOWN, KK_VOLUP };

static const uint8_t PAD_3310[][GRID_COLS] = {   // Family B: Menu/UP, C/DOWN, digits
    {KK_SOFT1, KK_UP,   KK_NONE},   // MENU  UP
    {KK_SOFT2, KK_DOWN, KK_NONE},   // C     DOWN
    {KK_1, KK_2, KK_3}, {KK_4, KK_5, KK_6},
    {KK_7, KK_8, KK_9}, {KK_STAR, KK_0, KK_HASH},
};
static const uint8_t PAD_AC[][GRID_COLS] = {     // Family A & C nav band + digits
    {KK_SOFT1, KK_UP,   KK_SOFT2},  // LSK  UP   RSK
    {KK_SEND,  KK_DOWN, KK_END},    // SND  DN   END
    {KK_1, KK_2, KK_3}, {KK_4, KK_5, KK_6},
    {KK_7, KK_8, KK_9}, {KK_STAR, KK_0, KK_HASH},
};
static const uint8_t PAD_5510[][PAD_COLS_5510] = { // 5510 wide QWERTY board: 5 + 3 + 5
    //  1 2 3 4 5 | NAMES MENU UP | 6 7 8 9 0
    {KK_1, KK_2, KK_3, KK_4, KK_5,
     KK_SOFT2, KK_SOFT1, KK_UP,
     KK_6, KK_7, KK_8, KK_9, KK_0},
    //  q w e r t | DOWN | y u i o p  (music+vol live on the bottom edge)
    {KK_Q, KK_W, KK_E, KK_R, KK_T,
     KK_NONE, KK_DOWN, KK_NONE,
     KK_Y, KK_U, KK_I, KK_O, KK_P},
    //  a s d f g | (spare) | h j k l ;
    {KK_A, KK_S, KK_D, KK_F, KK_G,
     KK_NONE, KK_NONE, KK_NONE,
     KK_H, KK_J, KK_K, KK_L, KK_COLON},
    //  z x c v b | (spare) | n m ?
    {KK_Z, KK_X, KK_C, KK_V, KK_B,
     KK_NONE, KK_NONE, KK_NONE,
     KK_N, KK_M, KK_QUESTION, KK_NONE, KK_NONE},
    //  shift chr */# SPACE(wide x2) | (gap) | / , .  (bottom-row truth,
    //  user HW 2026-10-02: bottom-left narrow = the */# two-legend key,
    //  bottom-right = / , . with / dead; no # seat — see keymap.c)
    {KK_SHIFT, KK_CHR, KK_STAR, KK_SPACE, PAD_SPAN,
     KK_NONE, KK_NONE, KK_NONE,
     KK_SLASH, KK_COMMA, KK_DOT, KK_NONE, KK_NONE},
};

static FamilyLayout family_layout(KeypadFamily fam) {
    FamilyLayout L = {0};
    L.top = TOP_PWR; L.n_top = 1;
    switch (fam) {
        case KP_FAMILY_8210:   // A: volume on the side
            L.side = SIDE_VOL; L.n_side = 2;
            L.pad = &PAD_AC[0][0]; L.pad_cols = GRID_COLS;
            L.pad_rows = (int)(sizeof(PAD_AC)/sizeof(PAD_AC[0]));
            break;
        case KP_FAMILY_3410:   // C: like A but no volume
            L.pad = &PAD_AC[0][0]; L.pad_cols = GRID_COLS;
            L.pad_rows = (int)(sizeof(PAD_AC)/sizeof(PAD_AC[0]));
            break;
        case KP_FAMILY_5510:   // 5510: wide QWERTY grid + bottom-edge strip
            L.pad = &PAD_5510[0][0]; L.pad_cols = PAD_COLS_5510;
            L.pad_rows = (int)(sizeof(PAD_5510)/sizeof(PAD_5510[0]));
            L.bottom = BOTTOM_5510; L.n_bottom = 4;
            break;
        default:               // B: 3310
            L.pad = &PAD_3310[0][0]; L.pad_cols = GRID_COLS;
            L.pad_rows = (int)(sizeof(PAD_3310)/sizeof(PAD_3310[0]));
            break;
    }
    return L;
}

// Fallback matrix for a model profile that carries no keypad lines (legacy, e.g.
// 7110): use the 3310 Family-B mapping so the GUI still works.
static const KeyLine FALLBACK_LINES_3310[] = {
    {KK_1,1,2,0},{KK_2,1,3,0},{KK_3,4,1,0},{KK_4,2,4,0},{KK_5,2,3,0},{KK_6,2,2,0},
    {KK_7,3,4,0},{KK_8,3,3,0},{KK_9,3,2,0},{KK_STAR,4,4,0},{KK_0,0,2,0},{KK_HASH,4,2,0},
    {KK_SOFT1,4,3,0},{KK_SOFT2,0,4,0},{KK_UP,0,1,0},{KK_DOWN,1,1,0},{KK_PWR,0,0,0x02},
};

// Runtime keypad, built per-model at gui_init() from the family layout + model lines.
#define MAX_KEYS  64   // 5510 QWERTY: 55 lines (KEYLINES_5510_N), 54 seated (KK_PLUS unseated, no # seat)
static KeyBtn KEYPAD[MAX_KEYS];
static int    KEYPAD_N = 0;
// LCD + diag-panel origins (computed in build_layout from the keypad geometry).
static int    g_lcd_x0 = MARGIN, g_lcd_y0 = MARGIN, g_panel_x0 = 0;
// LCD destination size on screen (classic = lcd*SCALE; shell = the photo's screen cutout,
// which is NOT an integer multiple — the real 3310 LCD has tall pixels). The renderer maps
// LCD (x,y) -> dest with integer bresenham-style division, exact in both modes.
// g_lcd_dw/g_lcd_dh are declared with the renderer state above because the
// texture helpers need the final destination geometry.

// --- Device shell (photo body, same assets as the web: web/shells/<model>/) ---------
// The shell definitions mirror web/shells/<model>/shell.js (design-space coordinates);
// zone rects are the bounding boxes of the editor-exported click paths. The PNG photo is
// decoded with the vendored stb_image (no SDL2_image dependency) and the LCD framebuffer
// is blitted into the photo's screen cutout. GUISHELL=0 opts back into the classic grid;
// a missing/unreadable PNG degrades to the classic grid with one stderr note.
#define STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_PNG                 // the shells are PNG; trim every other decoder
#define STBI_NO_FAILURE_STRINGS
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-function"   // trimmed decoders leave dead helpers
#include "../third_party/stb/stb_image.h"
#pragma GCC diagnostic pop

typedef struct { KeyId id; SDL_Rect r; } ShellZone;
typedef struct {
    const char* model;          // ModelProfile.name this shell applies to
    const char* png;            // photo path (repo-relative, shared with the web)
    int         dw, dh;         // design-space size (zone/lcd coords live in this space)
    SDL_Rect    lcd;            // LCD content rect in design space (canvasW/H of shell.js)
    ShellZone   zones[20];
    int         n_zones;
} ShellDef;

static const ShellDef SHELLS[] = {
    { "3310", "web/shells/3310/nokia-3310.png", 384, 875,
      { 70, 242, 252, 166 },     // lcd box (69,235,254,181) inset to the 252x166 canvas
      {
        { KK_PWR,   {104,   0, 153, 20} },
        { KK_SOFT1, {121, 452, 151, 43} },   // Menu (bbox of the editor path anchors)
        { KK_SOFT2, { 61, 472,  72, 70} },   // C
        { KK_UP,    {270, 470,  58, 58} },
        { KK_DOWN,  {213, 506,  63, 55} },
        { KK_1,     { 52, 573,  65, 39} }, { KK_2, {157, 588, 71, 35} }, { KK_3, {268, 571, 65, 39} },
        { KK_4,     { 59, 632,  65, 40} }, { KK_5, {157, 649, 71, 35} }, { KK_6, {265, 632, 68, 41} },
        { KK_7,     { 58, 693,  69, 41} }, { KK_8, {157, 711, 71, 35} }, { KK_9, {258, 694, 68, 40} },
        { KK_STAR,  { 64, 753,  70, 44} }, { KK_0, {157, 773, 71, 35} }, { KK_HASH, {256, 755, 67, 45} },
      }, 17 },
};

static const ShellDef* g_shell = NULL;        // active shell def (NULL = classic grid)
static SDL_Texture*    g_shell_tex = NULL;    // photo texture (created after the renderer)
static unsigned char*  g_shell_px = NULL;     // decoded RGBA pixels (freed post-texture)
static int             g_shell_pw = 0, g_shell_ph = 0;

// Shell display scale (percent). The ShellDef tables stay in canonical design coords
// (matching web/shells/*.js verbatim); every on-screen use goes through shpx(). 75% puts
// the 3310 at 288x656 — life-size-ish on a typical desktop instead of towering.
#define SHELL_PCT 75
static int shpx(int v) { return (v * SHELL_PCT) / 100; }

// Decode the shell photo for this model (before window creation — layout needs the dims).
static void shell_try_load(const struct ModelProfile* prof) {
    g_shell = NULL;
    const char* e = getenv("GUISHELL");
    if ((e && atoi(e) == 0) || !prof || !prof->name) return;
    for (size_t i = 0; i < sizeof(SHELLS)/sizeof(SHELLS[0]); ++i) {
        if (strcmp(SHELLS[i].model, prof->name) != 0) continue;
        int n = 0;
        g_shell_px = stbi_load(SHELLS[i].png, &g_shell_pw, &g_shell_ph, &n, 4);
        if (!g_shell_px) {
            fprintf(stderr, "GUI: shell photo %s not found — classic grid\n", SHELLS[i].png);
            return;
        }
        g_shell = &SHELLS[i];
        return;
    }
}

// Family-aware glyph: Family B relabels the soft keys to the 3310's Menu / C;
// the 5510's own legends are Menu / Names (NokiX KEY_ACTION1/2 doc).
static const char* glyph_for(KeypadFamily fam, KeyId id) {
    if (fam == KP_FAMILY_3310) {
        if (id == KK_SOFT1) return "MENU";
        if (id == KK_SOFT2) return "C";
    }
    if (fam == KP_FAMILY_5510) {
        // Hardware-faithful: the real softkeys were unmarked lines (action on
        // screen); C (clear) is the one marked legend.
        if (id == KK_SOFT1) return "-----";
        if (id == KK_SOFT2) return "C";
        // Bottom-left narrow key carries BOTH legends (user HW 2026-10-02).
        if (id == KK_STAR) return "*/#";
    }
    return KEYMETA[id].glyph;
}

// Find a model's matrix line for a logical key (NULL if the model lacks it).
static const KeyLine* line_for(const KeyLine* lines, int n, KeyId id) {
    for (int i = 0; i < n; ++i) if (lines[i].id == id) return &lines[i];
    return NULL;
}

// Place one logical key at (x,y) with its model matrix line. Returns 1 if added.
static int place_key(const KeyLine* lines, int n, KeypadFamily fam, KeyId id, int x, int y) {
    if (id == KK_NONE || KEYPAD_N >= MAX_KEYS) return 0;
    const KeyLine* kl = line_for(lines, n, id);
    if (!kl) return 0;                       // model lacks this key -> skip
    KeyBtn* b = &KEYPAD[KEYPAD_N++];
    b->label = glyph_for(fam, id);
    b->id = id;
    b->row = kl->row; b->col = kl->col; b->special = kl->special;
    for (int j = 0; j < MAX_KEYS_PER_BTN; ++j) b->keys[j] = KEYMETA[id].keys[j];
    b->held = 0;
    b->rect = (SDL_Rect){ x, y, KEY_W, KEY_H };
    return 1;
}

// Build the runtime keypad + on-screen geometry (rects, LCD origin, window size).
static void build_layout(const struct ModelProfile* prof) {
    KeypadFamily fam = prof ? prof->keypad.family : KP_FAMILY_3310;
    const KeyLine* lines = (prof && prof->keypad.lines) ? prof->keypad.lines : FALLBACK_LINES_3310;
    int n_lines = (prof && prof->keypad.lines) ? prof->keypad.n_lines
                  : (int)(sizeof(FALLBACK_LINES_3310)/sizeof(FALLBACK_LINES_3310[0]));

    if (g_shell) {
        // Shell mode: the photo IS the layout. Zones give the clickable rects (design
        // coords = window coords, the photo renders at (0,0) dw x dh); the LCD blits into
        // the photo's screen cutout. The diag panel sits to the right of the photo.
        KEYPAD_N = 0;
        for (int i = 0; i < g_shell->n_zones; ++i) {
            const ShellZone* z = &g_shell->zones[i];
            if (place_key(lines, n_lines, fam, z->id, z->r.x, z->r.y))
                KEYPAD[KEYPAD_N - 1].rect = (SDL_Rect){ shpx(z->r.x), shpx(z->r.y),
                                                        shpx(z->r.w), shpx(z->r.h) };
        }
        g_lcd_x0 = shpx(g_shell->lcd.x);  g_lcd_y0 = shpx(g_shell->lcd.y);
        g_lcd_dw = shpx(g_shell->lcd.w);  g_lcd_dh = shpx(g_shell->lcd.h);
        g_panel_x0 = shpx(g_shell->dw) + MARGIN;
        g_win_w = g_panel_x0 + PANEL_W + MARGIN;
        g_win_h = shpx(g_shell->dh);
        if (g_win_h < 360) g_win_h = 360;
        if (getenv("GUIKPDUMP"))
            fprintf(stderr, "GUI keypad: model=%s SHELL (%d zones)\n",
                    prof && prof->name ? prof->name : "?", KEYPAD_N);
        return;
    }

    FamilyLayout L = family_layout(fam);

    int side_w = L.n_side ? (KEY_W + KEY_GAP) : 0;   // left gutter for volume keys
    int top_h  = L.n_top  ? (KEY_H + KEYPAD_TOP) : 0; // header for the power key
    g_lcd_x0 = MARGIN + side_w;
    g_lcd_y0 = MARGIN + top_h;
    int lcd_w = g_lcd_w * SCALE, lcd_h = g_lcd_h * SCALE;
    g_lcd_dw = lcd_w; g_lcd_dh = lcd_h;
    int pad_w = L.pad_cols * KEY_W + (L.pad_cols - 1) * KEY_GAP;

    KEYPAD_N = 0;

    // Top band: PWR centered above the LCD (or above the pad if the pad is wider).
    int top_span = (lcd_w > pad_w ? lcd_w : pad_w);
    int top_tot  = L.n_top * KEY_W + (L.n_top - 1) * KEY_GAP;
    int tx = g_lcd_x0 + (top_span - top_tot) / 2, ty = MARGIN;
    for (int i = 0; i < L.n_top; ++i) { place_key(lines, n_lines, fam, L.top[i], tx, ty); tx += KEY_W + KEY_GAP; }

    // Side band: volume keys stacked to the left, vertically centered on the LCD.
    int side_tot = L.n_side * KEY_H + (L.n_side - 1) * KEY_GAP;
    int sy = g_lcd_y0 + (lcd_h - side_tot) / 2;
    for (int i = 0; i < L.n_side; ++i) { place_key(lines, n_lines, fam, L.side[i], MARGIN, sy); sy += KEY_H + KEY_GAP; }

    // Pad: nav band + key grid below the LCD (a PAD_SPAN cell stretches the
    // previous cell's button over itself — the 5510's wide SPACE; ignored when
    // the previous cell placed nothing, so 3-col families are unaffected).
    int pad_x0 = g_lcd_x0, pad_y0 = g_lcd_y0 + lcd_h + KEYPAD_TOP;
    for (int r = 0; r < L.pad_rows; ++r) {
        int prev_placed = 0;
        for (int c = 0; c < L.pad_cols; ++c) {
            uint8_t cell = L.pad[r * L.pad_cols + c];
            if (cell == PAD_SPAN) {
                if (prev_placed && KEYPAD_N > 0)
                    KEYPAD[KEYPAD_N - 1].rect.w += KEY_W + KEY_GAP;
                prev_placed = 0;
                continue;
            }
            prev_placed = place_key(lines, n_lines, fam, (KeyId)cell,
                      pad_x0 + c * (KEY_W + KEY_GAP), pad_y0 + r * (KEY_H + KEY_GAP));
        }
    }

    int pad_bottom = pad_y0 + L.pad_rows * KEY_H + (L.pad_rows - 1) * KEY_GAP;

    // Bottom band: below-pad centered row (5510 bottom-edge keys).
    int content_bottom = pad_bottom;
    if (L.n_bottom) {
        int bot_tot = L.n_bottom * KEY_W + (L.n_bottom - 1) * KEY_GAP;
        int bx = pad_x0 + (pad_w - bot_tot) / 2, by = pad_bottom + KEYPAD_TOP;
        for (int i = 0; i < L.n_bottom; ++i) { place_key(lines, n_lines, fam, L.bottom[i], bx, by); bx += KEY_W + KEY_GAP; }
        content_bottom = by + KEY_H;
    }

    // Window geometry.
    int lcd_right = g_lcd_x0 + lcd_w, pad_right = pad_x0 + pad_w;
    int content_right = (lcd_right > pad_right ? lcd_right : pad_right);
    g_panel_x0 = content_right + MARGIN;
    g_win_w = g_panel_x0 + PANEL_W + MARGIN;
    g_win_h = content_bottom + MARGIN;
    if (g_win_h < 360) g_win_h = 360;

    if (getenv("GUIKPDUMP")) {
        fprintf(stderr, "GUI keypad: model=%s family=%d (%d keys)\n",
                prof && prof->name ? prof->name : "?", (int)fam, KEYPAD_N);
        for (int i = 0; i < KEYPAD_N; ++i) {
            KeyBtn* b = &KEYPAD[i];
            if (b->special) fprintf(stderr, "  %-4s special=0x%02X  @%d,%d\n", b->label, b->special, b->rect.x, b->rect.y);
            else            fprintf(stderr, "  %-4s (r%d,c%d)  @%d,%d\n", b->label, b->row, b->col, b->rect.x, b->rect.y);
        }
    }
}

static int g_paused = 0;
static int g_mouse_btn = -1;                   // KEYPAD[] index the mouse is holding
static long long g_gui_step = 0;               // latest step (for key-edge logging)
// Power-button state (all per-boot; cleared by gui_reset on warm reboot):
static int       g_pwr_released   = 0;         // momentary power-ON press done (one-shot/boot)
static uint32_t  g_pwr_down_ms    = 0;         // SDL_GetTicks at PWR press (0 = not held)
static int       g_reboot_fired   = 0;         // 30s-hold reboot already signalled (one-shot)
static int       g_pwr_edge_down  = 0;         // PWR went down this frame (consumed in gui_frame)
#define PWR_REBOOT_HOLD_MS 30000u              // 30 s hold of PWR -> our own warm reboot

// Apply a press/release of one logical button to the mad2 keypad matrix, exactly
// mirroring src/web/main.c dct3_web_key_raw: set/clear the matrix bit and pulse
// the keypad-wake IRQ on a REAL edge only. Tracks held state so a key cannot get
// stuck (and so a lost KEYUP can be force-released — see focus handling).
// 5510 exception (mirrors the web by-line variant in main.c): daughterboard keys
// bypass the matrix (PWR-only) via the EXT-UI key bridge — a matrix edge here
// would decode 62 (none). -1 = no mapping: PWR (0,1) and unknown lines stay on
// the matrix below. Bridge delivery needs no keypad IRQ (keys arrive as MBUS
// frames, not matrix edges).
// 5510 SHF-hold query: 1 while the SHF button is down (mouse or host shift).
static int gui_shift_held(void) {
    for (int i = 0; i < KEYPAD_N; ++i)
        if (KEYPAD[i].id == KK_SHIFT && KEYPAD[i].held) return 1;
    return 0;
}
// Raw delivered by the outstanding 5510 */# DOWN (-1 = none): latched so the
// matching UP reuses it even if SHF was released mid-press (a 36-down/37-up
// split would strand the MMI key state).
static int g_star_down_raw = -1;
static void key_apply(struct Mad2* m, KeyBtn* b, int down) {
    if (b->held == down)
        return;
    b->held = down; // no edge -> no mutation, no IRQ
    int row = b->row & 7, col = b->col & 7;
    int bridge_raw = (m->model && m->model->bus == &extui_bus_ops && !b->special)
        ? extui_5510_rawkey_by_line(row, col) : -1;
    // 5510 */# seat (bottom-left narrow): raw 37 unshifted, raw 36 while SHF
    // is held (bottom-row truth). bridge_raw >= 0 implies the 5510 bus, so
    // the 3310's own KK_STAR seat (matrix path) never enters here.
    if (bridge_raw >= 0 && b->id == KK_STAR) {
        if (down) bridge_raw = g_star_down_raw = keymap_5510_star_raw(gui_shift_held());
        else if (g_star_down_raw >= 0) bridge_raw = g_star_down_raw;
    }
    if (bridge_raw >= 0) {
        extui_key_event(m, (uint8_t)bridge_raw, down);
    } else if (b->special) {              // power key: special scan, not the matrix
        if (down) {
            m->keypad.special_cols |=  b->special;
            g_pwr_down_ms = SDL_GetTicks(); if (!g_pwr_down_ms) g_pwr_down_ms = 1;
            g_reboot_fired = 0;           // arm the 30s-hold reboot timer for this press
            g_pwr_edge_down = 1;          // power-on-from-off edge (consumed in gui_frame)
        } else {
            m->keypad.special_cols &= (uint8_t)~b->special;
            // Single (tap) vs held classification — purely informational; the firmware
            // itself distinguishes a momentary power edge from a sustained power-off hold.
            uint32_t held_ms = g_pwr_down_ms ? (SDL_GetTicks() - g_pwr_down_ms) : 0;
            g_pwr_down_ms = 0;            // released -> stop the hold timer
            if (g_keylog) fprintf(stderr, "[gui-key] PWR %s press (held %ums)\n",
                                  held_ms < 600 ? "single" : "held", held_ms);
        }
    } else {
        if (down) m->keypad.norm_cols[row] |=  (uint8_t)(1u << col);
        else      m->keypad.norm_cols[row] &= (uint8_t)~(1u << col);
    }
    // Keypad wake (any edge). For a NORMAL matrix key, route through mad2_keypad_irq so
    // 8850-class models also get the matrix interrupt-source bit; the power/special edge
    // stays a plain IRQ0 (it isn't a matrix-source event). Bridge-routed 5510 keys
    // skip this: no matrix edge happened, so there is nothing to wake on.
    if (bridge_raw < 0) {
        if (b->special) m->irq_pending |= 0x01;
        else            mad2_keypad_irq(&m->keypad, m->mem, m->mem_mask, m->model ? m->model->mem.mmio_base : 0, &m->irq_pending);
    }
    gui_key_record_edge(&g_keyrecord, (int)(b - KEYPAD), b->label, down, m->rtc_mono, row, col, b->special ? 0 : 1);
    if (g_keylog) {
        // List every key still held after this edge, so a stuck key (DOWN with no
        // matching UP before a power-off) is visible in the post-run log.
        char held[64]; int n = 0; held[0] = 0;
        for (int i = 0; i < KEYPAD_N; ++i)
            if (KEYPAD[i].held) n += snprintf(held + n, sizeof held - n, "%s%s",
                                              n ? "," : "", KEYPAD[i].label);
        if (bridge_raw >= 0)
            fprintf(stderr, "[gui-key] %-4s %-4s  (r%d c%d) bridge raw=%d  held={%s}  @step %lld\n",
                    b->label, down ? "DOWN" : "UP", row, col, bridge_raw, held, g_gui_step);
        else if (b->special)
            fprintf(stderr, "[gui-key] %-4s %-4s  (special) spec=%02X  held={%s}  @step %lld\n",
                    b->label, down ? "DOWN" : "UP", m->keypad.special_cols, held, g_gui_step);
        else
            fprintf(stderr, "[gui-key] %-4s %-4s  (r%d c%d) cols[%d]=%02X  held={%s}  @step %lld\n",
                    b->label, down ? "DOWN" : "UP", row, col, row,
                    m->keypad.norm_cols[row], held, g_gui_step);
    }
}

// Release the boot-time virtual power hold: clear the PWR special-col bit.
// Deliberately SILENT (no keypad-wake IRQ0): the firmware polls PWR state on its
// own keypad scans, and the next real keypress raises its own wake IRQ. Pulsing
// IRQ0 here re-phases the firmware's software timers; released during network
// bring-up that flips the RR measurement schedule across a knife-edge (spurious
// 0x46/0x02s step camp-status down to stuck 0x10, no signal bars). Idempotent.
static void gui_release_boot_hold(struct Mad2* m, long long step, const char* why) {
    if (g_pwr_released) return;
    m->keypad.special_cols = 0;       // release the virtual power button
    g_pwr_released = 1;
    if (g_keylog) fprintf(stderr, "[gui-key] power button RELEASED (%s) @step %lld\n", why, step);
}

// Lazy release ahead of the first user key edge (default mode, see below): a real
// keypress must never be read as "key while POWER is held".
static void gui_boot_hold_before_key(struct Mad2* m, long long step) {
    if (!g_pwr_released && g_pwr_release_step == -2)
        gui_release_boot_hold(m, step, "first user key");
}

// Flash+NVRAM dump (diag-panel button + F9): writes the live flash image and the
// NVRAM/EEPROM partition to disk so a good provisioned state can be re-used as an
// .fls (e.g. after a factory reset + re-registration). Paths from GUIDUMP=<prefix>
// (default build/gui_dump): <prefix>.fls + <prefix>-nvram.bin. Bounds come from the
// model profile; nothing is written when geometry is missing. No emulator state is
// touched, so dumping mid-run is safe (a torn write mid-flash-program is the only
// caveat — dump at idle/standby).
static char g_dump_status[96] = "";
static SDL_Rect g_dump_btn = { 0, 0, 0, 0 };
static void gui_dump_flash(struct Mad2* m, long long step) {
    const char* pre = getenv("GUIDUMP");
    char fls[256], nvm[256];
    if (!m || !m->mem || !m->model) {
        snprintf(g_dump_status, sizeof g_dump_status, "dump: no mem/model");
        fprintf(stderr, "[gui-dump] %s @step %lld\n", g_dump_status, step);
        return;
    }
    uint32_t fb = m->model->mem.flash_base, fs = m->model->mem.flash_size;
    uint32_t eb = m->model->mem.eeprom_base, es = m->model->mem.eeprom_size;
    uint32_t mem_end = m->mem_mask + 1u;
    if (!fb || !fs || fb + fs < fb || fb + fs > mem_end) {
        snprintf(g_dump_status, sizeof g_dump_status, "dump: bad flash geometry");
        fprintf(stderr, "[gui-dump] %s @step %lld\n", g_dump_status, step);
        return;
    }
    snprintf(fls, sizeof fls, "%s.fls", (pre && *pre) ? pre : "build/gui_dump");
    snprintf(nvm, sizeof nvm, "%s-nvram.bin", (pre && *pre) ? pre : "build/gui_dump");
    FILE* f = fopen(fls, "wb");
    if (!f) {
        snprintf(g_dump_status, sizeof g_dump_status, "dump: cannot write %s", fls);
        fprintf(stderr, "[gui-dump] %s @step %lld\n", g_dump_status, step);
        return;
    }
    size_t wn = fwrite(m->mem + fb, 1, fs, f);
    fclose(f);
    int ok = (wn == fs);
    // NVRAM slice is best-effort (some profiles leave eeprom bounds zero).
    if (ok && eb && es && eb + es >= eb && eb + es <= mem_end) {
        f = fopen(nvm, "wb");
        if (f) { ok = (fwrite(m->mem + eb, 1, es, f) == es); fclose(f); }
        else ok = 0;
    }
    if (ok)
        snprintf(g_dump_status, sizeof g_dump_status, "dumped %s + nvram @step %lld",
                 fls, step);
    else
        snprintf(g_dump_status, sizeof g_dump_status, "dump FAILED @step %lld", step);
    fprintf(stderr, "[gui-dump] %s (flash %uKB%s)\n", g_dump_status,
            fs / 1024u, (eb && es) ? "+nvram" : "");
}

// Key+network timeline dump (diag-panel button): writes the always-on
// completed-press ring plus GSM milestone notes (MT SMS / MT+MO call legs,
// tapped from the shared adapters) and still-held keys to a timestamped
// REPLAY-compatible JSON file, so an intermittent DSP crash/wedge can be
// correlated to keys without pre-arming GUIKEYRECORD. Key objects stay
// byte-identical REPLAY records; net objects are skipped by the REPLAY
// scanner. Prefix from GUIKEYDUMP (default build/gui_keys).
static char g_keydump_status[96] = "";
static SDL_Rect g_keydump_btn = { 0, 0, 0, 0 };
static void gui_dump_keys(struct Mad2* m, long long step) {
    char path[256];
    int n;
    uint64_t dump_cycle = (m && m->mem) ? m->rtc_mono : g_keyrecord.last_cycle;
    gui_key_record_dump_path(path, sizeof path);
    n = gui_key_record_dump_at(&g_keyrecord, path, dump_cycle);
    if (n >= 0)
        snprintf(g_keydump_status, sizeof g_keydump_status,
                 "timeline: %d -> %s", n, path);
    else
        snprintf(g_keydump_status, sizeof g_keydump_status,
                 "keys dump FAILED @step %lld", step);
    fprintf(stderr, "[gui-keydump] %s @step %lld\n", g_keydump_status, step);
}

// Force-release every held key (called on focus loss / window leave so a KEYUP
// that SDL never delivers can't leave a phantom key pressed -> a stuck matrix bit
// would perturb the firmware, the exact non-faithful behaviour we must avoid).
static void keys_release_all(struct Mad2* m) {
    for (int i = 0; i < KEYPAD_N; ++i)
        if (KEYPAD[i].held) key_apply(m, &KEYPAD[i], 0);
}

// Reset per-boot overlay state for an in-process warm reboot. mad2 is re-initialised
// by boot_trace (it re-asserts the boot power-hold), so here we only clear the GUI's
// own latches: held-key flags, the power one-shot, and the PWR hold/reboot timers. The
// GUIPWRHOLD config (g_pwr_release_step) and GUIKEYLOG flag persist across reboots.
void gui_reset(void) {
    if (g_audio_dev)
        SDL_LockAudioDevice(g_audio_dev);
#ifndef DCT3_RELEASE
    g_timed_playback_active = 0;
#endif
    gui_key_record_flush(&g_keyrecord, g_keyrecord.last_cycle);
    pcm_stats_reset_counters(); rf_sideband_queue_reset();
    gui_buzzer_playback_reset(&g_buzzer_playback, 0);
    for (int i = 0; i < KEYPAD_N; ++i) KEYPAD[i].held = 0;
    g_mouse_btn = -1; g_pwr_released = 0;
    g_pwr_down_ms = 0; g_reboot_fired = 0;
    g_pwr_edge_down = 0; g_rtf_init = 0; // re-anchor the RTF readout on the fresh boot
    g_pcm_mixer_bound = NULL;
    // The host consumer is not part of the machine snapshot. Re-anchor its
    // analysis/interpolation cursors to the live ring so a resumed run cannot
    // read stale pre-snapshot samples (the firmware/DSP capture is untouched).
    g_plain_last = 0; g_plain_primed = 0; g_plain_rphase = 0.0;
    // Reboot is a host sink boundary: discard only queued host samples, never
    // firmware-visible state or the deterministic DSP54_PCM capture stream.
    {
        unsigned head = atomic_load_explicit(&g_pcm_head, memory_order_relaxed);
        atomic_store_explicit(&g_pcm_tail, head, memory_order_release);
        gui_audio_playback_reset(&g_codec_playback, head);
    }
    audio_cfg_publish((double)DCT3_CODEC_HZ, 0);
    g_audio_codec_published = 0;
    g_gui_next_render = 0;
    g_rt_anchored = 0;
    lcd_texture_invalidate(); gui_rf_monitor_reset(&g_rf_monitor);
    if (g_audio_dev) SDL_UnlockAudioDevice(g_audio_dev);
}

// --- text helpers ----------------------------------------------------------
static void draw_glyph(SDL_Renderer* r, int x, int y, char ch, int scale) {
    if (ch < 0x20 || ch > 0x7F) ch = '?';
    const unsigned char* g = FONT8X8[(int)ch - 0x20];
    for (int row = 0; row < 8; ++row) {
        unsigned char bits = g[row];
        for (int col = 0; col < 8; ++col) {
            if (bits & (1u << col)) {
                SDL_Rect px = { x + col * scale, y + row * scale, scale, scale };
                SDL_RenderFillRect(r, &px);
            }
        }
    }
}
static void draw_text(SDL_Renderer* r, int x, int y, const char* s, int scale) {
    for (; *s; ++s) { draw_glyph(r, x, y, *s, scale); x += 8 * scale + scale; }
} void gui_cosim_set_provider(const GuiCosimProvider *provider) { gui_rf_monitor_set_provider(&g_rf_monitor, provider); }

static const char* hnum(double v, char* buf, size_t n) {
    if      (v >= 1e9) snprintf(buf, n, "%.2fB", v / 1e9);
    else if (v >= 1e6) snprintf(buf, n, "%.1fM", v / 1e6);
    else if (v >= 1e3) snprintf(buf, n, "%.1fK", v / 1e3);
    else               snprintf(buf, n, "%.0f", v);
    return buf;
}

static void gui_perf_report(const char *where, uint64_t now)
{
    double wall_s, emu_s, avg_ms, max_ms, ratio;
    double render_ms = 0.0, upload_ms = 0.0, present_ms = 0.0;
    double rendered = g_perf.rendered_frames ? (double)g_perf.rendered_frames : 1.0;
    if (!g_gui_perf || !g_perf.freq || !g_perf.started || !g_perf.frames) return;
    wall_s = (double)(now - g_perf.started) / (double)g_perf.freq;
    emu_s = (double)g_perf.emu_cycles / 13000000.0;
    avg_ms = 1000.0 * (double)g_perf.frame_ticks /
             ((double)g_perf.freq * (double)g_perf.frames);
    max_ms = 1000.0 * (double)g_perf.max_frame_ticks / (double)g_perf.freq;
    render_ms = 1000.0 * (double)g_perf.render_ticks / ((double)g_perf.freq * rendered);
    upload_ms = 1000.0 * (double)g_perf.upload_ticks / ((double)g_perf.freq * rendered);
    present_ms = 1000.0 * (double)g_perf.present_ticks / ((double)g_perf.freq * rendered);
    ratio = wall_s > 0.0 ? emu_s / wall_s : 0.0;
    fprintf(stderr,
            "GUI_PERF[%s]: frames=%llu wall=%.2fs emu=%.2fs "
            "emu/wall=%.3fx frame_ms=%.3f(avg)/%.3f(max) rendered=%llu "
            "render_ms=%.3f upload_ms=%.3f present_ms=%.3f "
            "lcd_bytes=%llu full=%llu dirty_frames=%llu dirty_pixels=%llu unchanged=%llu\n",
            where ? where : "summary", (unsigned long long)g_perf.frames,
            wall_s, emu_s, ratio, avg_ms, max_ms, (unsigned long long)g_perf.rendered_frames,
            render_ms, upload_ms, present_ms,
            (unsigned long long)g_perf.lcd_upload_bytes,
            (unsigned long long)g_perf.lcd_full_uploads,
            (unsigned long long)g_perf.lcd_dirty_frames,
            (unsigned long long)g_perf.lcd_dirty_pixels,
            (unsigned long long)g_perf.lcd_unchanged_frames);
}

static void gui_perf_frame(const struct Mad2 *m, uint64_t started)
{
    uint64_t now, elapsed;
    if (!g_gui_perf || !g_perf.freq || !started) return;
    now = SDL_GetPerformanceCounter();
    elapsed = now - started;
    g_perf.frames++;
    g_perf.frame_ticks += elapsed;
    if (elapsed > g_perf.max_frame_ticks) g_perf.max_frame_ticks = elapsed;
    if (m) {
        if (g_perf.have_emu && m->rtc_mono >= g_perf.last_emu)
            g_perf.emu_cycles += m->rtc_mono - g_perf.last_emu;
        g_perf.last_emu = m ? m->rtc_mono : 0;
        g_perf.have_emu = 1;
    }
    if (!g_perf.next_report) g_perf.next_report = now + g_perf.freq * 5u;
    if (now >= g_perf.next_report) {
        gui_perf_report("interval", now);
        do { g_perf.next_report += g_perf.freq * 5u; }
        while (g_perf.next_report <= now);
    }
}

static int gui_render_due(void)
{
    uint64_t now, interval;
    if (g_gui_render_hz <= 0 || g_paused) return 1;
    now = SDL_GetPerformanceCounter();
    interval = g_perf.freq / (uint64_t)g_gui_render_hz;
    if (interval == 0) interval = 1;
    if (!g_gui_next_render) {
        g_gui_next_render = now + interval;
        return 1;
    }
    if (now < g_gui_next_render) return 0;
    do { g_gui_next_render += interval; }
    while (g_gui_next_render <= now);
    return 1;
}

// --- public API ------------------------------------------------------------
void gui_init(const struct ModelProfile* prof) {
    // Snapshot all GUI knobs used by the frame/audio paths before opening SDL.
    // Environment strings are process configuration, not per-frame state.
    g_gui_perf = env_enabled("GUI_PERF", 0);
    g_gui_audio_stats = env_enabled("GUIAUDIO_STATS", 0);
    g_gui_audio_meters = env_enabled("GUICOSIM", 0);
    g_gui_speaker_gain = gui_audio_playback_gain_parse(g_boot_trace_config.gui_speaker_gain_db);
    if (g_gui_speaker_gain != 1.0)
        fprintf(stderr, "GUI: host speaker gain %+.2f dB\n", 20*log10(g_gui_speaker_gain));
    {
        const char *e = getenv("GUIVSYNC");
        g_gui_vsync = (!e || !*e) ? 1 : (atoi(e) != 0);
    }
    {
        const char *e = getenv("GUI_RENDER_HZ");
        g_gui_render_hz = (e && *e) ? atoi(e) : 0;
        if (g_gui_render_hz < 0) g_gui_render_hz = 0;
    }
    {
        const char *e = getenv("GUI_RENDERER");
        g_gui_renderer = 0;
        if (e && !strcmp(e, "accelerated")) g_gui_renderer = 1;
        else if (e && !strcmp(e, "software")) g_gui_renderer = 2;
    }
    g_gui_lcd_cache = env_enabled("GUILCDCACHE", 1);
    g_keylog = getenv("GUIKEYLOG") ? 1 : 0; gui_key_record_open(&g_keyrecord, getenv("GUIKEYRECORD"));
    /* Publish the key/net timeline target so the GSM adapter taps (MT SMS +
     * MT/MO call milestones, stamped at the current frame cycle) land in the
     * same ring the Dump-keys button writes. */
    gui_key_record_publish(&g_keyrecord);
    {
        const char *e = getenv("GUIREALTIME");
        const char *drv = getenv("SDL_VIDEODRIVER");
        int headless = drv && !strcmp(drv, "dummy");
        g_gui_realtime = e ? (atoi(e) != 0) : !headless;
    }
    {
        const char *e = getenv("GUIPWRHOLD");
        // Default -2 = lazy: release ahead of the first user key edge (see
        // FAITHFUL POWER BUTTON). Explicit <step> = release at step; -1 = hold.
        g_pwr_release_step = (e && *e) ? atoll(e) : -2;
    }
    {
        const char *e = getenv("GUIREBOOTAT");
        g_gui_reboot_at = (e && *e) ? atoll(e) : -1;
    }
    {
        const char *e = getenv("GUISHOT");
        g_guishot_at = (e && *e) ? atoll(e) : -1;
        if (g_guishot_at == 1) g_guishot_at = 6000000;
        g_guishot_out = getenv("GUISHOT_OUT");
    }
    memset(&g_perf, 0, sizeof g_perf);
    g_gui_next_render = 0;
    // A second init is unusual, but if an audio device is still alive make the
    // diagnostics/ring reset atomic with respect to its callback.
    if (g_audio_dev) SDL_LockAudioDevice(g_audio_dev);
    pcm_stats_reset_counters(); rf_sideband_queue_reset();
    atomic_store_explicit(&g_pcm_head, 0u, memory_order_relaxed);
    atomic_store_explicit(&g_pcm_tail, 0u, memory_order_relaxed);
    atomic_store_explicit(&g_audio_cfg_seq, 0u, memory_order_relaxed);
    audio_cfg_publish((double)DCT3_CODEC_HZ, 0);
    g_audio_codec_published = 0;
    g_audio_queue_samples = 0;
    if (g_audio_dev) SDL_UnlockAudioDevice(g_audio_dev);
    if (prof) {
        g_lcd_w = prof->lcd.width;
        g_lcd_h = prof->lcd.height;
        g_lcd_banks = prof->lcd.banks;
    }
    // Model-aware: build the keypad (family layout + per-model matrix lines), place
    // all buttons (PWR top, volume on the side for Family A, nav+digits below the LCD),
    // and compute the LCD origin + window size. A shell photo (web/shells/) replaces the
    // classic grid when this model has one (GUISHELL=0 opts out).
    shell_try_load(prof);
    build_layout(prof);

    if (SDL_Init(SDL_INIT_VIDEO) != 0) {
        fprintf(stderr, "GUI: SDL_Init failed: %s\n", SDL_GetError());
        return;
    }
    g_perf.freq = SDL_GetPerformanceFrequency();
    g_pcm_stats_freq = g_perf.freq;
    if (g_gui_perf) {
        fprintf(stderr, "GUI_PERF: enabled (frame/render/upload/present timing + LCD dirty stats)\n");
    }
    if (g_gui_audio_stats) {
        fprintf(stderr, "GUIAUDIO_STATS: enabled (SPSC PCM ring diagnostics)\n");
    }
    audio_open();   // best-effort PCM earpiece output (graceful if no device)
    gui_mic_open(g_audio_dev != 0, g_gui_audio_meters, DCT3_CODEC_HZ);     // opt-in PC microphone input (GUIMIC=1)
    g_win = SDL_CreateWindow(DCT3_WIN_TITLE,
                             SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                             g_win_w * GUI_WINDOW_SCALE_PERCENT / 100,
                             g_win_h * GUI_WINDOW_SCALE_PERCENT / 100, SDL_WINDOW_SHOWN);
    if (!g_win) { fprintf(stderr, "GUI: CreateWindow failed: %s\n", SDL_GetError()); return; }
    gui_window_title_update();
    {
        Uint32 flags = (g_gui_renderer == 2) ? SDL_RENDERER_SOFTWARE :
                       (g_gui_renderer == 1) ? SDL_RENDERER_ACCELERATED : 0;
        if (g_gui_vsync) flags |= SDL_RENDERER_PRESENTVSYNC;
        g_ren = SDL_CreateRenderer(g_win, -1, flags);
        if (!g_ren && g_gui_renderer == 0)
            g_ren = SDL_CreateRenderer(g_win, -1, SDL_RENDERER_ACCELERATED |
                                       (g_gui_vsync ? SDL_RENDERER_PRESENTVSYNC : 0));
    }
    if (!g_ren) g_ren = SDL_CreateRenderer(g_win, -1, SDL_RENDERER_SOFTWARE);
    if (!g_ren) { fprintf(stderr, "GUI: CreateRenderer failed: %s\n", SDL_GetError()); return; }
    if (GUI_WINDOW_SCALE_PERCENT != 100)
        SDL_RenderSetLogicalSize(g_ren, g_win_w, g_win_h);
    gui_rf_monitor_bind(&g_rf_monitor, g_win, g_ren, g_win_w, g_win_h, &g_paused, draw_text);
    if (g_shell && g_shell_px) {
        // Photo -> texture (stb gives tightly-packed RGBA = ABGR8888 little-endian).
        // Linear filtering: the photo renders below native size (SHELL_PCT), and
        // nearest-neighbour downscaling shimmers on the body's edges and print.
        SDL_SetHint(SDL_HINT_RENDER_SCALE_QUALITY, "1");
        g_shell_tex = SDL_CreateTexture(g_ren, SDL_PIXELFORMAT_ABGR8888,
                                        SDL_TEXTUREACCESS_STATIC, g_shell_pw, g_shell_ph);
        if (g_shell_tex) {
            SDL_UpdateTexture(g_shell_tex, NULL, g_shell_px, g_shell_pw * 4);
            SDL_SetTextureBlendMode(g_shell_tex, SDL_BLENDMODE_BLEND);
        } else {
            fprintf(stderr, "GUI: shell texture failed (%s) — classic grid\n", SDL_GetError());
            g_shell = NULL;
            build_layout(prof);   // rebuild classic geometry (window is already sized; harmless)
        }
        stbi_image_free(g_shell_px); g_shell_px = NULL;
    }
    if (!lcd_texture_create())
        fprintf(stderr, "GUI: LCD texture unavailable (%s) — using pixel draw loop\n",
                SDL_GetError());
    {
        SDL_RendererInfo ri;
        int window_w, window_h;
        SDL_GetWindowSize(g_win, &window_w, &window_h);
        const char *actual = "unknown";
        if (SDL_GetRendererInfo(g_ren, &ri) == 0 && ri.name) actual = ri.name;
        fprintf(stderr, "GUI: window %dx%d, LCD %dx%d x%d%s renderer=%s requested=%s vsync=%d render_hz=%d lcd_cache=%d\n",
            window_w, window_h, g_lcd_w, g_lcd_h, SCALE, g_shell ? " (shell)" : "",
            actual,
            g_gui_renderer == 2 ? "software" : g_gui_renderer == 1 ? "accelerated" : "auto",
            g_gui_vsync, g_gui_render_hz, g_gui_lcd_cache);
    }
}

// Run before the presentation join so the DSP can retire issued ticks while
// the MCU waits. This function only accesses host-thread clock state.
void gui_pace_frame(uint64_t guest_cycles)
{
    if (!g_gui_realtime || !g_ren) return;
    Uint32 now = SDL_GetTicks();
    if (g_rt_anchored && guest_cycles >= g_rt_cyc0) {
        double guest_ms = (double)(guest_cycles - g_rt_cyc0) / 13000.0;
        double ahead = guest_ms - (double)(Uint32)(now - g_rt_t0);
        if (ahead >= -500.0) {
            if (ahead > 1.0) SDL_Delay((Uint32)(ahead > 250.0 ? 250.0 : ahead));
            return;
        }
    }
    g_rt_t0 = now;
    g_rt_cyc0 = guest_cycles;
    g_rt_anchored = 1;
}

GuiInput gui_frame(struct Mad2* m, struct ARMCore* cpu, long long step,
                   const char* halt_reason) {
    GuiInput gi = {0, 0, 0};
    uint64_t perf_started = 0;
    if (!g_ren || !m) { gi.quit = 1; return gi; }
    if (g_gui_perf) {
        perf_started = SDL_GetPerformanceCounter();
        if (!g_perf.started) g_perf.started = perf_started;
    }
    pcm_mixer_sync_on_attach(m);
#ifndef DCT3_RELEASE
    if (g_timed_playback_active) {
        if (g_timed_buzzer_pending)
            gui_timed_buzzer(m->rtc_mono, m->buzz_div, m->buzz_on);
        gui_audio_timeline_commit_buzz(&g_timed_playback, m->rtc_mono);
    } else
#endif
    {
        double rate = m->pcm_rate > 0.0 ? m->pcm_rate : (double)DCT3_CODEC_HZ;
        audio_cfg_publish(rate, m->pcm_codec_seen ? 1 : 0);
        emu_audio_render(m, mad2_active_dsp(m)); // flush held tones through this guest cycle
    }
    g_gui_step = step; g_keyrecord.last_cycle = m->rtc_mono;

    // FAITHFUL POWER BUTTON: a real user powers the phone on with a MOMENTARY press —
    // held through the power-on-reason gate (~2M steps) then RELEASED. The boot model
    // holds the virtual power key (kbd_special_cols) so that gate clears; but if it is
    // NEVER released, the firmware reads every later keypress as "a key while POWER is
    // held" and does a clean WDT=0 power-off (~6M steps after the press). So with the
    // button stuck down, ANY on-screen/keyboard key powers the phone off instead of
    // driving the UI.
    //
    // The release is LAZY by default: it happens ahead of the first user key edge
    // (see gui_boot_hold_before_key), never on a fixed schedule. Rationale: the
    // release IRQ0 re-phases the firmware's software timers, and releasing during
    // network bring-up flips the RR measurement schedule across a knife-edge — the
    // phone declares limited service (camp-status stuck at 0x10, no signal bars)
    // instead of camping normally. Releasing late (or never, with no user input)
    // keeps the guard-identical camp path. GUIPWRHOLD=<step> restores a fixed
    // release point; GUIPWRHOLD=-1 holds forever (for A/B).
    if (!g_pwr_released && g_pwr_release_step >= 0 && step >= g_pwr_release_step)
        gui_release_boot_hold(m, step, "momentary press done");
    // OUR OWN REBOOT on a 30-second HOLD of PWR (wall-clock): a hard-reset escape
    // hatch, distinct from (and surviving past) the firmware's own ~0.45s power-off.
    // Fires once per hold; boot_trace acts on gi.reboot with an in-process warm reboot
    // (works from the post-halt wait too, so it resets a powered-off/frozen phone).
    if (g_pwr_down_ms && !g_reboot_fired &&
        (SDL_GetTicks() - g_pwr_down_ms) >= PWR_REBOOT_HOLD_MS) {
        g_reboot_fired = 1;
        gi.reboot = 1;
        if (g_keylog) fprintf(stderr, "[gui-key] PWR held 30s -> REQUESTING WARM REBOOT @step %lld\n", step);
    }
    // POWER ON from the OFF state. When the phone is powered off (firmware wrote CCONT
    // WDT=0, e.g. a service-tool shutdown), boot_trace's post-halt wait calls gui_frame
    // with a non-NULL halt_reason. A real user turns the phone back on with a MOMENTARY
    // power-key tap (not the 30s hard-reset hold) — so any PWR press-edge while off boots
    // it via the warm-reboot path (core + mad2 re-init re-asserts the powerup latch;
    // flash/EEPROM in RAM persist, exactly like a hardware power-on). During a normal run
    // (halt_reason == NULL) a PWR tap is NOT a reboot — it's the firmware's own power key.
    if (halt_reason && g_pwr_edge_down) {
        gi.reboot = 1;
        if (g_keylog) fprintf(stderr, "[gui-key] PWR tap while OFF -> power ON (warm reboot) @step %lld\n", step);
    }
    g_pwr_edge_down = 0;   // consume the power-on edge each frame

    // GUIREBOOTAT=<step>: test hook — force exactly one warm reboot at a step, so the
    // warm-reboot path can be verified headlessly (SDL_VIDEODRIVER=dummy) without input.
    if (g_gui_reboot_at >= 0 && !g_gui_reboot_fired && step >= g_gui_reboot_at) {
        g_gui_reboot_fired = 1;
        gi.reboot = 1;
    }

    // --- events: keypad + mouse + control keys ---
    // FAITHFULNESS RULE (Task 4): when no key is pressed the overlay must NOT
    // mutate mad2 state. Keypad bits + irq_pending are touched ONLY on a tracked
    // press/release edge (key_apply), and ALL held keys are force-released on
    // focus loss so a dropped KEYUP can't leave a phantom matrix bit set.
    // Return to MCU execution after each keypad edge. A queued release must
    // not cancel a press in the same emulated instant; SDL retains ordering.
    SDL_Event ev;
    while (SDL_PollEvent(&ev)) { if (gui_rf_monitor_handle_event(&g_rf_monitor, &ev)) continue;
        if (ev.type == SDL_QUIT) { gi.quit = 1; }
        else if (ev.type == SDL_WINDOWEVENT) {
            // Lost keyboard focus or pointer left: release everything held so the
            // matrix returns to idle (0x1F) and the run stays unperturbed.
            if (ev.window.event == SDL_WINDOWEVENT_FOCUS_LOST ||
                ev.window.event == SDL_WINDOWEVENT_LEAVE ||
                ev.window.event == SDL_WINDOWEVENT_MINIMIZED ||
                ev.window.event == SDL_WINDOWEVENT_HIDDEN) {
                if (g_keylog) fprintf(stderr, "[gui-key] window event %d -> force-release @step %lld\n",
                                      ev.window.event, g_gui_step);
                keys_release_all(m);
                goto key_edge_delivered;
            }
        }
        else if (ev.type == SDL_KEYDOWN || ev.type == SDL_KEYUP) {
            int down = (ev.type == SDL_KEYDOWN);
            SDL_Keycode k = ev.key.keysym.sym;
            if (down && ev.key.repeat) continue;   // ignore OS autorepeat (one logical press)
            if (down && k == SDLK_ESCAPE) { gi.quit = 1; continue; }
            // 5510 QWERTY owns SPACE (phone spacebar) and R (letter): on that
            // family the host keys type instead of pausing/rebooting. F8/F12
            // are the family-agnostic alternates (free on every board).
            // (Console branch drops the SPACE binding; kept here since the
            // branch binds SPACE to nothing and RF-monitor pause still works
            // via its own UI binding.)
            { int qwerty = m && m->model && m->model->keypad.family == KP_FAMILY_5510;
            if (down && k == SDLK_SPACE && !qwerty) { g_paused = !g_paused; continue; }
            if (down && k == SDLK_r && !qwerty)     { gi.reboot = 1; continue; } }
            if (down && k == SDLK_F8)     { g_paused = !g_paused; continue; }
            if (down && k == SDLK_F12)    { gi.reboot = 1; continue; }
            if (down && k == SDLK_F9)     { gui_dump_flash(m, step); continue; }
            // keypad matrix edge (mirror src/web/main.c dct3_web_key_raw idiom)
            for (int i = 0; i < KEYPAD_N; ++i) {
                for (int j = 0; j < MAX_KEYS_PER_BTN && KEYPAD[i].keys[j]; ++j)
                    if (KEYPAD[i].keys[j] == k) {
                        if (down) gui_boot_hold_before_key(m, step);
                        key_apply(m, &KEYPAD[i], down);
                        goto key_edge_delivered;
                    }
            }
        }
        else if (ev.type == SDL_MOUSEBUTTONDOWN && ev.button.button == SDL_BUTTON_LEFT) {
            SDL_Point p = { ev.button.x, ev.button.y };
            if (p.x >= g_dump_btn.x && p.x < g_dump_btn.x + g_dump_btn.w &&
                p.y >= g_dump_btn.y && p.y < g_dump_btn.y + g_dump_btn.h &&
                g_dump_btn.w > 0) {
                gui_dump_flash(m, step);
                continue;
            }
            if (p.x >= g_keydump_btn.x && p.x < g_keydump_btn.x + g_keydump_btn.w &&
                p.y >= g_keydump_btn.y && p.y < g_keydump_btn.y + g_keydump_btn.h &&
                g_keydump_btn.w > 0) {
                gui_dump_keys(m, step);
                continue;
            }
            for (int i = 0; i < KEYPAD_N; ++i)
                if (SDL_PointInRect(&p, &KEYPAD[i].rect)) {
                    gui_boot_hold_before_key(m, step); key_apply(m, &KEYPAD[i], 1); g_mouse_btn = i;
                    goto key_edge_delivered;
                }
        }
        else if (ev.type == SDL_MOUSEBUTTONUP && ev.button.button == SDL_BUTTON_LEFT) {
            if (g_mouse_btn >= 0) {
                key_apply(m, &KEYPAD[g_mouse_btn], 0); g_mouse_btn = -1;
                goto key_edge_delivered;
            }
        }
    }
key_edge_delivered:
    if (gui_buzzer_playback_overflow(&g_buzzer_playback))
        gui_buzzer_playback_attach(m);
    gui_buzzer_playback_commit(&g_buzzer_playback, m->rtc_mono,
                              g_paused || (halt_reason && *halt_reason));
    if (g_paused || (halt_reason && *halt_reason)) g_rt_anchored = 0;
    gi.paused = g_paused; gui_rf_monitor_poll(&g_rf_monitor);

    // POWER ON FROM OFF: when the phone is halted/powered-off (boot_trace passes the
    // halt reason here; it is NULL during a live run), a single PWR press turns it back
    // on — i.e. our warm reboot. During a LIVE run a PWR tap is just a momentary power
    // edge (the firmware decides), so this only fires in the halted state.
    if (halt_reason && *halt_reason && g_pwr_edge_down) gi.reboot = 1;
    g_pwr_edge_down = 0;   // consume the edge each frame

    // Presentation rate is a host-only policy. Skipping a frame here does not
    // skip emulation, input, or audio production; it only avoids drawing and
    // presenting until the cached GUI_RENDER_HZ deadline.
    if (!gui_render_due() && !(g_guishot_at >= 0 && !g_guishot_done && step >= g_guishot_at)) {
        if (g_paused || (halt_reason && *halt_reason)) SDL_Delay(16);
        gui_perf_frame(m, perf_started);
        pcm_stats_maybe_report();
        return gi;
    }

    // --- render ---
    uint64_t render_started = g_gui_perf ? SDL_GetPerformanceCounter() : 0;
    if (g_gui_perf) ++g_perf.rendered_frames;
    // Background (panel) charcoal.
    SDL_SetRenderDrawColor(g_ren, 18, 20, 24, 255);
    SDL_RenderClear(g_ren);

    // LCD panel. ON = dark, OFF = light; when the backlight LED is on, the glow
    // colour comes from the EmuHost facade (period-correct per profile: 5210
    // orange, 8250 blue, ...). 0 = no profile colour -> classic yellow-green.
    int lit = emu_led_lcd(m);
    uint32_t glow = emu_led_rgb(m, 0);
    if (!glow) glow = 0x96C878;
    Uint8 off_r = lit ? (Uint8)(glow >> 16)        : 120,
          off_g = lit ? (Uint8)(glow >> 8)         : 130,
          off_b = lit ? (Uint8)glow                : 110;
    Uint8 on_r = 20, on_g = lit ? 40 : 25, on_b = 25;
    // Shell mode: the photo body first — the LCD + key highlights render on top of it.
    if (g_shell && g_shell_tex) {
        SDL_Rect dst = { 0, 0, shpx(g_shell->dw), shpx(g_shell->dh) };
        SDL_RenderCopy(g_ren, g_shell_tex, NULL, &dst);
    }

    int lx = g_lcd_x0, ly = g_lcd_y0;
    if (!lcd_texture_frame(m, off_r, off_g, off_b, on_r, on_g, on_b, lx, ly)) {
        // Fallback is intentionally the original draw path: it preserves the
        // renderer's old behavior if texture allocation, upload, or copy fails.
        SDL_SetRenderDrawColor(g_ren, off_r, off_g, off_b, 255);
        SDL_Rect lcd_bg = { lx, ly, g_lcd_dw, g_lcd_dh };
        SDL_RenderFillRect(g_ren, &lcd_bg);
        SDL_SetRenderDrawColor(g_ren, on_r, on_g, on_b, 255);
        // Shared unpack (mad2_lcd_px): DDRAM bit + the display-control transform —
        // the old inline unpack skipped blank/all-on/inverse, rendering stale DDRAM
        // during screen transitions (web/main.js applied it; the GUI didn't).
        // Dest mapping by integer division: exact in classic mode (dw = w*SCALE) and
        // handles the shell cutout's non-integer scale (the 3310's tall LCD pixels).
        for (int y = 0; y < g_lcd_h; ++y) {
            int dy0 = (y * g_lcd_dh) / g_lcd_h, dy1 = ((y + 1) * g_lcd_dh) / g_lcd_h;
            for (int x = 0; x < g_lcd_w; ++x) {
                if (mad2_lcd_px(&m->display, x, y)) {
                    int dx0 = (x * g_lcd_dw) / g_lcd_w, dx1 = ((x + 1) * g_lcd_dw) / g_lcd_w;
                    SDL_Rect px = { lx + dx0, ly + dy0, dx1 - dx0, dy1 - dy0 };
                    SDL_RenderFillRect(g_ren, &px);
                }
            }
        }
    }

    // --- on-screen keypad (clickable; same matrix as the keyboard) ---
    if (g_shell) {
        // Shell mode: the photo already shows the keys — only mark a HELD key, with a
        // soft translucent highlight over its zone.
        SDL_SetRenderDrawBlendMode(g_ren, SDL_BLENDMODE_BLEND);
        for (int i = 0; i < KEYPAD_N; ++i) {
            if (!KEYPAD[i].held) continue;
            SDL_SetRenderDrawColor(g_ren, 255, 235, 130, 90);
            SDL_RenderFillRect(g_ren, &KEYPAD[i].rect);
        }
        SDL_SetRenderDrawBlendMode(g_ren, SDL_BLENDMODE_NONE);
    } else
    for (int i = 0; i < KEYPAD_N; ++i) {
        SDL_Rect* rc = &KEYPAD[i].rect;
        // button face: brighter when held
        if (KEYPAD[i].held) SDL_SetRenderDrawColor(g_ren, 90, 130, 90, 255);
        else                SDL_SetRenderDrawColor(g_ren, 46, 50, 58, 255);
        SDL_RenderFillRect(g_ren, rc);
        SDL_SetRenderDrawColor(g_ren, 90, 96, 104, 255);   // border
        SDL_RenderDrawRect(g_ren, rc);
        // centered label (8x8 font, scale 2)
        const int kfs = 2;
        int lw = (int)strlen(KEYPAD[i].label) * (8 * kfs + kfs) - kfs;
        int tx = rc->x + (rc->w - lw) / 2;
        int ty = rc->y + (rc->h - 8 * kfs) / 2;
        SDL_SetRenderDrawColor(g_ren, 220, 228, 236, 255);
        draw_text(g_ren, tx, ty, KEYPAD[i].label, kfs);
    }

    // Diag panel: right of the LCD/keypad content (origin computed in build_layout).
    int px0 = g_panel_x0;
    int py = MARGIN; if (gui_rf_monitor_has_provider(&g_rf_monitor)) { gui_rf_monitor_draw_toggle(&g_rf_monitor, px0, py, 1); py += 8 + 8 + 4; }
    const int fs = 2;                 // font scale
    const int lh = 8 * fs + 4;        // line height
    char line[128], hb[24];
    // True cycle total is mad2.rtc_mono (cpu->cycles is rebased/wrapped to dodge 32-bit
    // overflow, so it is NOT the running total). Derive emulated time from it.
    unsigned long long cyc = (unsigned long long)m->rtc_mono;
    double secs = (double)m->rtc_mono / 13.0e6;
    double heap_used = heap_shadow_used_d(m);

    SDL_SetRenderDrawColor(g_ren, 210, 220, 230, 255);
    draw_text(g_ren, px0, py, "DCT3 BOOT-TRACE GUI", fs); py += lh + 4;

    if (!g_paused && (!halt_reason || !*halt_reason)) rtf_sample(m);
    if (g_rtf_smooth >= 0.95)      SDL_SetRenderDrawColor(g_ren, 120, 220, 120, 255);
    else if (g_rtf_smooth >= 0.70) SDL_SetRenderDrawColor(g_ren, 220, 200, 120, 255);
    else                           SDL_SetRenderDrawColor(g_ren, 220, 120, 120, 255);
    snprintf(line, sizeof line, "rtf %.2fx", g_rtf_smooth);
    draw_text(g_ren, px0, py, line, fs); py += lh;

    snprintf(line, sizeof line, "step %s", hnum((double)step, hb, sizeof hb));
    draw_text(g_ren, px0, py, line, fs); py += lh;
    snprintf(line, sizeof line, "cyc  %s", hnum((double)cyc, hb, sizeof hb));
    draw_text(g_ren, px0, py, line, fs); py += lh;
    snprintf(line, sizeof line, secs >= 60.0 ? "time %.1fm" : "time %.1fs",
             secs >= 60.0 ? secs / 60.0 : secs);
    draw_text(g_ren, px0, py, line, fs); py += lh;
    snprintf(line, sizeof line, "fiqs %s", hnum((double)m->fiqs_raised, hb, sizeof hb));
    draw_text(g_ren, px0, py, line, fs); py += lh;
    snprintf(line, sizeof line, "irqs %s", hnum((double)m->irqs_raised, hb, sizeof hb));
    draw_text(g_ren, px0, py, line, fs); py += lh;
    snprintf(line, sizeof line, "heap %s", hnum(heap_used, hb, sizeof hb));
    draw_text(g_ren, px0, py, line, fs); py += lh;
    snprintf(line, sizeof line, "lcd  %s", hnum((double)m->display.data_writes, hb, sizeof hb));
    draw_text(g_ren, px0, py, line, fs); py += lh + 4;

    // Output-device state row: backlight / keypad-LED / buzzer / vibra. Each glyph lights
    // green when its HAL line is asserted (emu_host facade), so every modelled output is
    // visible at a glance (the LCD panel itself also tints for the backlight). The buzzer
    // adds its divider-derived tone Hz; vibra shows when the ringer motor line is driven.
    { int has_kl = !(m->model && m->model->led.no_kbd_led);   // model has a keypad LED?
      int has_vb = !(m->model && m->model->led.no_vibra);     // model has a vibra motor?
      struct { const char* l; int on; int show; } outs[] = {
        { "BL", emu_led_lcd(m),   1      },   // LCD/EL backlight
        { "KL", emu_led_kbd(m),   has_kl },   // keypad LED (absent on the serial-keypad 5110)
        { "BZ", emu_buzzer_on(m), 1      },   // PWM buzzer/ringer
        { "VB", emu_vibra_on(m),  has_vb },   // vibra motor (absent on the 5110 NSE-1)
      };
      int ox = px0;
      for (int i = 0; i < 4; ++i) {
          if (!outs[i].show) continue;        // omit a glyph the model physically lacks
          if (outs[i].on) SDL_SetRenderDrawColor(g_ren, 120, 220, 120, 255);
          else            SDL_SetRenderDrawColor(g_ren,  70,  76,  84, 255);
          draw_text(g_ren, ox, py, outs[i].l, fs);
          ox += 3 * (8 * fs + fs);
      }
      py += lh;
      if (emu_buzzer_on(m) && emu_buzzer_div(m)) {
          SDL_SetRenderDrawColor(g_ren, 150, 200, 150, 255);
          snprintf(line, sizeof line, "buzz %uHz", 13000000u / emu_buzzer_div(m));
          draw_text(g_ren, px0, py, line, fs);
      }
      py += lh + 4;
    }

    if (g_paused) {
        SDL_SetRenderDrawColor(g_ren, 255, 220, 80, 255);
        draw_text(g_ren, px0, py, "** PAUSED **", fs);
    } else {
        SDL_SetRenderDrawColor(g_ren, 120, 200, 120, 255);
        draw_text(g_ren, px0, py, "running", fs);
    }
    py += lh + 4;

    SDL_SetRenderDrawColor(g_ren, 150, 160, 170, 255);
    draw_text(g_ren, px0, py, "click keypad", fs); py += lh;
    draw_text(g_ren, px0, py, "or kbd keys", fs);  py += lh;
    // 5510 QWERTY owns SPACE/R (phone spacebar/letter): pause/reboot are F8/F12 there.
    { int qw = m && m->model && m->model->keypad.family == KP_FAMILY_5510;
    draw_text(g_ren, px0, py, qw ? "F8 pause" : "SPACE pause", fs); py += lh;
    draw_text(g_ren, px0, py, qw ? "F12 reboot" : "R reboot", fs);  py += lh; }
    draw_text(g_ren, px0, py, "F9 dump flash", fs);py += lh;
    draw_text(g_ren, px0, py, "ESC quit", fs);     py += lh + 6;

    // Dump-flash button: clickable panel row (hit-tested in the mouse handler)
    // + last-dump status underneath.
    {
        const char* bl = "[DUMP FLASH]";
        int bw = (int)strlen(bl) * (8 * fs + fs) - fs + 16;
        int bh = lh + 6;
        g_dump_btn.x = px0; g_dump_btn.y = py; g_dump_btn.w = bw; g_dump_btn.h = bh;
        SDL_SetRenderDrawColor(g_ren, 46, 50, 58, 255);
        SDL_RenderFillRect(g_ren, &g_dump_btn);
        SDL_SetRenderDrawColor(g_ren, 90, 96, 104, 255);
        SDL_RenderDrawRect(g_ren, &g_dump_btn);
        SDL_SetRenderDrawColor(g_ren, 220, 228, 236, 255);
        draw_text(g_ren, px0 + 8, py + 3, bl, fs);
        py += bh + 2;
        if (g_dump_status[0]) {
            SDL_SetRenderDrawColor(g_ren, 150, 200, 150, 255);
            char ds[32];
            snprintf(ds, sizeof ds, "%.31s", g_dump_status);
            // wrap the status at panel width (~13 chars at fs=2)
            for (size_t i = 0; i < strlen(ds); i += 13) {
                char ln2[14]; size_t l2 = strlen(ds + i) < 13 ? strlen(ds + i) : 13;
                memcpy(ln2, ds + i, l2); ln2[l2] = 0;
                draw_text(g_ren, px0, py, ln2, fs); py += lh;
            }
        }
    }

    // Dump-keys button: clickable panel row (hit-tested in the mouse handler)
    // + last-dump status underneath. Dumps the always-on key ring, GSM
    // milestone notes and still-held keys to a timestamped JSON file whose
    // key objects stay REPLAY-compatible (net objects are skipped).
    {
        const char* bl = "[DUMP KEYS]";
        int bw = (int)strlen(bl) * (8 * fs + fs) - fs + 16;
        int bh = lh + 6;
        g_keydump_btn.x = px0; g_keydump_btn.y = py; g_keydump_btn.w = bw; g_keydump_btn.h = bh;
        SDL_SetRenderDrawColor(g_ren, 46, 50, 58, 255);
        SDL_RenderFillRect(g_ren, &g_keydump_btn);
        SDL_SetRenderDrawColor(g_ren, 90, 96, 104, 255);
        SDL_RenderDrawRect(g_ren, &g_keydump_btn);
        SDL_SetRenderDrawColor(g_ren, 220, 228, 236, 255);
        draw_text(g_ren, px0 + 8, py + 3, bl, fs);
        py += bh + 2;
        if (g_keydump_status[0]) {
            SDL_SetRenderDrawColor(g_ren, 150, 200, 150, 255);
            char ds[32];
            snprintf(ds, sizeof ds, "%.31s", g_keydump_status);
            for (size_t i = 0; i < strlen(ds); i += 13) {
                char ln2[14]; size_t l2 = strlen(ds + i) < 13 ? strlen(ds + i) : 13;
                memcpy(ln2, ds + i, l2); ln2[l2] = 0;
                draw_text(g_ren, px0, py, ln2, fs); py += lh;
            }
        }
    }

    if (halt_reason && *halt_reason) {
        // Task 3: show boot_trace's ACTUAL reason string (no heuristic), and
        // colour-code by severity. A clean power-off (CCONT WDT=0) is a normal
        // run-end, NOT a fault — render it neutral; everything else (wild-PC,
        // CCONT-reset, spin, harness fault) is a red fault. We classify purely
        // from the reason text the harness produced (see src/harness/fault.c),
        // never re-deriving it from emulator state.
        int clean = (strstr(halt_reason, "POWER-OFF") != NULL) ||
                    (strstr(halt_reason, "powered off") != NULL) ||
                    (strstr(halt_reason, "budget") != NULL) ||
                    (strstr(halt_reason, "window closed") != NULL);
        if (clean) {
            SDL_SetRenderDrawColor(g_ren, 150, 200, 150, 255);   // neutral/green
            draw_text(g_ren, px0, py, "STOPPED:", fs);
        } else {
            SDL_SetRenderDrawColor(g_ren, 255, 70, 70, 255);     // red fault
            draw_text(g_ren, px0, py, "FAULT:", fs);
        }
        py += lh;
        // wrap the reason at ~16 chars per line
        char buf[64]; size_t n = strlen(halt_reason);
        for (size_t i = 0; i < n; i += 16) {
            size_t len = n - i < 16 ? n - i : 16;
            memcpy(buf, halt_reason + i, len); buf[len] = 0;
            draw_text(g_ren, px0, py, buf, fs); py += lh;
        }
        // step + cyc, so the halt context is fully readable on-screen.
        SDL_SetRenderDrawColor(g_ren, 200, 205, 215, 255);
        snprintf(line, sizeof line, "@step %s", hnum((double)step, hb, sizeof hb));
        draw_text(g_ren, px0, py, line, fs); py += lh;
        snprintf(line, sizeof line, "@%s (%.1fs)", hnum((double)cyc, hb, sizeof hb), secs);
        draw_text(g_ren, px0, py, line, fs); py += lh;
    }

    if (gui_rf_monitor_panel_visible(&g_rf_monitor)) {
        gui_host_status_update();
        gui_rf_monitor_draw(&g_rf_monitor, g_panel_x0 + PANEL_W + GUI_RF_PANEL_GAP, MARGIN);
    }

    // GUISHOT=<step>: capture the rendered window to a BMP once at that step (default
    // 6M when set to "1"). Lets the GUI be screenshotted headlessly / when the display
    // is locked (SDL_RenderReadPixels grabs the backbuffer regardless of visibility),
    // then converted to PNG and viewed. GUISHOT_OUT overrides the path.
    {
        if (g_guishot_at >= 0 && !g_guishot_done && step >= g_guishot_at) {
            int w = 0, h = 0; SDL_GetRendererOutputSize(g_ren, &w, &h);
            SDL_Surface* s = SDL_CreateRGBSurfaceWithFormat(0, w, h, 32, SDL_PIXELFORMAT_ARGB8888);
            if (s && SDL_RenderReadPixels(g_ren, NULL, SDL_PIXELFORMAT_ARGB8888, s->pixels, s->pitch) == 0) {
                const char* out = g_guishot_out; if (!out || !*out) out = "/tmp/gui_shot.bmp";
                SDL_SaveBMP(s, out);
                fprintf(stderr, "GUI: screenshot @step %lld -> %s\n", step, out);
            }
            if (s) SDL_FreeSurface(s);
            g_guishot_done = 1;
        }
    }

    if (g_gui_perf && render_started) {
        uint64_t elapsed = SDL_GetPerformanceCounter() - render_started;
        g_perf.render_ticks += elapsed;
        if (elapsed > g_perf.render_max_ticks) g_perf.render_max_ticks = elapsed;
    }
    {
        uint64_t present_started = g_gui_perf ? SDL_GetPerformanceCounter() : 0;
        SDL_RenderPresent(g_ren);
        if (g_gui_perf) {
            uint64_t elapsed = SDL_GetPerformanceCounter() - present_started;
            g_perf.present_ticks += elapsed;
            if (elapsed > g_perf.present_max_ticks) g_perf.present_max_ticks = elapsed;
        }
    }
    // When paused/halt-wait, don't spin the CPU at 100% — a small delay is fine
    // (boot_trace calls us in a tight wait-loop in those states).
    if (g_paused || (halt_reason && *halt_reason)) SDL_Delay(16);
    gui_perf_frame(m, perf_started);
    pcm_stats_maybe_report();
    return gi;
}

int gui_quit_pending(void)
{
    SDL_Event event;

    if (!g_win)
        return 0;
    /* The core can spend appreciable wall time in a co-sim slice before its
     * regular rendered frame.  Pump here so a desktop close request remains
     * responsive, but peek rather than consume: gui_frame() still owns normal
     * input translation and its emulated-time ordering. */
    SDL_PumpEvents();
    return SDL_PeepEvents(&event, 1, SDL_PEEKEVENT,
                          SDL_QUIT, SDL_QUIT) > 0;
}

void gui_shutdown(void) { gui_key_record_close(&g_keyrecord, g_keyrecord.last_cycle);
    gui_key_record_publish(NULL);
    gui_mic_close();
    if (g_audio_dev) { SDL_CloseAudioDevice(g_audio_dev); g_audio_dev = 0; }
    if (g_gui_audio_stats) pcm_stats_report("final");
    if (g_gui_perf && g_perf.started)
        gui_perf_report("final", SDL_GetPerformanceCounter());
    lcd_texture_destroy(); gui_rf_monitor_shutdown(&g_rf_monitor);
    if (g_ren) { SDL_DestroyRenderer(g_ren); g_ren = NULL; }
    if (g_win) { SDL_DestroyWindow(g_win); g_win = NULL; }
    SDL_Quit();
}

#endif // DCT3_SDL
