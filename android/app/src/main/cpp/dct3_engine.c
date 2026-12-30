// Android owns the audio buffer, input and batch pacing. The shared guest
// step and machine lifecycle drive the 3410 under the same lock as key events.

#include "dct3_engine.h"

#include <limits.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "core/dct3_core.h"
#include "harness/arm_boot_image.h"
#include "hw/mad2/mad2.h"
#include "machine/machine.h"   // Dct3Machine owns the whole handset (Phase 10.5)
#include "host/audio.h"   // EmuHost — the shared HAL observation/input contract
#include "host/guest_step.h"
#include "host/power_replay.h"
#include "models/model.h"
#include "harness/harness.h"
#include "harness/dsp_image_request.h"
#include "services/cobba_serial.h"
#include "services/rom6_identity.h"

#ifdef __ANDROID__
#include <android/log.h>
#define LOG_TAG "dct3engine"
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO,  LOG_TAG, __VA_ARGS__)
#define LOGE(...) __android_log_print(ANDROID_LOG_ERROR, LOG_TAG, __VA_ARGS__)
#else
#define LOGI(...) fprintf(stderr, "[dct3engine] " __VA_ARGS__)
#define LOGE(...) fprintf(stderr, "[dct3engine] " __VA_ARGS__)
#endif

// The power key is held from machine_init() (models the user holding PWR through a cold
// boot) so the power-on-reason gate sees it; auto-release after the gate has settled,
// same window + rationale as src/web/main.c's PWR_RELEASE_STEP.
#define PWR_RELEASE_STEP 12000000LL

static pthread_mutex_t g_lock = PTHREAD_MUTEX_INITIALIZER;

// --- PCM audio (the shared HAL pcm_sink -> a ring the UI thread drains) --------
// src/host/audio.c's unified mixer renders the PWM buzzer + the DSP HLE tone (keypad
// beeps, ringtones — the 3410 has no C54x codec, so this is the only audio source)
// into ch1 (earpiece) samples at EMU_AUDIO_HZ (48 kHz), driven off m->rtc_mono, which
// the MAD2 timer tick already advances every step. All ring access here happens either
// from inside a g_lock-held region (the producer, called from step_once) or takes
// g_lock itself (the consumer), so no separate lock is needed.
#define AUDIO_RING_SZ  16384u          // power of two; ~0.34 s at 48 kHz
#define AUDIO_RING_MASK (AUDIO_RING_SZ - 1u)
static int16_t  g_audio_ring[AUDIO_RING_SZ];
static unsigned g_audio_head = 0, g_audio_tail = 0;

static void pcm_sink_cb(struct Mad2* m, int ch, int16_t sample) {
    (void)m;
    if (ch != 1) return;   // earpiece channel only, matches every other frontend
    unsigned head = g_audio_head;
    if ((unsigned)(head - g_audio_tail) >= AUDIO_RING_SZ - 1u) return;   // full -> drop
    g_audio_ring[head & AUDIO_RING_MASK] = sample;
    g_audio_head = head + 1u;
}

static DCT3Core*            g_core   = NULL;
static Dct3Machine          g_mach;   // whole handset; device model at g_mach.mad2
static const ModelProfile*  g_model  = NULL;
static HarnessConfig        g_hc;
static PowerReplay          g_power_replay;
static int64_t              g_step     = 0;
static int                  g_booted   = 0;
static int                  g_faulted  = 0;
static bool                 g_release_pending;

static void rom6_identity_log(void* ctx, const char* text) {
    (void)ctx;
    if (text) LOGI("%s", text);
}

/* Each boot resets the instruction epoch, audio queue and observers.
 * A comparator wake has no power key to release. Caller holds g_lock. */
static void start_frontend(PowerStart start) {
    g_mach.mad2.pcm_sink = pcm_sink_cb;
    g_audio_head = g_audio_tail = 0;
    g_step = 0;
    g_release_pending = start != POWER_START_RTC;
    g_hc = (HarnessConfig){0};
    harness_init(&g_hc, &g_mach, 0, 0, 16);
}

static bool restart(PowerStart start) {
    if (start != POWER_START_NONE)
        g_mach.mad2.reset_request = 1;
    if (machine_warm_reset(g_core, &g_mach, NULL) != MACHINE_WARM_RESET_DONE) {
        LOGE("Handset reset failed\n");
        g_faulted = 1;
        return false;
    }
    start_frontend(start);
    return true;
}

/* A terminal event or a new boot ends this budget. Do not carry the
 * old cycle deadline into the next machine epoch. */
static bool step_once(void) {
    HarnessStatus hs = harness_observe(&g_hc, &g_mach, g_core, g_step);
    if (hs == HARNESS_FAULT_HALT) {
        harness_fault_report(&g_hc, &g_mach, g_core, g_hc.fault_reason);
        LOGE("FAULT HALT: %s\n%s", g_hc.fault_reason ? g_hc.fault_reason : "?", g_mach.diag.postmortem);
        g_faulted = 1;
        return false;
    }
    if (hs == HARNESS_POWERED_OFF) return false;
    if (g_release_pending && g_step >= PWR_RELEASE_STEP) {
        g_mach.mad2.keypad.special_cols = 0;
        g_mach.mad2.irq_pending |= 0x01;
        g_release_pending = false;
    }
    guest_step_advance(&g_mach, g_core, NULL, NULL);
    if (guest_warm_reset_pending(&g_mach)) {
        restart(POWER_START_NONE);
        return false;
    }
    harness_post_step(&g_hc, &g_mach, g_core);
    struct ARMCore *cpu = &g_core->cpu;
    guest_interrupt_enter(&g_mach, cpu, guest_interrupt_poll(&g_mach, cpu), &g_hc, g_step);
    g_step++;
    return true;
}

int dct3and_boot(const char* path) {
    return dct3and_boot_with_clock(path, -1, -1);
}

int dct3and_boot_with_clock(const char* path, int seconds, int64_t delay_ms) {
    if (seconds < -1 || seconds > 86399 || delay_ms < -1 || delay_ms > UINT32_MAX)
        return -5;
    PowerReplay plan;
    if (delay_ms >= 0)
        plan = (PowerReplay){.delay_ms = (uint32_t)delay_ms, .pending = true};
    else if (!power_replay_init(&plan, getenv("POWER_ON_AFTER_MS")))
        return -5;

    pthread_mutex_lock(&g_lock);
    g_booted = 0;
    if (!g_core) g_core = dct3_core_create();
    else         dct3_core_reset(g_core);
    if (!g_core) { pthread_mutex_unlock(&g_lock); return -4; }
    // The app keeps firmware.fls in its own files directory.
    dct3_map_arm_boot_rom(g_core, false);
    const char *slash = strrchr(path, '/');
    char boot_path[PATH_MAX];
    int prefix = slash ? (int)(slash + 1 - path) : 0;
    int len = snprintf(boot_path, sizeof boot_path, "%.*s%s", prefix, path, DCT3_ARM_BOOT_PATH);
    if (len > 0 && (size_t)len < sizeof boot_path)
        dct3_load_arm_boot_rom(g_core, boot_path);
    else
        dct3_set_arm_boot_rom(g_core, NULL, 0);
    // Cold power-on: a reboot must start from the same zero RAM state as the very
    // first boot (dct3_core_create callocs to zero) — else boot-gating flags that
    // should read 0 are stale and the firmware never comes up.
    memset(g_core->ram, 0, DCT3_RAM_SIZE);

    FILE* f = fopen(path, "rb");
    if (!f) { pthread_mutex_unlock(&g_lock); return -1; }
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (n <= 0) { fclose(f); pthread_mutex_unlock(&g_lock); return -2; }
    uint8_t* b = (uint8_t*)malloc((size_t)n);
    if (!b || fread(b, 1, (size_t)n, f) != (size_t)n) {
        free(b); fclose(f); pthread_mutex_unlock(&g_lock); return -3;
    }
    fclose(f);

    g_model = model_default();   // DCT3_MODEL_3410_ONLY registry -> always the 3410
    Rom6IdentityReport identity_report;
    memset(&identity_report, 0, sizeof identity_report);
    int have_runtime_identity = 0;
    // Android currently loads one complete .fls image: its in-flash EEPROM is
    // already present and there is no later JNI/NVRAM overlay. Prepare identity
    // against those final bytes before copying them into emulated flash or
    // constructing the machine. The profile flag is the opt-in descriptor; the
    // selector is carried by identity.msid[0] and validated by the service.
    if (g_model && g_model->rom6_identity &&
        g_model->mem.eeprom_base >= g_model->mem.flash_base) {
        size_t eeprom_off = (size_t)(g_model->mem.eeprom_base -
                                     g_model->mem.flash_base);
        if (eeprom_off < (size_t)n) {
            size_t eeprom_len = g_model->mem.eeprom_size;
            if (eeprom_len > (size_t)n - eeprom_off)
                eeprom_len = (size_t)n - eeprom_off;

            Rom6IdentityConfig identity_cfg;
            memset(&identity_cfg, 0, sizeof identity_cfg);
            identity_cfg.key_lo = ROM6_ID_KEY_LO_DEFAULT;
            identity_cfg.key_hi = ROM6_ID_KEY_HI_DEFAULT;
            identity_cfg.emit = rom6_identity_log;
            // The modeled/default DSP key is the COBBA encoded by the profile's
            // pinned MSID. Runtime identity from the loaded records supersedes
            // this only after machine construction and before its first step.
            cobba_serial_resolve_msid(g_model->identity.msid,
                                      identity_cfg.dsp_key);
            int identity_code = rom6_identity_prepare(
                b, (size_t)n, eeprom_off, eeprom_len,
                g_model->identity.msid, g_model->identity.imei14,
                &identity_cfg, &identity_report);
            have_runtime_identity = identity_code == ROM6_ID_CONSISTENT ||
                                    identity_code == ROM6_ID_BAKED;
        }
    }
    dct3_write_bytes(g_core, g_model->mem.flash_base, b, (size_t)n);
    free(b);
    dct3_fix_mcu_checksum(g_core);

    SimState retained;
    machine_save_sim_tray(&g_mach, &retained);
    memset(&g_mach.mad2, 0, sizeof g_mach.mad2);
    {
        Dsp54ImageRequest image_request;
        dsp54_image_request_from_env(g_model, &image_request);
        if (machine_init_with_image_request(&g_mach, g_model, &image_request) !=
            DSP54_IMAGE_RESOLVE_OK) {
            pthread_mutex_unlock(&g_lock);
            return -6;
        }
    }
    if (seconds >= 0)
        machine_seed_rtc(&g_mach.mad2.rtc, (uint32_t)seconds);
    if (have_runtime_identity)
        machine_set_runtime_identity(&g_mach, identity_report.msid,
                                    identity_report.have_msid,
                                    identity_report.cobba, 1);
    // A restart replaces the handset session and retains the mounted card.
    if (sim_image_size(&retained.card))
        machine_restore_sim_tray(&g_mach, &retained);
    g_mach.mad2.mem = g_core->ram;
    g_mach.mad2.mem_mask = DCT3_RAM_MASK;

    model_resolve(g_model, g_core->ram, DCT3_RAM_MASK, &g_mach.mad2.fw);

    dct3_set_io_hooks(g_core, &g_mach, g_model->mem.io_lo, g_model->mem.io_hi, mad2_read, mad2_write);
    dct3_set_io_range2(g_core, g_model->mem.flash_base,
                       g_model->mem.flash_base + g_model->mem.flash_size);
    dct3_set_io2_fetch_hook(g_core, &g_mach, machine_flash_fetch_words);
    dct3_set_bus_timing(g_core, g_model->board.timing);
    dct3_boot_at(g_core, g_model->mem.boot_entry);
    g_power_replay = plan;
    g_faulted = 0;
    start_frontend(POWER_START_KEY);
    g_booted = 1;
    LOGI("booted model=%s flash=%ld bytes lcd=%dx%d", g_model->name, n,
         g_model->lcd.width, g_model->lcd.height);

    pthread_mutex_unlock(&g_lock);
    return 0;
}

void dct3and_run_cycles(int n_cycles) {
    pthread_mutex_lock(&g_lock);
    if (!g_booted || g_faulted || n_cycles <= 0) { pthread_mutex_unlock(&g_lock); return; }
    if (g_mach.mad2.power_off) {
        PowerStart start = power_replay_advance(&g_power_replay, &g_mach, (uint64_t)n_cycles);
        if (start != POWER_START_NONE) restart(start);
        pthread_mutex_unlock(&g_lock);
        return;
    }
    const uint64_t before = g_mach.mad2.rtc_mono;
    for (int guard = 20000000; guard > 0 && !g_mach.mad2.power_off; --guard) {
        if (g_mach.mad2.rtc_mono - before >= (uint64_t)n_cycles || !step_once())
            break;
    }
    emu_audio_render(&g_mach.mad2, machine_active_dsp(&g_mach));
    pthread_mutex_unlock(&g_lock);
}

int dct3and_read_audio(int16_t* out, int max_samples) {
    pthread_mutex_lock(&g_lock);
    unsigned avail = g_audio_head - g_audio_tail;
    unsigned n = (unsigned)max_samples < avail ? (unsigned)max_samples : avail;
    for (unsigned i = 0; i < n; i++) out[i] = g_audio_ring[(g_audio_tail + i) & AUDIO_RING_MASK];
    g_audio_tail += n;
    pthread_mutex_unlock(&g_lock);
    return (int)n;
}

int dct3and_audio_rate(void) {
    return EMU_AUDIO_HZ;   // the HLE mixer's fixed output rate (mad2.h)
}

int dct3and_lcd_width(void) {
    pthread_mutex_lock(&g_lock);
    int w = g_model ? g_model->lcd.width : 0;
    pthread_mutex_unlock(&g_lock);
    return w;
}

int dct3and_lcd_height(void) {
    pthread_mutex_lock(&g_lock);
    int h = g_model ? g_model->lcd.height : 0;
    pthread_mutex_unlock(&g_lock);
    return h;
}

void dct3and_render_pixels(uint32_t* out, int out_len, uint32_t on_argb, uint32_t off_argb) {
    pthread_mutex_lock(&g_lock);
    if (!g_booted || !g_model || !out) { pthread_mutex_unlock(&g_lock); return; }
    int w = g_model->lcd.width, h = g_model->lcd.height;
    if (out_len < w * h) { pthread_mutex_unlock(&g_lock); return; }
    for (int y = 0; y < h; y++)
        for (int x = 0; x < w; x++)
            out[y * w + x] = mad2_lcd_px(&g_mach.mad2.display, x, y) ? on_argb : off_argb;
    pthread_mutex_unlock(&g_lock);
}

int dct3and_key_event(int key_id, int down) {
    pthread_mutex_lock(&g_lock);
    if (!g_booted || !g_model) { pthread_mutex_unlock(&g_lock); return 0; }
    const KeyLine* k = emu_keyline(g_model, key_id);
    if (!k) { pthread_mutex_unlock(&g_lock); return 0; }   // key not present on the 3410
    if (g_mach.mad2.power_off) {
        if (key_id != KK_PWR || !down || g_mach.mad2.ccont.battery_removed) {
            pthread_mutex_unlock(&g_lock);
            return 1;
        }
        // A pending alarm wins even when PWR arrives between two batches.
        PowerStart start = power_replay_advance(&g_power_replay, &g_mach, 0);
        if (!restart(start == POWER_START_RTC ? start : POWER_START_KEY) ||
            start != POWER_START_NONE) {
            pthread_mutex_unlock(&g_lock);
            return 1;
        }
    }
    if (key_id == KK_PWR) {
        if (!down && !(g_mach.mad2.keypad.special_cols & k->special)) {
            pthread_mutex_unlock(&g_lock);
            return 1;
        }
        g_release_pending = false;
    }
    if (k->special) {
        emu_key_special(&g_mach.mad2, k->special, down);   // PWR-class special-scan
    } else {
        int row = k->row & 7, col = k->col & 7;
        if (down) g_mach.mad2.keypad.norm_cols[row] |=  (uint8_t)(1u << col);
        else      g_mach.mad2.keypad.norm_cols[row] &= (uint8_t)~(1u << col);
        mad2_keypad_irq(&g_mach.mad2.keypad, g_mach.mad2.mem, g_mach.mad2.mem_mask, g_mach.mad2.model ? g_mach.mad2.model->mem.mmio_base : 0, &g_mach.mad2.irq_pending);
    }
    pthread_mutex_unlock(&g_lock);
    return 1;
}

int dct3and_is_powered_off(void) {
    pthread_mutex_lock(&g_lock);
    int off = g_booted && g_mach.mad2.power_off;
    pthread_mutex_unlock(&g_lock);
    return off;
}

int dct3and_is_faulted(void) {
    pthread_mutex_lock(&g_lock);
    int f = g_faulted;
    pthread_mutex_unlock(&g_lock);
    return f;
}

void dct3and_shutdown(void) {
    pthread_mutex_lock(&g_lock);
    if (g_core) { dct3_core_destroy(g_core); g_core = NULL; }
    g_booted = 0;
    g_model = NULL;
    pthread_mutex_unlock(&g_lock);
}
