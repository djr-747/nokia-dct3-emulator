// Android HLE-only link stub for the physical C54x DSP backend.
//
// src/machine/machine.c references &mad2_dsp_c54x under `#ifndef __EMSCRIPTEN__`
// (ROM-4 cosim selection + c54x-bound profile fallback). The wasm build compiles
// those branches out; every native binary links the real backend from
// src/dsp/c54x/ (C54X_SRCS). This frontend is the third composition — native but
// HLE-only: the DCT3_MODEL_3410_ONLY registry holds exactly one profile and it
// binds the ROM-6 HLE engine, so neither branch can ever select the c54x backend
// here (selection needs a ROM-4 profile + DSP54_COSIM, or a c54x-bound profile).
//
// The reference still needs a *definition* at link time, so this TU provides one
// that fails closed: reads/writes fall through to the default MAD2 path (return
// 0 = unhandled, exactly what an absent backend means), and any lifecycle, pump,
// or snapshot hook aborts with a logcat-visible message instead of running a
// half-present DSP. If a future profile ever binds c54x on Android, the correct
// fix is to link the real src/dsp/c54x/ backend (a src-side ownership decision),
// not to flesh out this stub.
//
// This file is Android-frontend-owned (like dct3_jni.c), NOT part of the shared
// composition: android/check_android_closure.py expects it here and does NOT
// require it in mk/components/*.mk.

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "models/model.h"   // DspOps

#ifdef __ANDROID__
#include <android/log.h>
#define STUB_LOG(...) __android_log_print(ANDROID_LOG_ERROR, "dct3engine", __VA_ARGS__)
#else
#define STUB_LOG(...) fprintf(stderr, "[dct3engine] " __VA_ARGS__)
#endif

static void stub_unreachable(const char* what) {
    STUB_LOG("FATAL: C54x backend stub reached via %s — the 3410-HLE build links no C54x\n", what);
    abort();
}

static int stub_read(struct Mad2* m, uint32_t addr, int size, uint32_t ram_value, uint32_t* out) {
    (void)m; (void)addr; (void)size; (void)ram_value; (void)out;
    return 0;   // unhandled -> fall through to the normal mad2 read path
}

static int stub_write(struct Mad2* m, uint32_t addr, int size, uint32_t value) {
    (void)m; (void)addr; (void)size; (void)value;
    return 0;   // unhandled -> normal mad2_write processing continues
}

static void stub_tick(struct Mad2* m) {
    (void)m;
    stub_unreachable("tick");
}

static int stub_init(struct Mad2* m) {
    (void)m;
    stub_unreachable("init");
    return -1;
}

// Present only to satisfy the machine.c link reference. Never selected in the
// 3410-only registry; every entry point above fails closed if it ever is.
const DspOps mad2_dsp_c54x = {
    .name = "c54x-unavailable-android-stub",
    .read = stub_read,
    .write = stub_write,
    .tick = stub_tick,
    .sync_cycle = NULL,
    .next_wake = NULL,
    .advance_to = NULL,
    .hle_tone = NULL,
    .init = stub_init,
    .reset = NULL,
    .destroy = NULL,
    .snapshot_size = NULL,
    .snapshot_save = NULL,
    .snapshot_load = NULL,
};
