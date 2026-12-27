#include "web/identity.h"
#include "services/rom6_identity.h"
#include "services/rom6_audio_provision.h"
#ifdef DCT3_WEB_COSIM
#include "web/cosim.h"
#endif
#include <emscripten.h>
#include <stdio.h>

/* The shared service verifies the hint against the loaded EEPROM. A stale
 * hint, an unavailable store, or a different image still takes the normal path. */
EM_JS(int, load_serial_hint, (const char *model), {
    const name = UTF8ToString(model);
    // A host can prepare factory state offline. A Web Worker and a Node
    // packager can use this per-instance cache without browser storage.
    const hints = Module['rom6IdentityHints'];
    const hint = hints && hints[name];
    if (Number.isInteger(hint) && hint >= 0 && hint <= 0xffffff) return hint;
    try {
        const value = globalThis.localStorage.getItem("dct3_rom6_serial_" + name);
        return value !== null && /^[0-9a-f]{6}$/.test(value) ? parseInt(value, 16) : -1;
    } catch (e) { return -1; }
});

EM_JS(void, save_serial_hint, (const char *model, int serial), {
    const name = UTF8ToString(model);
    const hints = Module['rom6IdentityHints'];
    if (hints) hints[name] = serial;
    try {
        globalThis.localStorage.setItem("dct3_rom6_serial_" + name,
                                        serial.toString(16).padStart(6, "0"));
    } catch (e) {}
});

// The core reports progress using carriage returns. Browser stderr can
// buffer that whole line until the search ends. Send only the fraction
// to a host that supplies a progress callback.
EM_JS(int, identity_progress, (const char *line), {
    const report = Module['rom6IdentityProgress'];
    if (typeof report !== "function") return 0;
    const counts = /([0-9]+)[/]([0-9]+) keys/.exec(UTF8ToString(line));
    if (!counts || !Number(counts[2])) return 0;
    report(Number(counts[1]) / Number(counts[2]));
    return 1;
});

static void identity_log(void *ctx, const char *line) {
    (void)ctx;
    if (line && line[0] == '\r' && identity_progress(line)) return;
    if (line) fputs(line, stderr);
}

static void publish_identity(void *ctx, const Rom6IdentityReport *rep) {
    Dct3Machine *machine = ctx;
    int valid = (rep->code == ROM6_ID_CONSISTENT || rep->code == ROM6_ID_BAKED) && rep->have_msid;
    machine_set_runtime_identity(machine, rep->msid, valid, rep->cobba, valid);
#ifdef DCT3_WEB_COSIM
    web_cosim_set_serial(valid ? rep->cobba : NULL);
#endif
    if (valid && rep->cobba[0] == 0) {
        int serial = rep->cobba[1] << 16 | rep->cobba[2] << 8 | rep->cobba[3];
        save_serial_hint(machine->mad2.model->name, serial);
    }
}

int web_identity_prepare(Dct3Machine *machine, DCT3Core *core,
                         const ModelProfile *model, size_t image_size, int opt_out) {
    if (!core || !model) return ROM6_ID_ERROR;
    if (!model->rom6_identity) return ROM6_ID_NOOP;
    const IdentitySpec *board = model_boot_identity(model,
        core->ram + model->mem.flash_base, image_size);
    int hint = opt_out ? -1 : load_serial_hint(model->name);
    uint32_t serial = (uint32_t)hint;
    uint8_t bytes[4] = {0, (uint8_t)(serial >> 16), (uint8_t)(serial >> 8), (uint8_t)serial};
    if (!opt_out && model->mem.eeprom_base >= model->mem.flash_base) {
        size_t off = model->mem.eeprom_base-model->mem.flash_base;
        if (off < image_size) {
            size_t len = model->mem.eeprom_size;
            if (len > image_size-off) len = image_size-off;
            if (rom6_audio_provision(core->ram + model->mem.flash_base, image_size,
                off, len, model->flash_audio_defaults, identity_log, NULL) < 0)
                identity_log(NULL, "[audio-provision] unknown or unsafe audio store; unchanged\n");
            if (rom6_ringing_provision(core->ram + model->mem.flash_base, image_size,
                off, len, model->ringing_profiles_fnv1a, identity_log, NULL) < 0)
                identity_log(NULL, "[audio-provision] unverified ringing profiles; unchanged\n");
        }
    }
    return rom6_identity_prepare_partition(core->ram + model->mem.flash_base, image_size,
        model->mem.flash_base, model->mem.eeprom_base, model->mem.eeprom_size,
        board->msid, board->imei14, model->fw.origimei_slot,
        model->origimei_journal, opt_out, hint < 0 ? NULL : bytes,
        identity_log, NULL, publish_identity, machine);
}
