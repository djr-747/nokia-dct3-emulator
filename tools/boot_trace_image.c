/* Native image loading, receiving board selection and firmware bindings. */
#include "boot_trace_image.h"
#include "boot_trace_report.h"
#include "fiasco.h"
#include "harness/arm_boot_image.h"
#include "harness/dsp_machine_init.h"
#include "models/mcu_id.h"
#include "models/model.h"
#include "rom6_identity_manifest.h"
#include "services/cobba_serial.h"
#include "services/rom6_audio_provision.h"
#include "services/selftest_provision.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define FLASH_BASE     0x00200000u

/* Keep the validated replay checkpoint limited to the 3310 v5.79 image. */
#define REPLAY_3310_V579_BUILD_ID UINT32_C(0xEABB539E)

static uint8_t *slurp(const char *path, long *length)
{
    FILE *f = fopen(path, "rb");
    if (!f) {
        provenance_err("cannot open %s\n", path);
        return NULL;
    }
    long size = -1;
    if (fseek(f, 0, SEEK_END) == 0)
        size = ftell(f);
    uint8_t *data = NULL;
    if (size >= 0 && fseek(f, 0, SEEK_SET) == 0)
        data = malloc((size_t)size);
    if (!data || fread(data, 1, (size_t)size, f) != (size_t)size) {
        provenance_err("read failed\n");
        free(data);
        data = NULL;
    }
    fclose(f);
    if (data)
        *length = size;
    return data;
}

int boot_trace_disassemble_file(const char *path, uint32_t address, int count, int thumb)
{
    long size;
    uint8_t *data = slurp(path, &size);
    if (!data)
        return 1;
    if (size <= 0 || (size_t)size > DCT3_RAM_SIZE - FLASH_BASE) {
        provenance_err("Image does not fit in memory: %s\n", path);
        free(data);
        return 1;
    }
    DCT3Core *core = dct3_core_create();
    if (!core) {
        free(data);
        return 1;
    }
    dct3_write_bytes(core, FLASH_BASE, data, (size_t)size);
    free(data);
    boot_trace_disassemble(core, address, count, thumb);
    dct3_core_destroy(core);
    return 0;
}

// Load a flat image at raw_base or FIASCO records at their own addresses.
// Return the flash span from raw_base for model detection, or zero on failure.
static long fw_load(DCT3Core* c, const char* path, uint32_t raw_base, bool *split_mcu) {
    long sz; uint8_t* b = slurp(path, &sz);
    if (!b) return 0;
    long loaded;
    const bool split = sz > 0 && b[0] == 0x0b;
    if (split_mcu) *split_mcu = split;
    if (split) {
        FiascoSpan span;
        if (!fiasco_load(c->ram, DCT3_RAM_SIZE, FLASH_BASE, b, (size_t)sz, split_mcu != NULL, &span)) {
            provenance_err("Invalid or truncated FIASCO block in %s at byte %zu\n", path, span.offset);
            free(b);
            return 0;
        }
        provenance_out("  FIASCO %s: %zu blocks 0x%06X-0x%06X\n", path, span.blocks, span.lo, span.hi);
        loaded = (span.hi > raw_base) ? (long)(span.hi - raw_base) : sz;
    } else {
        if (raw_base > DCT3_RAM_SIZE || sz <= 0 || (size_t)sz > DCT3_RAM_SIZE - raw_base) {
            provenance_err("Image does not fit in memory: %s\n", path);
            free(b);
            return 0;
        }
        dct3_write_bytes(c, raw_base, b, (size_t)sz);
        provenance_out("  raw    %s: -> 0x%06X (%ld bytes)\n", path, raw_base, sz);
        loaded = sz;
    }
    free(b);
    return loaded;
}

/* Status sink for the pre-boot identity flow: the service formats every line,
 * this edge owns the destination. */
static void rom6_identity_sink(void* ctx, const char* text) {
    (void)ctx;
    fputs(text, stderr);
}

/* Resolve/bake persistent ROM6 identity before machine construction. Install
 * the result as machine runtime identity after machine_init; C54x co-sim also
 * receives the decoded COBBA register values before its first DSP step. */
static void boot_trace_rom6_identity(const BootTraceConfig* cfg, BootTraceRun* run,
                                     long mcu_sz) {
    const char* off = cfg->rom6_identity;
    const char* p5 = cfg->dsp54_cobba_reg5;
    const char* p6 = cfg->dsp54_cobba_reg6;
    Rom6IdentityConfig icfg;
    Rom6IdentityReport rep;
    memset(&icfg, 0, sizeof icfg);
    memset(&rep, 0, sizeof rep);
    icfg.opt_out = off && (*off == '0' || !strcmp(off, "off"));
    icfg.opt_out_value = off;
    icfg.key_lo = (cfg->rom6_key_lo && *cfg->rom6_key_lo)
        ? (uint32_t)strtoul(cfg->rom6_key_lo, NULL, 0) : ROM6_ID_KEY_LO_DEFAULT;
    icfg.key_hi = (cfg->rom6_key_hi && *cfg->rom6_key_hi)
        ? (uint32_t)strtoul(cfg->rom6_key_hi, NULL, 0) : ROM6_ID_KEY_HI_DEFAULT;
    icfg.have_user_regs = (p5 && *p5) || (p6 && *p6);
    icfg.origimei_slot = run->prof->fw.origimei_slot;
    icfg.origimei_journal = run->prof->origimei_journal;
    const IdentitySpec *board = model_boot_identity(run->prof,
        run->c->ram + FLASH_BASE, (size_t)mcu_sz);
    cobba_serial_resolve_msid(board->msid, icfg.dsp_key);
    icfg.emit = rom6_identity_sink;
    icfg.emit_ctx = NULL;
    /* Manifest cache (SEARCH path only): the key is the FNV-1a-64 over the
     * 0x38 identity-block bytes AS FOUND — hashed here, before the flow can
     * bake records over them. A HIT feeds the cached COBBA to the service as
     * a first-try candidate (verify-pass provisions, stale falls through to
     * the full search); a MISS searches, then stores below. The virgin/bake
     * path never consults the cache (it already skips the search); opt-out
     * and undescribed boots do no manifest I/O at all. */
    const char* mdir = (cfg->rom6_manifest && *cfg->rom6_manifest)
        ? cfg->rom6_manifest : ROM6_MANIFEST_DIR_DEFAULT;
    /* Locate only for the manifest's pre-bake content key and the diagnostic
     * security-code report. Identity selection, baking, and bake-only FFS
     * refresh belong to the backend-neutral frontend below. */
    uint32_t block_off = 0;
    int have_block = 0;
    uint32_t ee_file_off = 0;
    size_t ee_len = 0;
    if (run->prof->rom6_identity && model_defaults_to_rom6(run->prof) &&
        run->prof->mem.eeprom_base >= FLASH_BASE) {
        ee_file_off = run->prof->mem.eeprom_base - FLASH_BASE;
        if ((size_t)ee_file_off < (size_t)mcu_sz) {
            ee_len = run->prof->mem.eeprom_size;
            if (ee_len > (size_t)mcu_sz - ee_file_off)
                ee_len = (size_t)mcu_sz - ee_file_off;
            uint32_t rel = 0;
            if (rom6_identity_locate(run->c->ram + FLASH_BASE + ee_file_off,
                                     ee_len, &rel)) {
                block_off = ee_file_off + rel;
                have_block = 1;
            }
        }
    }
    uint8_t* blk_bytes = NULL;
    uint64_t mkey = 0;
    int mhave = 0;
    uint8_t malgo = 0, mcobba[4] = { 0, 0, 0, 0 };
    if (have_block && !icfg.opt_out &&
        (uint64_t)block_off + ROM6_ID_BLOCK_LEN <= (size_t)mcu_sz) {
        blk_bytes = run->c->ram + FLASH_BASE + block_off;
        mkey = rom6_manifest_hash(blk_bytes, ROM6_ID_BLOCK_LEN);
        mhave = rom6_manifest_lookup(mdir, mkey, &malgo, mcobba);
        if (mhave) {
            icfg.have_cached_key = 1;
            icfg.cached_algo = malgo;
            memcpy(icfg.cached_cobba, mcobba, 4);
        }
    }
    if (ee_len && !icfg.opt_out &&
        rom6_audio_provision(run->c->ram + FLASH_BASE, (size_t)mcu_sz,
            ee_file_off, ee_len, run->prof->flash_audio_defaults,
            rom6_identity_sink, NULL) < 0)
        rom6_identity_sink(NULL, "[audio-provision] unknown or unsafe audio store; unchanged\n");
    if (ee_len && !icfg.opt_out &&
        rom6_ringing_provision(run->c->ram + FLASH_BASE, (size_t)mcu_sz,
            ee_file_off, ee_len, run->prof->ringing_profiles_fnv1a,
            rom6_identity_sink, NULL) < 0)
        rom6_identity_sink(NULL, "[audio-provision] unverified ringing profiles; unchanged\n");
    if (ee_len)
        rom6_identity_prepare(run->c->ram + FLASH_BASE, (size_t)mcu_sz,
            ee_file_off, ee_len, board->msid, board->imei14, &icfg, &rep);
    run->rom6_identity = rep;
    run->rom6_identity_resolved = (uint8_t)(
        rep.code == ROM6_ID_CONSISTENT || rep.code == ROM6_ID_BAKED);
    run->rom6_identity_cobba_available = (uint8_t)!icfg.have_user_regs;
    /* The bridge snapshots these registers when initialized, which may happen
     * during machine_init. Publish the recovered key only when no user pin was
     * supplied; explicit partial/full pins stay authoritative for both backends. */
    if (cfg->dsp54_cosim && run->rom6_identity_resolved &&
        !icfg.have_user_regs) {
        uint16_t reg5, reg6;
        char v5[16], v6[16];
        rom6_cobba_regs(rep.cobba, &reg5, &reg6);
        snprintf(v5, sizeof v5, "0x%X", reg5);
        snprintf(v6, sizeof v6, "0x%X", reg6);
        setenv("DSP54_COBBA_REG5", v5, 1);
        setenv("DSP54_COBBA_REG6", v6, 1);
        fprintf(stderr, "[identity] DSP COBBA regs provisioned: REG5=%s REG6=%s "
                "(serial %02X%02X%02X%02X)\n",
                v5, v6, rep.cobba[0], rep.cobba[1], rep.cobba[2], rep.cobba[3]);
    }
    if (have_block && !icfg.opt_out) {
        char code5[6];
        uint8_t enc8[8];
        int cksum_ok = 0;
        static const uint8_t enc_62628[8] =
            { 0xD5,0x40,0x6F,0x0C,0x00,0x00,0x03,0x0D };
        if (rom6_identity_seccode(run->c->ram + FLASH_BASE, (size_t)mcu_sz,
                                  block_off, code5, &cksum_ok)) {
            int have_enc = rom6_identity_seccode_enc(run->c->ram + FLASH_BASE,
                (size_t)mcu_sz, block_off, enc8);
            fprintf(stderr, "[identity] stored security code: %s "
                    "(record checksum %s%s", code5, cksum_ok ? "ok" : "MISMATCH",
                    have_enc ? "; field 0x701 " : ")\n");
            if (have_enc) {
                int i;
                for (i = 0; i < 8; ++i) fprintf(stderr, "%02X", enc8[i]);
                fprintf(stderr, "%s)\n",
                    !memcmp(enc8, enc_62628, 8) ?
                    " DIVERGENT pair: real code 62628" : "");
            }
        } else
            fprintf(stderr, "[identity] stored security code: unreadable "
                    "(virgin slot or foreign layout)\n");
    }
    /* MISS → store: a full-default-range search actually ran (tested>0 rules
     * out the modeled-key fast path and manifest hits) and settled on a key
     * the cache didn't hold. Narrowed ROM6_KEY_LO/HI runs never store, so an
     * A/B range can neither pollute nor evict the full-range entry. */
    if (blk_bytes && rep.code == ROM6_ID_CONSISTENT && rep.tested > 0 &&
        (!cfg->rom6_key_lo || !*cfg->rom6_key_lo) &&
        (!cfg->rom6_key_hi || !*cfg->rom6_key_hi) &&
        !(mhave && malgo == rep.algo && !memcmp(mcobba, rep.cobba, 4)))
        rom6_manifest_store(mdir, mkey, rep.algo, rep.cobba);
}

static int boot_trace_same_type(const ModelProfile *a, const ModelProfile *b)
{
    if (a == b) return 1;
    const Dct3BoardProduct *p = dct3_board_product(a->name);
    const Dct3BoardProduct *q = dct3_board_product(b->name);
    return p && q && !strcmp(p->type, q->type);
}

static int boot_trace_resolve_board(const BootTraceConfig *cfg, BootTraceRun *run,
                                    size_t mcu_size, bool split_mcu)
{
    Dct3BoardRequest request = {
        .id = cfg->board, .chip = cfg->flashchip, .asic = cfg->flashasic,
        .raw = run->fubu, .cable = cfg->flashport != NULL,
        .flash = run->c->ram + FLASH_BASE, .length = mcu_size
    };
    const ModelProfile *fw = split_mcu ? model_detect_mcu(request.flash, (uint32_t)mcu_size)
                                       : model_detect(request.flash, (uint32_t)mcu_size);
    run->prof = cfg->model ? model_by_name(cfg->model)
              : cfg->board ? dct3_board_model(cfg->board) : fw;
    if (!run->prof) {
        provenance_err("[board] %s\n", cfg->model || cfg->board ? "unknown MODEL or BOARD" :
                       "no supported MCU identification. Select MODEL or BOARD for an unlabelled image.");
        return 0;
    }
    if (fw && !request.raw && !request.cable && !boot_trace_same_type(fw, run->prof)) {
        provenance_err("[board] %s firmware conflicts with receiving model %s\n",
                       fw->name, run->prof->name);
        return 0;
    }
    const char *error = dsp54_resolve_board_from_env(run->prof, request, &run->board,
                                                     &run->board_image);
    if (error) {
        provenance_err("[board] %s rejected before boot: %s\n",
                       run->board_image.has_program_override ? "DSP54_IMAGE" : run->prof->name,
                       error);
        return 0;
    }
    run->board_modeled = !cfg->dsp54_cosim && cfg->hle_cold_boot &&
        !strcmp(cfg->hle_cold_boot, "1") && dsp54_image_request_profile_only(&run->board_image);
    Dsp54ImageSelection selection = machine_select_dsp_image(&run->board,
        run->board_modeled ? NULL : &run->board_image);
    Dsp54ImageResolveError check = machine_check_dsp_image(&run->board, &selection,
        DCT3_HAS_C54X && cfg->dsp54_cosim != NULL);
    if (check) {
        provenance_err("[dspb] DSP54_IMAGE rejected before boot: %s\n",
                       dsp54_image_resolve_error_name(check));
        return 0;
    }
    const Dct3BoardBinding *b = &run->board.board;
    provenance_out("[board] id=%s type=%s busc=%08X asic=%02X mask=rom%u (%s)\n",
                   b->id, b->product->type, b->product->busc, b->fitted_dsp.asic_version,
                   (unsigned)b->fitted_dsp.protocol + 2, b->reason);
    const FlashGeometry nor = machine_flash_geometry(&run->board);
    provenance_out("[nor] id=%04X%04X revision=%s capacity=%u a21=%s\n",
                   nor.id_manufacturer, nor.id_device, dct3_flash_revision_name(nor.revision),
                   nor.size, nor.direct_a21 ? "direct" :
                   dct3_board_a21(b) == BOARD_A21_INVERTED ? "inverted" : "linear");
    if (b->mad || b->assembly) {
        const Dct3Assembly *a = b->assembly;
        const Dct3MadPart *mad = b->mad;
        provenance_out("[mad] family=%s order=%s version=%s code=%s mask=%s source=%s board=%s issue=%s\n",
                       mad ? mad->family : a->processor, mad ? mad->order : "unknown",
                       a && *a->version ? a->version : "unknown",
                       a && *a->component ? a->component : "unknown",
                       mad && mad->inferred ? "inferred" : "documented",
                       mad ? mad->source : a->evidence, a && *a->board ? a->board : "unknown",
                       a && *a->issue ? a->issue : "unknown");
    }
    return 1;
}

/* A download can change the MCU routines without changing the receiving
 * keypad, RF path, display, DSP mask or the fitted memory devices. */
void boot_trace_resolve_firmware(BootTraceRun *run)
{
    const ModelProfile *fw = model_detect(run->c->ram + FLASH_BASE, run->board.mem.flash_size);
    if (!fw || boot_trace_same_type(fw, run->prof))
        fw = run->prof;
    else
        provenance_out("[board] firmware=%s receiving=%s\n", fw->name, run->board.board.id);
    model_resolve(fw, run->c->ram, DCT3_RAM_MASK, &run->h.mach.mad2.fw);
    boot_registration_bind_serving(fw->name, run->h.mach.mad2.fw.mmi_serving_state,
                              run->h.mach.mad2.fw.mmi_serving_value);
}

int boot_trace_load_image(BootTraceRun *run, const BootTraceConfig *cfg, long *image_size)
{
    run->c = dct3_core_create();
    if (!run->c) { return 1; }
    bool supplied_boot = dct3_load_arm_boot_rom(run->c, DCT3_ARM_BOOT_PATH);
    provenance_out("[arm-boot] %s\n", supplied_boot ? DCT3_ARM_BOOT_PATH : "built-in MAD reset program");
    /* A GUI or cable session can stay open indefinitely with stdout piped. */
    fflush(stdout);
    // Firmware images (FIASCO-unwrapped or raw). MCU (raw .fls or FIASCO .390),
    // then an optional separate PPM language pack, then an optional EEPROM/PMM.
    // The blank EEPROM partition in a raw .fls fails the NVRAM self-test, so a
    // virgin EEPROM is usually needed:  EEPROM=<.pmm>  PPM=<.39x>
    bool split_mcu = false;
    long mcu_sz = 0;
    run->fubu = cfg->fubu && !strcmp(cfg->fubu, "1");
    if (cfg->fubu && !run->fubu) {
        provenance_err("[fubu] use FUBU=1 for a full raw image\n");
        return 2;
    }
    if (run->fubu) {
        uint8_t *image = slurp(run->path, &mcu_sz);
        if (!image || mcu_sz < 1 || mcu_sz > DCT3_RAM_SIZE - FLASH_BASE ||
            (cfg->ppm && *cfg->ppm) || (cfg->eeprom && *cfg->eeprom) || cfg->snapshot_in) {
            free(image);
            provenance_err("[fubu] expected one flat image without overlays or snapshots\n");
            return 2;
        }
        dct3_write_bytes(run->c, FLASH_BASE, image, (size_t)mcu_sz);
        free(image);
    } else mcu_sz = fw_load(run->c, run->path, FLASH_BASE, &split_mcu);
    if (!mcu_sz) { return 2; }

    if (!boot_trace_resolve_board(cfg, run, (size_t)mcu_sz, split_mcu)) {
        return 2;
    }
    if (split_mcu && mcu_sz < run->prof->mem.flash_size)
        memset(run->c->ram + FLASH_BASE + mcu_sz, 0xff, run->prof->mem.flash_size - mcu_sz);
    provenance_out("  model  : %s — %s\n", run->prof->name, run->prof->description);
    // Origin rom= is the DSP ROM generation, owned by machine_init
    // (dsp_rom_tag) — never the MCU flash header: retired 2026-10-13.

    // An explicitly empty overlay path (EEPROM=/PPM=) means "no sidecar" —
    // honour it silently instead of slurping "" and scaring the log.
    if (cfg->ppm && cfg->ppm[0] && !fw_load(run->c, cfg->ppm, 0x340000, NULL)) {
        return 2;
    }
    const long eeprom_span = cfg->eeprom && cfg->eeprom[0]
        ? fw_load(run->c, cfg->eeprom, run->prof->mem.eeprom_base, NULL) : 0;
    if (cfg->eeprom && cfg->eeprom[0] && !eeprom_span) { return 2; }
    // Repair the MCU flash-region checksum so a file-patched image (e.g. NokiX
    // kill_faid_check, or any FAID/feature poke) passes the boot integrity check
    // instead of warm-rebooting (reset reason 4). No-op on an unpatched image, so
    // stock boots stay byte-identical. FLASHCKSUM_RAW=1 opts out (A/B the fault).
    if (!run->fubu && !cfg->flashcksum_raw && dct3_fix_mcu_checksum(run->c))
        provenance_out("  cksum  : MCU flash-region checksum repaired (patched image @0x200022)\n");
    // Resolve the persistent identity after image overlays but before machine
    // construction. C54x register publication happens before machine_init because
    // that bridge latches its COBBA identity registers at initialization; the typed
    // machine identity is still installed after machine_init for HLE and snapshots.
    if (!run->fubu && run->prof->rom6_identity && model_defaults_to_rom6(run->prof) &&
        run->prof->mem.eeprom_base >= FLASH_BASE) {
        long flash_span = mcu_sz;
        if (eeprom_span > 0 && run->prof->mem.eeprom_size) {
            const long partition = run->prof->mem.eeprom_size;
            const long end = run->prof->mem.eeprom_base - FLASH_BASE +
                (eeprom_span < partition ? eeprom_span : partition);
            if (end > flash_span)
                flash_span = end;
        }
        boot_trace_rom6_identity(cfg, run, flash_span);
    }
    // Self-test chunk reseal (pinned descriptors, e.g. 3610 TEXT): the
    // firmware's chunk walker warm-resets on a stale stored sum (donor PPM,
    // factory rewrite). Model-gated (all-zero list skips); runs on the
    // loaded image before machine construction, headless and GUI alike.
    {
        int di;
        for (di = 0; !run->fubu && di < 4; ++di) {
            uint32_t desc = run->prof->fw.chunk_descs[di];
            if (!desc) continue;
            {
                int sc = selftest_chunk_reseal(run->c->ram + FLASH_BASE,
                                               (size_t)mcu_sz, FLASH_BASE,
                                               desc);
                if (sc == 1)
                    provenance_out("[selftest] chunk 0x%06X stored resealed to image sum\n",
                                   desc);
                else if (sc == 2)
                    provenance_out("[selftest] chunk 0x%06X stored coherent, untouched\n",
                                   desc);
            }
        }
    }
    *image_size = mcu_sz;
    return 0;
}

void boot_trace_finish_image(BootTraceRun *run, long mcu_sz)
{
#ifndef DCT3_RELEASE
    // A raw backup skips provisioning. Keep the physical serial bank of
    // its original virtual board when the entire saved partition matches.
    if (run->fubu && run->prof->factory_board) {
        const IdentitySpec *board = model_boot_identity(run->prof,
            run->c->ram + FLASH_BASE, (size_t)mcu_sz);
        if (board == run->prof->factory_board) {
            run->board.identity = *board;
            run->board.identity.use_board_cobba = 1;
        }
    }
#else
    (void)mcu_sz;
#endif
    provenance_out("\n");

    run->h = (BootTraceHarness) {0};
    run->replay_build_supported = run->prof == model_by_name("3310") &&
        dct3_mcu_build_id(run->c->ram + FLASH_BASE, run->board.mem.flash_size) ==
            REPLAY_3310_V579_BUILD_ID;
}
