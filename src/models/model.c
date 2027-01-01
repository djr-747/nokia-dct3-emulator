// DCT3 model registry + firmware-address signature resolver. See model.h.

#include "models/model.h"
#include "models/mcu_id.h"

#include <string.h>
#include <stdio.h>
#include <stdlib.h>

// Profiles (one translation unit each, under src/models/<model>/).
extern const ModelProfile model_3310;
#ifdef DCT3_NME3
extern const ModelProfile model_6090;
#endif
extern const ModelProfile model_3315;   // NHM-5 3310 variant (programmed EEPROM)
// The offline SDL build exposes only the 3310. Board support and DSP
// backend selection are separate from registration.
#ifndef DCT3_MODEL_3310_ONLY
extern const ModelProfile model_3390;   // NPB-1 (single-band PCS1900)
extern const ModelProfile model_3395;   // NPB-1BB (single-band PCS1900)
extern const ModelProfile model_8850;
extern const ModelProfile model_7110;
extern const ModelProfile model_3410;
extern const ModelProfile model_5210;
extern const ModelProfile model_3330;
extern const ModelProfile model_3350;
extern const ModelProfile model_5510;
extern const ModelProfile model_8250;   // NSM-3D — register BEFORE 8210 (prefix)
extern const ModelProfile model_8210;   // NSM-3
extern const ModelProfile model_8855;   // NSM-4
extern const ModelProfile model_8290;   // NSB-7 (US-band 8210)
extern const ModelProfile model_8890;   // NSB-6 (US-band 8850)
extern const ModelProfile model_5110;   // NSE-1 (serial-bus V1-DCT3 spike — external EEPROM)
extern const ModelProfile model_5110i;  // NSE-2 (2 MB 5110 refresh)
extern const ModelProfile model_5130;   // NSK-1 (serial-bus 5110 sibling)
extern const ModelProfile model_5190;   // NSB-1 (US-band 5110 sibling)
extern const ModelProfile model_6110;   // NSE-3 (serial-bus, external 24C64 EEPROM)
extern const ModelProfile model_6130;   // NSK-3 (serial-bus 6110 sibling)
extern const ModelProfile model_6150;   // NSM-1 (serial-bus 6110 sibling, 2 MB, 24C128)
extern const ModelProfile model_6190;   // NSB-3 (US-band 6110 sibling)
extern const ModelProfile model_8810;   // NSE-6 (serial-bus 6110 sibling, 2 MB slider, 24C256)
extern const ModelProfile model_6210;   // NPE-3 (4 MB, in-flash EEPROM, 96x65)
extern const ModelProfile model_6250;   // NHM-3 (4 MB, in-flash EEPROM, 96x65 — 6210 sibling)
extern const ModelProfile model_2100;   // NAM-2 (2 MB, 5210 personality + 3410 LCD)
extern const ModelProfile model_3210;   // NSE-8 (2 MB, serial-bus, external 24C128 EEPROM; ROM-4 DSP)
extern const ModelProfile model_3610;   // NAM-1 (3.5 MB; 2100-based scaffold, FwAddrs unresolved)
#endif

// DCT3_MODEL_3410_ONLY (Android JNI front-end): mirrors DCT3_MODEL_3310_ONLY above —
// compile the registry down to just the 3410, so the Android build (armeabi-v7a, see
// app/src/main/cpp/) links neither the other 25 profiles nor (transitively) the 635 KB
// C54x co-sim: the 3410 uses the HLE DSP (.dsp = &mad2_dsp_default), so this needs no
// c54x at all, same reasoning as the 3310-only path. model_default() becomes the 3410.
#if defined(DCT3_MODEL_3310_ONLY) && defined(DCT3_MODEL_3410_ONLY)
#error "DCT3_MODEL_3310_ONLY and DCT3_MODEL_3410_ONLY are mutually exclusive"
#endif
#ifdef DCT3_MODEL_3410_ONLY
static const ModelProfile* const REGISTRY[] = {
    &model_3410,   // index 0 = default (single-model Android build)
};
#else
static const ModelProfile* const REGISTRY[] = {
    &model_3310,   // index 0 = default
#ifndef DCT3_MODEL_3310_ONLY
    &model_3315,   // NHM-5 3310 variant — after 3310 (shared image detects as 3310)
    &model_8850,
    &model_7110,
    &model_3410,   // 4 MB scaffold — geometry/map only; FwAddrs unresolved (no boot yet)
    &model_5210,   // 4 MB scaffold — NSM-5 v5.40, bring-up in progress
    &model_3330,   // 4 MB scaffold — NHM-6, 3310 HW (84x48, Family B)
    &model_3390,   // 2 MB NPB-1, 84x48 Family B
    &model_3395,   // 4 MB NPB-1BB, 84x48 Family B
    &model_3350,   // 4 MB scaffold — NHM-9, 3410 HW (96x65, Family C)
    &model_5510,   // 4 MB scaffold — NPM-5, 3310-based (LCD/keypad TBD)
    // NSM Family-A scaffolds (shared keypad + BLB-2 battery; DSP scratch unresolved).
    &model_8250,   // 2 MB — NSM-3D
    &model_8210,   // 2 MB — NSM-3
    &model_8855,   // 4 MB — NSM-4 (slide)
    &model_8290,   // 2 MB — NSB-7 (US-band 8210)
    &model_8890,   // 2 MB — NSB-6 (US-band 8850, slide)
    // Serial-family variants have distinct MCU types, including NSE-2.
    &model_5110i,  // 2 MB — NSE-2 (5110 refresh)
    &model_5130,   // 1 MB — NSK-1 (5110 sibling; ROM-4 HLE DSP)
    &model_5190,   // 1 MB — NSB-1 (US-band 5110 sibling; ROM-4 HLE DSP)
    &model_6130,   // 1 MB — NSK-3 (6110 sibling; ROM-4 HLE DSP)
    &model_6150,   // 2 MB — NSM-1 (6110 sibling, external 24C128 EEPROM)
    &model_6190,   // 1 MB — NSB-3 (US-band 6110 sibling)
    &model_8810,   // 2 MB — NSE-6 (6110-family slider, external 24C256 EEPROM)
    &model_5110,   // 1 MB — NSE-1 (serial-bus V1-DCT3 spike; external EEPROM / serial bus)
    &model_6110,   // 1 MB — NSE-3 (serial-bus, external 24C64 EEPROM; ROM-4 HLE DSP)
    &model_6210,   // 4 MB — NPE-3 (in-flash EEPROM, 96x65; 5210/7110-class)
    &model_6250,   // 4 MB — NHM-3 (6210 sibling, in-flash EEPROM, 96x65)
    &model_2100,   // 2 MB — NAM-2 (5210 personality + 3410 LCD; scaffold)
    &model_3210,   // 2 MB — NSE-8 (serial-bus, external 24C128 EEPROM; ROM-4 DSP)
    &model_3610,   // 3.5 MB — NAM-1 (2100-based scaffold)
#ifdef DCT3_NME3
    &model_6090,   // 2 MB — NME-3 (GM8B, external 24C64 and RTE-2HJ handset)
#endif
#endif
};
#endif // DCT3_MODEL_3410_ONLY
#define N_MODELS ((int)(sizeof(REGISTRY) / sizeof(REGISTRY[0])))

const ModelProfile* model_default(void) { return REGISTRY[0]; }
int                 model_count(void)   { return N_MODELS; }
const ModelProfile* model_at(int i)     { return (i >= 0 && i < N_MODELS) ? REGISTRY[i] : NULL; }

const ModelProfile* model_by_name(const char* name) {
    if (!name) return NULL;
    for (int i = 0; i < N_MODELS; i++)
        if (REGISTRY[i]->name && strcmp(REGISTRY[i]->name, name) == 0) return REGISTRY[i];
    return NULL;
}

// A settings capture can come from an earlier virtual board. Select that
// board only for its complete partition. The normal pre-boot checks still
// validate the image, and virgin or unrelated images use the model defaults.
const IdentitySpec *model_boot_identity(const ModelProfile *model,
                                        const uint8_t *flash, size_t size) {
    if (!model) return NULL;
    const MemMap *mem = &model->mem;
    if (!model->factory_board || !flash || !mem->eeprom_size ||
        mem->eeprom_base < mem->flash_base)
        return &model->identity;
    size_t off = mem->eeprom_base - mem->flash_base;
    if (off > size || mem->eeprom_size > size - off)
        return &model->identity;
    uint64_t hash = UINT64_C(14695981039346656037);
    for (size_t i = 0; i < mem->eeprom_size; ++i)
        hash = (hash ^ flash[off + i]) * UINT64_C(1099511628211);
    return hash == model->factory_eeprom_fnv1a ? model->factory_board : &model->identity;
}

// The MCU tag determines the exact product type. Image size disambiguates
// shared types such as cooked NHM-5 images. Firmware can still be loaded on
// explicitly selected hardware when its MCU directory is absent.
static const ModelProfile *detect_image(const uint8_t *flash, uint32_t len, int split) {
    Dct3McuId mcu;
    if (!dct3_mcu_id(flash, len, &mcu)) return NULL;
    for (int i = 0; i < N_MODELS; i++) {
        const FwIdent* id = &REGISTRY[i]->ident;
        if (split ? len > REGISTRY[i]->mem.flash_size :
                    (id->flash_size && id->flash_size != len)) continue;
        if ((id->match && !strcmp(id->match, mcu.type)) ||
            (id->match2 && !strcmp(id->match2, mcu.type)))
            return REGISTRY[i];
    }
    return NULL;
}

const ModelProfile *model_detect(const uint8_t *flash, uint32_t len) {
    return detect_image(flash, len, 0);
}

const ModelProfile *model_detect_mcu(const uint8_t *flash, uint32_t len) {
    return detect_image(flash, len, 1);
}

// --- Signature resolution -----------------------------------------------------

// Masked byte-signature search over the loaded flash (NokiX smart-match: a function
// body with operands/addresses wildcarded). Halfword-aligned. Returns the device
// address of the first match in [lo,hi), or 0 if none. (Generalized from main.c.)
static uint32_t sig_find(const uint8_t* ram, uint32_t mask, const uint8_t* pat,
                         const uint8_t* msk, int n, uint32_t lo, uint32_t hi) {
    for (uint32_t a = lo & ~1u; a + (uint32_t)n <= hi; a += 2) {
        int ok = 1;
        for (int i = 0; i < n; i++)
            if ((ram[(a + i) & mask] & msk[i]) != (pat[i] & msk[i])) { ok = 0; break; }
        if (ok) return a;
    }
    return 0;
}

// Decode a Thumb LDR-literal (LDR rd,[PC,#imm8*4]) at `at` and return the 32-bit pool
// constant (read big-endian, matching the BE core). Recovers the RAM base address a
// signature-located function operates on. (Generalized from main.c.)
static uint32_t sig_ldr_literal(const uint8_t* ram, uint32_t mask, uint32_t at) {
    uint32_t hw   = ((uint32_t)ram[at & mask] << 8) | ram[(at + 1) & mask];
    uint32_t pool = ((at + 4) & ~3u) + (hw & 0xFF) * 4;   // Align(PC,4) + imm8*4
    return ((uint32_t)ram[pool & mask] << 24) | ((uint32_t)ram[(pool + 1) & mask] << 16)
         | ((uint32_t)ram[(pool + 2) & mask] << 8) | ram[(pool + 3) & mask];
}

void model_resolve(const ModelProfile* prof, const uint8_t* ram, uint32_t ram_mask, FwAddrs* out) {
    if (!prof || !out) return;
    *out = prof->fw;                 // start from the constant fallbacks
    if (!ram) return;
    // First-hit-wins per field: a field may have several signatures (build-prologue
    // variants — e.g. reboot_fn with/without the early `bl notify`). Earlier table
    // entries win, so a later variant only fills a field an earlier sig missed.
    size_t done[64]; int ndone = 0;
    // Walk the shared base table then the optional per-model sigs2/sigs3,
    // sharing first-hit-wins.
    const SigResolve* tables[3] = { prof->sigs,   prof->sigs2,   prof->sigs3 };
    int               counts[3] = { prof->n_sigs, prof->n_sigs2, prof->n_sigs3 };
    for (int t = 0; t < 3; t++) {
      const SigResolve* tbl = tables[t]; int ntbl = counts[t];
      if (!tbl) continue;
      for (int i = 0; i < ntbl; i++) {
        const SigResolve* sr = &tbl[i];
        const Sig* s = &sr->sig;
        if (s->kind == SIG_NONE || !s->pat || !s->mask || !s->len) continue;
        int already = 0;
        for (int k = 0; k < ndone; k++) if (done[k] == sr->field_off) { already = 1; break; }
        if (already) continue;
        uint32_t lo = s->lo ? s->lo : prof->mem.flash_base;
        uint32_t hi = s->hi ? s->hi : (prof->mem.flash_base + prof->mem.flash_size);

        uint32_t val;
        if (s->kind == SIG_CODE) {
            uint32_t m = sig_find(ram, ram_mask, s->pat, s->mask, s->len, lo, hi);
            if (!m) continue;
            val = m;
        } else if (s->kind == SIG_CODE_VLIT) {
            // Ambiguous leaf pattern: accept the match whose loaded literal equals an
            // already-resolved field (verify_off). Loop sig_find past non-verifying hits.
            uint32_t want = *(uint32_t*)((char*)out + s->verify_off);
            uint32_t m = 0, cur = lo;
            while ((m = sig_find(ram, ram_mask, s->pat, s->mask, s->len, cur, hi)) != 0) {
                if (sig_ldr_literal(ram, ram_mask, m + s->lit_off) == want) break;
                cur = m + 2;
            }
            if (!m) continue;
            val = m;
        } else { // SIG_LITERAL
            uint32_t m = sig_find(ram, ram_mask, s->pat, s->mask, s->len, lo, hi);
            if (!m) continue;
            uint32_t lit = sig_ldr_literal(ram, ram_mask, m + s->lit_off);
            // Only accept a literal that lands in the RAM scratch window [io_hi, flash_base).
            if (lit < prof->mem.io_hi || lit >= prof->mem.flash_base) continue;
            val = (uint32_t)((int32_t)lit + s->addend);
        }
        *(uint32_t*)((char*)out + sr->field_off) = val;
        if (ndone < (int)(sizeof(done)/sizeof(done[0]))) done[ndone++] = sr->field_off;
      }
    }
    // SIGDUMP: always print which signatures resolved per build (MISS flags the unresolved)
    // so a new firmware image immediately shows what still needs locating. Both tables.
    fprintf(stderr, "[sigdump] %s:", prof->name ? prof->name : "?");
    for (int t = 0; t < 3; t++) {
      const SigResolve* tbl = tables[t]; int ntbl = counts[t];
      if (!tbl) continue;
      for (int i = 0; i < ntbl; i++) {
        const SigResolve* sr = &tbl[i];
        int dup = 0;   // a field with variant sigs appears once (across both tables)
        for (int tj = 0; tj <= t; tj++) {
            const SigResolve* tbj = tables[tj]; if (!tbj) continue;
            int hi2 = (tj == t) ? i : counts[tj];
            for (int j = 0; j < hi2; j++) if (tbj[j].field_off == sr->field_off) { dup = 1; break; }
            if (dup) break;
        }
        if (dup) continue;
        uint32_t v = *(uint32_t*)((char*)out + sr->field_off);
        if (v) fprintf(stderr, " %s=0x%06X", sr->name, v);
        else   fprintf(stderr, " %s=MISS", sr->name);
      }
    }
    fprintf(stderr, "\n");
}

// The model's matrix line for a logical key, or NULL if absent. The single shared
// KK_*->KeyLine lookup (EmuHost emu_keyline). Harness input TIMING differs, but the
// lookup is one place. No aliasing — a missing key is missing.
const KeyLine* emu_keyline(const ModelProfile* prof, int id) {
    if (!prof || !prof->keypad.lines || id <= KK_NONE || id >= KK_COUNT) return NULL;
    for (int i = 0; i < prof->keypad.n_lines; i++)
        if (prof->keypad.lines[i].id == id) return &prof->keypad.lines[i];
    return NULL;
}

// Capability query: boolean form of emu_keyline (does this model map the key?).
int model_key_present(const ModelProfile* prof, int id) {
    return emu_keyline(prof, id) != NULL;
}

int model_roller_direction(const ModelProfile *prof, int id)
{
    if (!prof || prof->keypad.family != KP_FAMILY_7110)
        return 0;
    if (id == KK_UP || id == KK_WHEEL_UP)
        return 1;
    if (id == KK_DOWN || id == KK_WHEEL_DOWN)
        return -1;
    return 0;
}
