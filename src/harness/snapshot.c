#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>

#include "core/dct3_core.h"
#include "machine/machine.h"   // machine_active_dsp (10A-13)
#include "hw/mad2/mad2.h"
#include "mad2/cobba.h"
#include "harness/snapshot.h"
#include "dsp/c54x/dsp54_bridge_internal.h"  // dsp54_core_snap_stage_dir
#include "sim_swsim.h"

// ---- Whole-machine snapshot (SNAPSHOT_OUT / SNAPSHOT_IN) -------------------
// Resumable machine image for fast iteration from a registered-idle anchor:
// ARM register file + full 16 MB RAM (flash mutations included) + Mad2
// component POD (pointers excluded, rebound at load) + the cobba RF/BTS
// statics + the D54SNAP DSP envelope (bridge context + C54x core).
// Single-schema contract: every section is framed as {tag, ver, len,
// payload} and the loader refuses any version or size mismatch. There is no
// backward compatibility: images written by any other schema are rejected.
//
// NOT carried across: env-derived harness knobs (POKE and KEYSEQ are
// re-parsed fresh and must be re-supplied explicitly on the resume run), the
// diagnostic rings (MEMLOG/CALLLOG), and log files. The firmware/eeprom flags
// must match the save run — the RAM FNV-1a pin in the header catches drift.
//
// Section types (MachSnapArm) and the version constant live in snapshot.h;
// the helpers below give each section explicit pack / rebind operations.
static const char MACHSNAP_MAGIC[8] = { 'D','C','T','3','M','A','C','H' };

// Image header: magic[8] version u32 nsec u32 flags u32 mcu_steps u64
// ram_fnv u64 (36 bytes, explicit little-field order).
#define MACHSNAP_NSEC 7u

uint64_t mach_fnv1a(const uint8_t* p, size_t n) {
    uint64_t h = 1469598103934665603ull;
    for (size_t i = 0; i < n; i++) { h ^= p[i]; h *= 1099511628211ull; }
    return h;
}

void mach_arm_pack(MachSnapArm* a, const struct ARMCore* cpu) {
    memset(a, 0, sizeof *a);
    for (int i = 0; i < 16; i++) a->gprs[i] = (uint32_t)cpu->gprs[i];
    a->cpsr = cpu->cpsr.packed;
    a->spsr = cpu->spsr.packed;
    memcpy(a->bankedRegisters, cpu->bankedRegisters, sizeof a->bankedRegisters);
    memcpy(a->bankedSPSRs, cpu->bankedSPSRs, sizeof a->bankedSPSRs);
    a->cycles = cpu->cycles; a->nextEvent = cpu->nextEvent;
    a->halted = cpu->halted;
    a->shifterOperand = cpu->shifterOperand; a->shifterCarryOut = cpu->shifterCarryOut;
    memcpy(a->prefetch, cpu->prefetch, sizeof a->prefetch);
    a->executionMode = (int32_t)cpu->executionMode;
    a->privilegeMode = (int32_t)cpu->privilegeMode;
}

void mach_arm_unpack(struct ARMCore* cpu, const MachSnapArm* a) {
    for (int i = 0; i < 16; i++) cpu->gprs[i] = a->gprs[i];
    cpu->cpsr.packed = a->cpsr;
    cpu->spsr.packed = a->spsr;
    memcpy(cpu->bankedRegisters, a->bankedRegisters, sizeof a->bankedRegisters);
    memcpy(cpu->bankedSPSRs, a->bankedSPSRs, sizeof a->bankedSPSRs);
    cpu->cycles = a->cycles; cpu->nextEvent = a->nextEvent;
    cpu->halted = a->halted;
    cpu->shifterOperand = a->shifterOperand; cpu->shifterCarryOut = a->shifterCarryOut;
    memcpy(cpu->prefetch, a->prefetch, sizeof a->prefetch);
    cpu->executionMode = (enum ExecutionMode)a->executionMode;
    cpu->privilegeMode = (enum PrivilegeMode)a->privilegeMode;
}

void mach_mad2_pod(const Mad2* m, Mad2* pod) {
    *pod = *m;
    pod->model = NULL; pod->dsp_override = NULL;
    pod->dsp_backend = NULL; pod->mem = NULL;
    pod->pcm_sink = NULL;
    pod->pcm_source = NULL;
    memset(pod->pcm_source_latch, 0, sizeof pod->pcm_source_latch);
    pod->pcm_source_valid_mask = 0u;
}

void mach_mad2_rebind(Mad2* m, const Mad2* pod, const Mad2* live) {
    memcpy(m, pod, sizeof *m);
    m->model = live->model; m->dsp_override = live->dsp_override;
    m->mem = live->mem; m->dsp_backend = live->dsp_backend;
    // The current machine owns these policies, including after an older snapshot.
    m->dsp_hle_quiet = live->dsp_hle_quiet;
    m->intctrl_gate = live->intctrl_gate;
    m->pcm_sink = live->pcm_sink;
    m->pcm_source = live->pcm_source;
    memset(m->pcm_source_latch, 0, sizeof m->pcm_source_latch);
    m->pcm_source_valid_mask = 0u;
}

// Whole-machine pod/rebind (slice 3.3): m and pod must be distinct objects.
// The one-tick supplied-snapshot handoff never enters the image (a resumed
// process starts its own host harness); clearing also keeps images
// byte-deterministic across identical machines.
void mach_machine_pod(const Dct3Machine* m, Dct3Machine* pod) {
    mach_mad2_pod(&m->mad2, &pod->mad2);
    pod->diag = m->diag;
    pod->dsp_image = m->dsp_image;
    pod->runtime_identity = m->runtime_identity;
    pod->dsp_selected = NULL;
    pod->native_d2m = m->native_d2m;
    pod->native_d2m.supplied_owner = NULL;
    pod->native_d2m.supplied_valid = 0;
    memset(&pod->native_d2m.supplied_snapshot, 0,
           sizeof pod->native_d2m.supplied_snapshot);
    pod->mdi_gsm = m->mdi_gsm;
    pod->domain_rt = NULL;   /* T3: threaded runtime is never serialized */
}

void mach_machine_rebind(Dct3Machine* m, const Dct3Machine* pod,
                         const Dct3Machine* live) {
    mach_mad2_rebind(&m->mad2, &pod->mad2, &live->mad2);
    m->diag = pod->diag;
    m->dsp_image = live->dsp_image;
    m->runtime_identity = pod->runtime_identity;
    m->dsp_svc_valid = 0;
    m->dsp_selected = live->dsp_selected;
    m->native_d2m = pod->native_d2m;
    m->native_d2m.supplied_owner = NULL;
    m->native_d2m.supplied_valid = 0;
    memset(&m->native_d2m.supplied_snapshot, 0,
           sizeof m->native_d2m.supplied_snapshot);
    m->mdi_gsm = pod->mdi_gsm;
}

static int snapshot_image_selection_equal(const Dsp54ImageSelection* a,
                                          const Dsp54ImageSelection* b) {
    /* Paths and override flags describe how bytes were found, not which
     * silicon contract they implement. Snapshot compatibility is content-
     * and geometry-bound so an identical image at another path is equivalent. */
    return a && b && a->id == b->id && a->error == b->error &&
           a->load_error == b->load_error && a->protocol == b->protocol &&
           a->load_drom == b->load_drom &&
           a->has_program_identity == b->has_program_identity &&
           a->has_drom_identity == b->has_drom_identity &&
           a->drom_address_base == b->drom_address_base &&
           a->drom_address_words == b->drom_address_words &&
           memcmp(a->program_sha1, b->program_sha1,
                  sizeof a->program_sha1) == 0 &&
           memcmp(a->drom_sha1, b->drom_sha1, sizeof a->drom_sha1) == 0;
}

static int snap_w32(FILE* f, uint32_t v) {
    uint8_t b[4];
    b[0] = (uint8_t)v; b[1] = (uint8_t)(v >> 8);
    b[2] = (uint8_t)(v >> 16); b[3] = (uint8_t)(v >> 24);
    return fwrite(b, 1, 4, f) == 4 ? 0 : -1;
}

static int snap_w64(FILE* f, uint64_t v) {
    uint8_t b[8];
    for (int i = 0; i < 8; i++) b[i] = (uint8_t)(v >> (8 * i));
    return fwrite(b, 1, 8, f) == 8 ? 0 : -1;
}

static int snap_r32(FILE* f, uint32_t* out) {
    uint8_t b[4];
    if (fread(b, 1, 4, f) != 4) return -1;
    *out = (uint32_t)b[0] | ((uint32_t)b[1] << 8) |
           ((uint32_t)b[2] << 16) | ((uint32_t)b[3] << 24);
    return 0;
}

static int snap_r64(FILE* f, uint64_t* out) {
    uint8_t b[8];
    uint64_t v = 0u;
    if (fread(b, 1, 8, f) != 8) return -1;
    for (int i = 0; i < 8; i++) v |= (uint64_t)b[i] << (8 * i);
    *out = v;
    return 0;
}

static int snap_wsection(FILE* f, const char* tag, uint32_t ver,
                         const void* p, uint32_t len) {
    char tbuf[8];
    memset(tbuf, 0, sizeof tbuf);
    strncpy(tbuf, tag, sizeof tbuf - 1);
    if (fwrite(tbuf, 1, 8, f) != 8) return -1;
    if (snap_w32(f, ver) != 0 || snap_w32(f, len) != 0) return -1;
    if (len && (!p || fwrite(p, 1, len, f) != len)) return -1;
    return 0;
}

/* The file-based C54x core codec stages its blob through a temp file. Keep
 * that staging next to the machine image instead of /tmp: tmpfs quota
 * pressure used to flake saves/loads with no firmware cause. */
static void dsp_stage_near_image(const char* path)
{
    char dir[4096];
    const char* slash = path ? strrchr(path, '/') : NULL;
    size_t n = slash ? (size_t)(slash - path) : 0;
    if (n >= sizeof dir) n = sizeof dir - 1;
    if (n) memcpy(dir, path, n);
    dir[n] = 0;
    dsp54_core_snap_stage_dir(n ? dir : ".");
}

int machsnap_write(const char* path, DCT3Core* c, Dct3Machine* mach, long steps) {
    Mad2* m = &mach->mad2;
    mad2_dsp_c54x_ensure_init(m);
    const struct DspOps* sd = machine_active_dsp(mach);
    if (!sd || !sd->snapshot_save || !m->dsp_backend) {
        fprintf(stderr, "[mach] no snapshot-capable DSP backend\n");
        return -1;
    }
    dsp_stage_near_image(path);
    uint32_t dsp_size = (uint32_t)sd->snapshot_size(machine_dsp_ctx(m, sd));
    if (!dsp_size) { fprintf(stderr, "[mach] dsp envelope unavailable\n"); return -1; }
    uint8_t* dsp = malloc(dsp_size);
    Dct3Machine pod; mach_machine_pod(mach, &pod);
    MachSnapArm arm; mach_arm_pack(&arm, &c->cpu);
    size_t mad2_comp_len = mach_mad2_comp_packed_size();
    uint8_t* mad2_comp = malloc(mad2_comp_len ? mad2_comp_len : 1);
    if (mad2_comp)
        mad2_comp_len = mach_mad2_comp_pack(&pod, mad2_comp, mad2_comp_len);
    uint32_t cobba_size = (uint32_t)cobba_rf_snapshot_size();
    uint8_t* cobba = malloc(cobba_size ? cobba_size : 1);
    uint8_t* simimg = NULL;
    int      sim_len = 0;
    if (!swsim_backend_snapshot(&simimg, &sim_len))
        { simimg = NULL; sim_len = 0; }
    uint32_t sim_size   = (uint32_t)(sim_len > 0 ? sim_len : 0);
    uint32_t simovl_size = (uint32_t)mad2_sim_overlay_snapshot_size();
    uint8_t* simovl = malloc(simovl_size ? simovl_size : 1);
    if (!dsp || !cobba || !simovl || !mad2_comp || !mad2_comp_len ||
        sd->snapshot_save(machine_dsp_ctx(m, sd), dsp, dsp_size) != 0 ||
        cobba_rf_snapshot_save(&mach->cobba_rf, cobba, cobba_size) < 0 ||
        mad2_sim_overlay_snapshot_save(simovl, simovl_size) < 0) {
        fprintf(stderr, "[mach] section capture failed\n");
        free(dsp); free(cobba); free(simovl); free(mad2_comp);
        return -1;
    }
    uint64_t fnv = mach_fnv1a(c->ram, DCT3_RAM_SIZE);
    FILE* f = fopen(path, "wb");
    int rc = -1;
    if (f) {
        rc = 0;
        if (fwrite(MACHSNAP_MAGIC, 1, 8, f) != 8) rc = -1;
        if (rc == 0) rc = snap_w32(f, MACHSNAP_VERSION);
        if (rc == 0) rc = snap_w32(f, MACHSNAP_NSEC);
        if (rc == 0) rc = snap_w32(f, 0u);   // flags, reserved
        if (rc == 0) rc = snap_w64(f, (uint64_t)steps);
        if (rc == 0) rc = snap_w64(f, fnv);
        if (rc == 0) rc = snap_wsection(f, "ARM", 1u, &arm, (uint32_t)sizeof arm);
        if (rc == 0) rc = snap_wsection(f, "MAD2", MACHSNAP_MAD2_VER,
                                        mad2_comp, (uint32_t)mad2_comp_len);
        if (rc == 0) rc = snap_wsection(f, "COBBA",
                                        cobba_rf_snapshot_version(),
                                        cobba, cobba_size);
        if (rc == 0) rc = snap_wsection(f, "DSP", 1u, dsp, dsp_size);
        if (rc == 0) rc = snap_wsection(f, "SIMOVL", 1u, simovl, simovl_size);
        if (rc == 0) rc = snap_wsection(f, "SIM", 1u, simimg, sim_size);
        if (rc == 0) rc = snap_wsection(f, "RAM", 1u, c->ram, (uint32_t)DCT3_RAM_SIZE);
        if (rc != 0)
            fprintf(stderr, "[mach] snapshot write failed section I/O\n");
        if (fclose(f) != 0) {
            fprintf(stderr, "[mach] snapshot write failed on close\n");
            rc = -1;
        }
    } else {
        fprintf(stderr, "[mach] cannot open %s\n", path);
    }
    free(dsp); free(cobba); free(simovl); free(mad2_comp);
    if (rc != 0) return -1;
    printf("[mach] SNAPSHOT OUT %s @%ld (dsp=%u cobba=%u sim=%u ovl=%u fnv=%016llx)\n",
           path, steps, dsp_size, cobba_size, sim_size, simovl_size,
           (unsigned long long)fnv);
    return 0;
}

static int snap_tag_is(const char tag[8], const char* name) {
    size_t n = strlen(name);
    if (n > 7) return 0;
    if (memcmp(tag, name, n) != 0) return 0;
    for (size_t i = n; i < 8; i++)
        if (tag[i] != 0) return 0;
    return 1;
}

// Loader: tag-dispatched, fail-closed. Every known section is required
// exactly once at its exact live-contract version and size; unknown tags
// skip forward-compatibly; trailing bytes are rejected.
long machsnap_load(const char* path, DCT3Core* c, Dct3Machine* mach) {
    Mad2* m = mach ? &mach->mad2 : NULL;
    Dsp54ImageSelection live_image = mach ? mach->dsp_image
        : (Dsp54ImageSelection){ 0 };
    FILE* f = fopen(path, "rb");
    if (!f) { fprintf(stderr, "[mach] cannot open %s\n", path); return -1; }
    char magic[8];
    uint32_t version = 0u, nsec = 0u, flags = 0u;
    uint64_t mcu_steps = 0u, ram_fnv = 0u;
    if (fread(magic, 1, 8, f) != 8 || memcmp(magic, MACHSNAP_MAGIC, 8) != 0 ||
        snap_r32(f, &version) != 0 || version != MACHSNAP_VERSION ||
        snap_r32(f, &nsec) != 0 || snap_r32(f, &flags) != 0 ||
        snap_r64(f, &mcu_steps) != 0 || snap_r64(f, &ram_fnv) != 0 ||
        flags != 0u || nsec != MACHSNAP_NSEC) {
        fprintf(stderr, "[mach] %s: bad header (not a current machine snapshot)\n", path);
        fclose(f); return -1;
    }
    mad2_dsp_c54x_ensure_init(m);
    dsp_stage_near_image(path);
    const struct DspOps* expected_dsp = machine_active_dsp(mach);
    uint32_t expected_cobba = (uint32_t)cobba_rf_snapshot_size();
    uint32_t expected_dsp_size = expected_dsp && expected_dsp->snapshot_size
        ? (uint32_t)expected_dsp->snapshot_size(machine_dsp_ctx(m, expected_dsp)) : 0u;
    uint32_t expected_simovl = (uint32_t)mad2_sim_overlay_snapshot_size();
    MachSnapArm arm; Dct3Machine pod;
    uint8_t *cobba = NULL, *dsp = NULL, *simovl = NULL, *simimg = NULL, *ram = NULL;
    uint32_t cobba_len = 0u, dsp_len = 0u, simovl_len = 0u, sim_len = 0u;
    int have_arm = 0, have_mad2 = 0, have_cobba = 0, have_dsp = 0;
    int have_simovl = 0, have_sim = 0, have_ram = 0;
    long rc = -1;
    for (uint32_t s = 0; s < nsec; s++) {
        char tag[8];
        uint32_t ver = 0u, len = 0u;
        // Exact version gate per section: COBBA follows its whole-state
        // serializer; MAD2 follows its component registry; other sections
        // use version 1. Anything else fails closed.
        if (fread(tag, 1, 8, f) != 8 || snap_r32(f, &ver) != 0 ||
            snap_r32(f, &len) != 0 || len > (64u * 1024u * 1024u)) {
            fprintf(stderr, "[mach] %s: bad section %u framing\n", path, s);
            goto done;
        }
        uint32_t expected_ver = snap_tag_is(tag, "MAD2")
            ? MACHSNAP_MAD2_VER
            : snap_tag_is(tag, "COBBA") ? cobba_rf_snapshot_version() : 1u;
        if (ver != expected_ver) {
            fprintf(stderr, "[mach] %s: bad section %u version\n", path, s);
            goto done;
        }
        uint8_t* buf = malloc(len ? len : 1);
        if (!buf || (len && fread(buf, 1, len, f) != len)) {
            fprintf(stderr, "[mach] %s: truncated section %u\n", path, s);
            free(buf);
            goto done;
        }
        if (0) ;
        else if (snap_tag_is(tag, "ARM")) {
            if (have_arm || len != sizeof arm) { free(buf); goto dup; }
            memcpy(&arm, buf, sizeof arm); free(buf); have_arm = 1;
        } else if (snap_tag_is(tag, "MAD2")) {
            if (have_mad2) { free(buf); goto dup; }
            memset(&pod, 0, sizeof pod);
            if (mach_mad2_comp_unpack(&pod, buf, len) != 0) {
                free(buf); goto dup;
            }
            free(buf); have_mad2 = 1;
            if (!snapshot_image_selection_equal(&pod.dsp_image,
                                                &live_image)) {
                fprintf(stderr,
                        "[mach] %s: DSP image selection mismatch\n", path);
                goto done;
            }
        } else if (snap_tag_is(tag, "COBBA")) {
            if (have_cobba || len != expected_cobba) { free(buf); goto dup; }
            cobba = buf; cobba_len = len; have_cobba = 1;
        } else if (snap_tag_is(tag, "DSP")) {
            if (have_dsp || len != expected_dsp_size) { free(buf); goto dup; }
            dsp = buf; dsp_len = len; have_dsp = 1;
        } else if (snap_tag_is(tag, "SIMOVL")) {
            if (have_simovl || len != expected_simovl) { free(buf); goto dup; }
            simovl = buf; simovl_len = len; have_simovl = 1;
        } else if (snap_tag_is(tag, "SIM")) {
            if (have_sim || (len != 0 && (len < 16u || len > 64u * 1024u * 1024u))) { free(buf); goto dup; }
            simimg = buf; sim_len = len; have_sim = 1;
        } else if (snap_tag_is(tag, "RAM")) {
            if (have_ram || len != DCT3_RAM_SIZE) { free(buf); goto dup; }
            ram = buf; have_ram = 1;
        } else {
            free(buf);   // unknown tag: forward-compatible skip
        }
        continue;
dup:
        fprintf(stderr, "[mach] %s: duplicate or schema-mismatched section %u\n",
                path, s);
        goto done;
    }
    if (!(have_arm && have_mad2 && have_cobba && have_dsp &&
          have_simovl && have_sim && have_ram)) {
        fprintf(stderr, "[mach] %s: image missing required sections\n", path);
        goto done;
    }
    {
        long pos = ftell(f);
        if (pos < 0 || fseek(f, 0, SEEK_END) != 0 || ftell(f) != pos) {
            fprintf(stderr, "[mach] %s: trailing bytes\n", path);
            goto done;
        }
    }
    {
        Dct3Machine reb = *mach;
        memcpy(c->ram, ram, DCT3_RAM_SIZE);
        mach_arm_unpack(&c->cpu, &arm);
        mach_machine_rebind(mach, &pod, &reb);
        dct3_refresh_io2_fetch(c);
        int rc_c = cobba_rf_snapshot_load(&mach->cobba_rf, cobba, cobba_len);
        const struct DspOps* sd = machine_active_dsp(mach);
        DspHostServices dsvc = machine_dsp_services(mach);
        int rc_d = (sd && sd->snapshot_load)
            ? sd->snapshot_load(machine_dsp_ctx(m, sd), dsp, dsp_len, &dsvc) : -1;
        int rc_s = 0;
        if (sim_len)
            rc_s = swsim_backend_restore_ex(simimg, (int)sim_len, 1) ? 0 : -1;
        int rc_o = mad2_sim_overlay_snapshot_load(simovl, simovl_len);
        if (rc_c != 0 || rc_d != 0 || rc_s != 0 || rc_o != 0) {
            fprintf(stderr, "[mach] restore failed (cobba=%d dsp=%d sim=%d ovl=%d)\n",
                    rc_c, rc_d, rc_s, rc_o);
            goto done;
        }
        if (mach_fnv1a(c->ram, DCT3_RAM_SIZE) != ram_fnv)
            fprintf(stderr, "[mach] WARNING: RAM FNV mismatch (fw/eeprom flags differ?)\n");
        printf("[mach] SNAPSHOT IN %s @%llu restored\n",
               path, (unsigned long long)mcu_steps);
        rc = (long)mcu_steps;
    }
done:
    free(cobba); free(dsp); free(simovl); free(simimg); free(ram);
    fclose(f);
    return rc;
}

// ---- MAD2 component sections ------------------------------------------------
// The owned peripheral structs travel tagged (same framing as the image
// sections) plus MCORE, the full pod covering the un-split remainder. The
// loader requires every known component exactly once at its exact
// live-contract length, overlays each over the MCORE copy, and rejects any
// overlay mismatch (a self-inconsistent image). Unknown tags skip
// forward-compatibly. A layout change to a component defines a new current
// schema (single tagged schema; no decoders for historical layouts).
typedef struct {
    const char* tag;
    size_t      off;
    size_t      len;
} Mad2Comp;

// Component base is the podded Dct3Machine (slice 3.3): Mad2 is its first
// member, so the device-component offsets match the old Mad2-relative ones;
// D2MOBS + MDIGSM cover the machine-owned MDI observer and GSM-bridge cell.
static const Mad2Comp MAD2_COMPS[] = {
    { "MCORE",  0, sizeof(Dct3Machine) },
    { "MBUS",   offsetof(Dct3Machine, mad2.mbus),    sizeof(((Dct3Machine*)0)->mad2.mbus) },
    { "KEYPAD", offsetof(Dct3Machine, mad2.keypad),  sizeof(((Dct3Machine*)0)->mad2.keypad) },
    { "FLASH",  offsetof(Dct3Machine, mad2.flash),   sizeof(((Dct3Machine*)0)->mad2.flash) },
    { "DISP",   offsetof(Dct3Machine, mad2.display), sizeof(((Dct3Machine*)0)->mad2.display) },
    { "CCONT",  offsetof(Dct3Machine, mad2.ccont),   sizeof(((Dct3Machine*)0)->mad2.ccont) },
    { "RTC",    offsetof(Dct3Machine, mad2.rtc),     sizeof(((Dct3Machine*)0)->mad2.rtc) },
    { "WDT",    offsetof(Dct3Machine, mad2.wdt),     sizeof(((Dct3Machine*)0)->mad2.wdt) },
    { "SIM",    offsetof(Dct3Machine, mad2.sim),     sizeof(((Dct3Machine*)0)->mad2.sim) },
    { "D2MOBS", offsetof(Dct3Machine, native_d2m),   sizeof(((Dct3Machine*)0)->native_d2m) },
    { "MDIGSM", offsetof(Dct3Machine, mdi_gsm),      sizeof(((Dct3Machine*)0)->mdi_gsm) },
};

static size_t comp_framed_len(size_t payload) { return 8u + 4u + 4u + payload; }

size_t mach_mad2_comp_packed_size(void) {
    size_t n = 0;
    for (size_t i = 0; i < sizeof MAD2_COMPS / sizeof MAD2_COMPS[0]; i++)
        n += comp_framed_len(MAD2_COMPS[i].len);
    return n;
}

static void comp_put32(uint8_t* p, uint32_t v) {
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8);
    p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

static uint32_t comp_get32(const uint8_t* p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

size_t mach_mad2_comp_pack(const Dct3Machine* pod, uint8_t* out, size_t cap) {
    size_t need = mach_mad2_comp_packed_size();
    if (cap < need || !out) return 0;
    size_t pos = 0;
    for (size_t i = 0; i < sizeof MAD2_COMPS / sizeof MAD2_COMPS[0]; i++) {
        memset(out + pos, 0, 8);
        size_t tn = strlen(MAD2_COMPS[i].tag);
        if (tn > 7) tn = 7;
        memcpy(out + pos, MAD2_COMPS[i].tag, tn);
        comp_put32(out + pos + 8, 1u);
        comp_put32(out + pos + 12, (uint32_t)MAD2_COMPS[i].len);
        memcpy(out + pos + 16, (const uint8_t*)pod + MAD2_COMPS[i].off,
               MAD2_COMPS[i].len);
        pos += comp_framed_len(MAD2_COMPS[i].len);
    }
    return pos;
}

int mach_mad2_comp_unpack(Dct3Machine* pod, const uint8_t* buf, size_t len) {
    // Slot per table entry; MCORE (slot 0) applies first, the rest overlay.
    const uint8_t* pay[sizeof MAD2_COMPS / sizeof MAD2_COMPS[0]];
    for (size_t i = 0; i < sizeof pay / sizeof pay[0]; i++) pay[i] = NULL;
    size_t pos = 0;
    while (pos < len) {
        if (len - pos < 16) return -1;
        const uint8_t* p = buf + pos;
        uint32_t ver = comp_get32(p + 8), clen = comp_get32(p + 12);
        if (clen > len - pos - 16) return -1;
        size_t slot = sizeof pay / sizeof pay[0];
        for (size_t i = 0; i < sizeof pay / sizeof pay[0]; i++) {
            if (snap_tag_is((const char*)p, MAD2_COMPS[i].tag)) { slot = i; break; }
        }
        if (slot < sizeof pay / sizeof pay[0]) {
            if (pay[slot] || ver != 1u || clen != MAD2_COMPS[slot].len) return -1;
            pay[slot] = p + 16;
        }
        // Unknown tag: forward-compatible skip.
        pos += 16 + clen;
    }
    if (pos != len) return -1;
    for (size_t i = 0; i < sizeof pay / sizeof pay[0]; i++)
        if (!pay[i]) return -1;   // every known component exactly once
    memcpy(pod, pay[0], MAD2_COMPS[0].len);   // MCORE first ...
    for (size_t i = 1; i < sizeof pay / sizeof pay[0]; i++) {
        uint8_t* dst = (uint8_t*)pod + MAD2_COMPS[i].off;   // ... then overlay ...
        if (memcmp(dst, pay[i], MAD2_COMPS[i].len) != 0) return -1;  // ... verified
        memcpy(dst, pay[i], MAD2_COMPS[i].len);
    }
    // Older diagnostic snapshots stored a synthetic count in this slot.
    if (pod->mad2.retired_fiq4_period) {
        pod->mad2.retired_fiq4_period = 0;
        pod->mad2.timer0_matches = 0;
        pod->mad2.reserved_fiq4_deadline = 0;
    }
    return 0;
}
