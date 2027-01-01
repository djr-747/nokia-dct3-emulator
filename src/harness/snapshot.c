#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <errno.h>
#include <limits.h>

#include "core/dct3_core.h"
#include "machine/dsp_domain.h"
#include "dsp/c54x/mad2_dsp_c54x.h"
#include "machine/machine.h"   // machine_active_dsp (10A-13)
#include "hw/mad2/mad2.h"
#include "mad2/cobba.h"
#include "harness/snapshot.h"
#include "harness/staged_file.h"
#include "lib/gsm_sim/gsm_sim.h"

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
// diagnostic rings (MEMLOG/CALLLOG), and log files. The RAM checksum covers
// the saved bytes, including flash mutations, independent of live memory.
//
// Section types (MachSnapArm) and the version constant live in snapshot.h;
// the helpers below give each section explicit pack / rebind operations.
static const char MACHSNAP_MAGIC[8] = { 'D','C','T','3','M','A','C','H' };

// Image header: magic[8] version u32 nsec u32 flags u32 mcu_steps u64
// ram_fnv u64 (36 bytes, explicit little-field order).
#define MACHSNAP_NSEC 6u
// Zero retains the original schema-13 header after the vector overlay is removed.
#define MACHSNAP_ARM_BOOT_MAPPED 1u

typedef struct {
    uint64_t signature;
    uint64_t release_cycle;
    uint32_t count;
    uint32_t index;
    uint8_t down;
    uint8_t row;
    uint8_t col;
    uint8_t reserved[5];
} MachSnapReplay;

static uint64_t replay_signature(const ProvenanceTimeline* timeline) {
    uint64_t digest = mach_fnv1a((const uint8_t*)&timeline->dur, sizeof timeline->dur);
    for (int i = 0; i < timeline->n; ++i) {
        const ReplayEvt* event = &timeline->evts[i];
        const uint64_t fields[] = {
            event->cycle, event->hold, (uint64_t)event->row, (uint64_t)event->col,
            (uint64_t)event->matrix,
        };
        digest = (digest ^ mach_fnv1a((const uint8_t*)fields, sizeof fields)) *
                 UINT64_C(1099511628211);
    }
    return digest;
}

static bool replay_pack(const ProvenanceTimeline* timeline, MachSnapReplay* replay) {
    if (!timeline || timeline->n <= 0)
        return false;
    for (int i = 0; i < timeline->n; ++i)
        if (timeline->evts[i].relative)
            return false;
    *replay = (MachSnapReplay){
        .signature = replay_signature(timeline),
        .release_cycle = timeline->down ? timeline->up_cycle : 0,
        .count = (uint32_t)timeline->n,
        .index = (uint32_t)timeline->i,
        .down = (uint8_t)timeline->down,
        .row = timeline->down ? (uint8_t)timeline->down_row : 0,
        .col = timeline->down ? (uint8_t)timeline->down_col : 0,
    };
    return true;
}

static int replay_resume_index(const MachSnapReplay* saved,
                               const ProvenanceTimeline* timeline, uint64_t rtc) {
    const uint8_t zero[sizeof saved->reserved] = {0};
    if (!saved->count || saved->index > saved->count || saved->down > 1u ||
        memcmp(saved->reserved, zero, sizeof zero) != 0 ||
        (!saved->down && (saved->release_cycle || saved->row || saved->col)) ||
        (saved->down && (!saved->index || !saved->release_cycle ||
                        saved->row >= 8u || saved->col >= 8u)))
        return -1;
    if (!timeline)
        return saved->down ? -1 : 0;
    if (!timeline->n)
        return 0;
    MachSnapReplay incoming;
    if (!replay_pack(timeline, &incoming))
        return -1;
    if (saved->count == incoming.count && saved->signature == incoming.signature) {
        if (saved->down) {
            const ReplayEvt* held = &timeline->evts[saved->index - 1u];
            if (!held->matrix || saved->row != held->row || saved->col != held->col)
                return -1;
        }
        return (int)saved->index;
    }
    /* A supplied future-only schedule can replace the old fixture. A
     * different fixture with past events would replay input already sent. */
    for (int i = 0; i < timeline->n; ++i)
        if (timeline->evts[i].cycle < rtc)
            return -1;
    return 0;
}

uint64_t mach_fnv1a(const uint8_t* p, size_t n) {
    uint64_t h = 1469598103934665603ull;
    for (size_t i = 0; i < n; i++) { h ^= p[i]; h *= 1099511628211ull; }
    return h;
}

// While the overlay is live, the next instruction can come from the
// selected page. Bind it to the snapshot without storing the ROM bytes.
// Older snapshots taken after remapping retain the same zero flags.
static uint32_t boot_page_flags(const DCT3Core *c) {
    uint64_t hash = mach_fnv1a(c->arm_boot.bytes, DCT3_ARM_BOOT_BYTES);
    return ((uint32_t)hash << 1) | MACHSNAP_ARM_BOOT_MAPPED;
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
    pod->peripherals.next = 0;
    pod->ccont_serial = NULL;
    pod->ports = (RegisterPorts){0};
    pod->dsp_backend = NULL; pod->mem = NULL;
    pod->pcm_sink = NULL;
    pod->pcm_source = NULL;
    memset(pod->pcm_source_latch, 0, sizeof pod->pcm_source_latch);
    pod->pcm_source_valid_mask = 0u;
}

void mach_mad2_rebind(Mad2* m, const Mad2* pod, const Mad2* live) {
    memcpy(m, pod, sizeof *m);
    m->model = live->model; m->dsp_override = live->dsp_override;
    m->peripherals.next = 0;
    // Earlier images left INT4 disarmed or aligned to CPU cycle zero.
    // Preserve an already due edge if it is on the RTC divider grid.
    if (!m->rtc_sec_next || (m->rtc_sec_next - m->rtc.base_cyc) % DCT3_ARM_HZ)
        m->rtc_sec_next = ccont_rtc_next_second(&m->rtc, m->rtc_mono);
    m->ccont_serial = live->ccont_serial;
    m->ports = live->ports;
    m->mem = live->mem; m->dsp_backend = live->dsp_backend;
    m->sim.log = live->sim.log;
    m->sim.reader = live->sim.reader;
    // The current machine owns these policies, including after an older snapshot.
    m->dsp_hle_quiet = live->dsp_hle_quiet;
    m->intctrl_gate = live->intctrl_gate;
    m->keypad.has_slide = live->keypad.has_slide;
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
    /* Leave separately serialized card, host-only reader, RF
     * state and live composition caches zeroed in this copy. */
    memset(pod, 0, sizeof *pod);
    mach_mad2_pod(&m->mad2, &pod->mad2);
    memset(&pod->mad2.sim.card, 0, sizeof(SimState) - offsetof(SimState, card));
    pod->diag = m->diag;
    pod->dsp_image = m->dsp_image;
    pod->runtime_identity = m->runtime_identity;
    pod->dsp_selected = NULL;
    pod->dsp_event_halted = false;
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
    m->bus = live->bus;
    m->dsp_image = live->dsp_image;
    m->runtime_identity = pod->runtime_identity;
    m->dsp_svc_valid = 0;
    m->dsp_selected = live->dsp_selected;
    m->dsp_event_halted = false; /* Restored by the event DSP section. */
    m->mcu_mdi_trace = (MdiTrace){0};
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

int machsnap_write_with_peer(const char* path, DCT3Core* c, Dct3Machine* mach,
                            long steps, const ProvenanceTimeline* timeline,
                            const void* peer, uint32_t peer_size) {
    if (!path || !*path || steps < 0 || mach->mad2.sim.reader || !!peer != !!peer_size)
        return -1;
    if (dsp_domain_sync_reason(mach, DSP_SYNC_SNAPSHOT) != 0)
        return -1;
    MachSnapReplay replay;
    const bool have_replay = replay_pack(timeline, &replay);
    Mad2* m = &mach->mad2;
    const struct DspOps* sd = machine_active_dsp(mach);
    if (sd == &mad2_dsp_c54x)
        c54x_hub_lazy_init(machine_dsp_ctx(m, sd));
    if (!sd || !sd->snapshot_save || !m->dsp_backend) {
        fprintf(stderr, "[mach] no snapshot-capable DSP backend\n");
        return -1;
    }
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
    uint8_t simimg[SIM_IMAGE_MAX];
    uint32_t sim_size = (uint32_t)sim_snapshot_save(&m->sim.card, simimg, sizeof simimg);
    if (!dsp || !cobba || !sim_size || !mad2_comp || !mad2_comp_len ||
        sd->snapshot_save(machine_dsp_ctx(m, sd), dsp, dsp_size) != 0 ||
        cobba_rf_snapshot_save(&mach->cobba_rf, cobba, cobba_size) < 0) {
        fprintf(stderr, "[mach] section capture failed\n");
        free(dsp); free(cobba); free(mad2_comp);
        return -1;
    }
    uint64_t fnv = mach_fnv1a(c->ram, DCT3_RAM_SIZE);
    StagedFile file;
    FILE* f = staged_file_begin(&file, path);
    int rc = -1;
    if (f) {
        rc = 0;
        if (fwrite(MACHSNAP_MAGIC, 1, 8, f) != 8) rc = -1;
        if (rc == 0) rc = snap_w32(f, MACHSNAP_VERSION);
        if (rc == 0) rc = snap_w32(f, MACHSNAP_NSEC + have_replay + (peer_size != 0));
        if (rc == 0) rc = snap_w32(f, c->boot_rom_mapped ? boot_page_flags(c) : 0u);
        if (rc == 0) rc = snap_w64(f, (uint64_t)steps);
        if (rc == 0) rc = snap_w64(f, fnv);
        if (rc == 0) rc = snap_wsection(f, "ARM", 1u, &arm, (uint32_t)sizeof arm);
        if (rc == 0) rc = snap_wsection(f, "MAD2", MACHSNAP_MAD2_VER,
                                        mad2_comp, (uint32_t)mad2_comp_len);
        if (rc == 0) rc = snap_wsection(f, "COBBA",
                                        cobba_rf_snapshot_version(),
                                        cobba, cobba_size);
        if (rc == 0) rc = snap_wsection(f, "DSP", 1u, dsp, dsp_size);
        if (rc == 0) rc = snap_wsection(f, "SIM", MACHSNAP_SIM_VER, simimg, sim_size);
        if (rc == 0) rc = snap_wsection(f, "RAM", 1u, c->ram, (uint32_t)DCT3_RAM_SIZE);
        if (rc == 0 && have_replay)
            rc = snap_wsection(f, "REPLAY", 1u, &replay, (uint32_t)sizeof replay);
        if (rc == 0 && peer_size)
            rc = snap_wsection(f, "PEER", 1u, peer, peer_size);
        rc = staged_file_finish(&file, rc == 0);
    }
    if (rc != 0)
        fprintf(stderr, "[mach] cannot save %s: %s\n", path, strerror(errno));
    free(dsp); free(cobba); free(mad2_comp);
    if (rc != 0) return -1;
    printf("[mach] SNAPSHOT OUT %s @%ld (dsp=%u cobba=%u sim=%u fnv=%016llx)\n",
           path, steps, dsp_size, cobba_size, sim_size,
           (unsigned long long)fnv);
    return 0;
}

int machsnap_write_replay(const char* path, DCT3Core* c, Dct3Machine* mach,
                          long steps, const ProvenanceTimeline* timeline) {
    return machsnap_write_with_peer(path, c, mach, steps, timeline, NULL, 0);
}

int machsnap_write(const char* path, DCT3Core* c, Dct3Machine* mach, long steps) {
    return machsnap_write_replay(path, c, mach, steps, NULL);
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
long machsnap_load_with_peer(const char* path, DCT3Core* c, Dct3Machine* mach,
                             ProvenanceTimeline* timeline, MachSnapPeerRead* peer) {
    if (peer)
        peer->restored = false;
    Mad2* m = mach ? &mach->mad2 : NULL;
    if (m && m->sim.reader) return -1;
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
        snap_r64(f, &mcu_steps) != 0 || mcu_steps > LONG_MAX ||
        snap_r64(f, &ram_fnv) != 0 ||
        nsec < MACHSNAP_NSEC || nsec > MACHSNAP_NSEC + 2u) {
        fprintf(stderr, "[mach] %s: bad header (not a current machine snapshot)\n", path);
        fclose(f); return -1;
    }
    if (flags && flags != boot_page_flags(c)) {
        fprintf(stderr, "[mach] %s: reset page differs from the snapshot\n", path);
        fclose(f); return -1;
    }
    if (dsp_domain_sync_reason(mach, DSP_SYNC_SNAPSHOT) != 0) {
        fclose(f);
        return -1;
    }
    const struct DspOps* expected_dsp = machine_active_dsp(mach);
    void *dsp_ctx = machine_dsp_ctx(m, expected_dsp);
    if (expected_dsp == &mad2_dsp_c54x)
        c54x_hub_lazy_init(dsp_ctx);
    uint32_t expected_dsp_size = expected_dsp && expected_dsp->snapshot_size
        ? (uint32_t)expected_dsp->snapshot_size(dsp_ctx) : 0u;
    DspSnapshotRestore restore = {0};
    MachSnapArm arm; Dct3Machine pod;
    uint8_t *cobba = NULL, *dsp = NULL, *simimg = NULL, *ram = NULL;
    uint32_t cobba_len = 0u, dsp_len = 0u, sim_len = 0u;
    int have_arm = 0, have_mad2 = 0, have_cobba = 0, have_dsp = 0;
    int have_sim = 0, have_ram = 0;
    MachSnapReplay replay;
    bool have_replay = false;
    uint8_t *peer_data = NULL;
    long rc = -1;
    for (uint32_t s = 0; s < nsec; s++) {
        char tag[8];
        uint32_t ver = 0u, len = 0u;
        // Exact version gate per section: COBBA follows its whole-state
        // serializer; MAD2 and SIM have independent schemas; other sections
        // use version 1. Anything else fails closed.
        if (fread(tag, 1, 8, f) != 8 || snap_r32(f, &ver) != 0 ||
            snap_r32(f, &len) != 0 || len > (64u * 1024u * 1024u)) {
            fprintf(stderr, "[mach] %s: bad section %u framing\n", path, s);
            goto done;
        }
        const bool valid_version = snap_tag_is(tag, "COBBA")
            ? cobba_rf_snapshot_accepts(ver, len)
            : snap_tag_is(tag, "SIM") ? ver == MACHSNAP_SIM_VER && len <= SIM_IMAGE_MAX
            : ver == (snap_tag_is(tag, "MAD2") ? MACHSNAP_MAD2_VER : 1u);
        if (!valid_version) {
            fprintf(stderr, "[mach] %s: bad section %u version\n", path, s);
            goto done;
        }
        uint8_t* buf = malloc(len ? len : 1);
        if (!buf || (len && fread(buf, 1, len, f) != len)) {
            fprintf(stderr, "[mach] %s: truncated section %u\n", path, s);
            free(buf);
            goto done;
        }
        if (snap_tag_is(tag, "ARM")) {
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
            if (have_cobba) { free(buf); goto dup; }
            cobba = buf; cobba_len = len; have_cobba = 1;
        } else if (snap_tag_is(tag, "DSP")) {
            if (have_dsp || (len != expected_dsp_size &&
                !(expected_dsp && expected_dsp->snapshot_accepts_size &&
                  expected_dsp->snapshot_accepts_size(dsp_ctx, len)))) {
                free(buf); goto dup;
            }
            dsp = buf; dsp_len = len; have_dsp = 1;
        } else if (snap_tag_is(tag, "SIM")) {
            if (have_sim || !len) { free(buf); goto dup; }
            simimg = buf; sim_len = len; have_sim = 1;
        } else if (snap_tag_is(tag, "REPLAY")) {
            if (have_replay || len != sizeof replay) { free(buf); goto dup; }
            memcpy(&replay, buf, sizeof replay); free(buf); have_replay = true;
        } else if (snap_tag_is(tag, "PEER")) {
            if (peer_data || !peer || !peer->data || !peer->validate ||
                !len || len != peer->size) {
                fprintf(stderr, "[mach] %s: invalid or unsupported live-peer state\n", path);
                free(buf);
                goto done;
            }
            peer_data = buf;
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
    const bool have_peer = peer_data != NULL;
    if (!(have_arm && have_mad2 && have_cobba && have_dsp &&
          have_sim && have_ram) ||
        nsec != MACHSNAP_NSEC + have_replay + have_peer) {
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
    if (mach_fnv1a(ram, DCT3_RAM_SIZE) != ram_fnv) {
        fprintf(stderr, "[mach] %s: RAM checksum mismatch\n", path);
        goto done;
    }
    if ((pod.mad2.i2c.program.valid && !pod.mad2.i2c_loaded) ||
        !serial_eeprom_valid(&pod.mad2.i2c, &mach->mad2.i2c.chip, pod.mad2.rtc_mono)) {
        fprintf(stderr, "[mach] %s: invalid serial EEPROM state\n", path);
        goto done;
    }
    if (!flash_same_device(&pod.mad2.flash, &m->flash)) {
        fprintf(stderr, "[mach] %s: flash part, layout or timing mismatch\n", path);
        goto done;
    }
    if (have_peer) {
        const CobbaRfOwner owner = cobba_rf_owner_from_state(&mach->cobba_rf);
        if (!cobba_rf_snapshot_peer_audio_matches(&owner, cobba, cobba_len,
                                                  peer->audio_frame_count)) {
            fprintf(stderr, "[mach] %s: peer and radio audio binding mismatch\n", path);
            goto done;
        }
    }
    // Validate into the pod before changing any live state. Never follow
    // a host filename or replace an absent card with a new default.
    if (!simi_transport_valid(&pod.mad2.sim) ||
        !sim_snapshot_restore(&pod.mad2.sim.card, simimg, sim_len)) {
        fprintf(stderr, "[mach] %s: invalid SIM or UART state\n", path);
        goto done;
    }
#ifdef DCT3_NME3
    // A valid remote card or pending MBUS transfer still cannot belong
    // to a phone without the remote handset. Use the live board profile.
    const Rte2hjState *handset = &pod.mad2.mbus.handset;
    if (!rte2hj_snapshot_valid(handset) ||
        (!model_has_rte2hj(m->model) &&
         (handset->reader.card.media.count || handset->powered || handset->used || handset->count))) {
        fprintf(stderr, "[mach] %s: invalid RTE-2HJ wire or card state\n", path);
        goto done;
    }
#endif
    if (have_peer) {
        const char *active_imsi = NULL;
#ifdef DCT3_NME3
        char subscriber[16];
        if (m->model && m->model->sim_reader_order) {
            mad2_sim_current_imsi(&pod.mad2, subscriber);
            active_imsi = subscriber;
        }
#endif
        if (peer->validate(peer_data, peer->size, peer->context, active_imsi) != 0) {
            fprintf(stderr, "[mach] %s: invalid or unsupported live-peer state\n", path);
            goto done;
        }
    }
    const int replay_index = have_replay
        ? replay_resume_index(&replay, timeline, pod.mad2.rtc_mono) : 0;
    if (replay_index < 0) {
        fprintf(stderr, "[mach] %s: REPLAY fixture or cursor mismatch\n", path);
        goto done;
    }
    // A valid section size doesn't guarantee a usable device image.
    // Decode into detached storage before stopping the live worker.
    if (!dsp_ctx || !expected_dsp || !expected_dsp->snapshot_prepare) {
        fprintf(stderr, "[mach] %s: no restorable DSP backend\n", path);
        goto done;
    }
    DspHostServices dsvc = machine_dsp_services(mach);
    if (expected_dsp->snapshot_prepare(dsp_ctx, dsp, dsp_len, &dsvc, &restore) != 0 ||
        !restore.install) {
        fprintf(stderr, "[mach] %s: invalid DSP state\n", path);
        goto done;
    }
    if (cobba_rf_snapshot_load(&pod.cobba_rf, cobba, cobba_len, have_peer) != 0) {
        fprintf(stderr, "[mach] %s: invalid COBBA state\n", path);
        goto done;
    }
    if (dsp_domain_prepare_restore(mach, pod.mad2.rtc_mono) != 0)
        goto done;
    {
        Dct3Machine reb = *mach;
        memcpy(c->ram, ram, DCT3_RAM_SIZE);
        mach_arm_unpack(&c->cpu, &arm);
        mach_machine_rebind(mach, &pod, &reb);
        mach->cobba_rf = pod.cobba_rf;
        /* Older images have padding where newer board flags live. */
        cobba_rf_bind_board(&mach->cobba_rf, mach->mad2.model);
        dct3_map_arm_boot_rom(c, (flags & MACHSNAP_ARM_BOOT_MAPPED) != 0);
        dct3_set_bus_timing(c, mach->mad2.model->board.timing);
        dct3_refresh_io2_fetch(c);
        // The DSP owner survives rebind. Its clock and host ports must
        // come from the newly installed machine.
        dsvc = machine_dsp_services(mach);
        dsp_snapshot_install(&restore, dsp_ctx, &dsvc);
        printf("[mach] SNAPSHOT IN %s @%llu restored\n",
               path, (unsigned long long)mcu_steps);
        if (have_replay && timeline) {
            timeline->i = replay_index;
            timeline->down = replay.down;
            timeline->down_row = replay.row;
            timeline->down_col = replay.col;
            timeline->up_cycle = replay.release_cycle;
        }
        if (have_peer) {
            memcpy(peer->data, peer_data, peer->size);
            peer->restored = true;
        }
        rc = (long)mcu_steps;
    }
done:
    dsp_snapshot_discard(&restore);
    free(cobba); free(dsp); free(simimg); free(ram); free(peer_data);
    fclose(f);
    return rc;
}

long machsnap_load_replay(const char* path, DCT3Core* c, Dct3Machine* mach,
                          ProvenanceTimeline* timeline) {
    return machsnap_load_with_peer(path, c, mach, timeline, NULL);
}

long machsnap_load(const char* path, DCT3Core* c, Dct3Machine* mach) {
    return machsnap_load_replay(path, c, mach, NULL);
}

// ---- MAD2 component sections ------------------------------------------------
// The owned peripheral structs travel tagged (same framing as the image
// sections) plus MCORE, excluding the card, reader and host trace. The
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
// Keep MCORE and its verified UART overlay independent of SimCard capacity.
// Both copies omit the media, volatile card session and host-only fields.
#define SIM_BEGIN offsetof(Dct3Machine, mad2.sim.card)
#define SIM_END (offsetof(Dct3Machine, mad2.sim) + sizeof(SimState))
#define CORE_END offsetof(Dct3Machine, mcu_mdi_trace)
#define CORE_SIZE (CORE_END - (SIM_END - SIM_BEGIN))
static const Mad2Comp MAD2_COMPS[] = {
    { "MCORE",  0, CORE_SIZE },
    { "MBUS",   offsetof(Dct3Machine, mad2.mbus),    sizeof(((Dct3Machine*)0)->mad2.mbus) },
    { "KEYPAD", offsetof(Dct3Machine, mad2.keypad),  sizeof(((Dct3Machine*)0)->mad2.keypad) },
    { "FLASH",  offsetof(Dct3Machine, mad2.flash),   sizeof(((Dct3Machine*)0)->mad2.flash) },
    { "DISP",   offsetof(Dct3Machine, mad2.display), sizeof(((Dct3Machine*)0)->mad2.display) },
    { "CCONT",  offsetof(Dct3Machine, mad2.ccont),   sizeof(((Dct3Machine*)0)->mad2.ccont) },
    { "RTC",    offsetof(Dct3Machine, mad2.rtc),     sizeof(((Dct3Machine*)0)->mad2.rtc) },
    { "WDT",    offsetof(Dct3Machine, mad2.wdt),     sizeof(((Dct3Machine*)0)->mad2.wdt) },
    { "SIM",    offsetof(Dct3Machine, mad2.sim),     offsetof(SimState, card) },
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
        uint8_t *dst = out + pos + 16;
        const uint8_t *src = (const uint8_t *)pod;
        if (i == 0) {
            memcpy(dst, src, SIM_BEGIN);
            memcpy(dst + SIM_BEGIN, src + SIM_END, CORE_END - SIM_END);
        } else {
            memcpy(dst, src + MAD2_COMPS[i].off, MAD2_COMPS[i].len);
        }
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
            if (pay[slot] || ver != 1u || clen != MAD2_COMPS[slot].len)
                return -1;
            pay[slot] = p + 16;
        }
        // Unknown tag: forward-compatible skip.
        pos += 16 + clen;
    }
    if (pos != len) return -1;
    for (size_t i = 0; i < sizeof pay / sizeof pay[0]; i++)
        if (!pay[i]) return -1;   // every known component exactly once
    memcpy(pod, pay[0], SIM_BEGIN);
    memset((uint8_t *)pod + SIM_BEGIN, 0, SIM_END - SIM_BEGIN);
    memcpy((uint8_t *)pod + SIM_END, pay[0] + SIM_BEGIN, CORE_END - SIM_END);
    memset((uint8_t *)pod + CORE_END, 0, sizeof *pod - CORE_END);
    for (size_t i = 1; i < sizeof pay / sizeof pay[0]; i++) {
        uint8_t* dst = (uint8_t*)pod + MAD2_COMPS[i].off;   // ... then overlay ...
        if (memcmp(dst, pay[i], MAD2_COMPS[i].len) != 0) return -1;  // ... verified
        memcpy(dst, pay[i], MAD2_COMPS[i].len);
    }
    return 0;
}
