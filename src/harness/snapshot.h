// Whole-machine snapshot service.
//
// Single current schema (tagged sections): the writer emits exactly one
// image format and the reader accepts exactly that format — any version,
// tag, or size mismatch fails closed. There are no legacy readers, no
// version dispatch, and no migration paths: historical images do not load.
//
// NATIVE-ONLY: the loader calls mad2_dsp_c54x_ensure_init(), which has no
// wasm build. Native compositions link this TU (NAT_HARNESS); the web
// manifest excludes it via NATIVE_ONLY_SRCS.

#ifndef DCT3_HARNESS_SNAPSHOT_H
#define DCT3_HARNESS_SNAPSHOT_H

#include <stddef.h>

#include "core/dct3_core.h"
#include "hw/mad2/mad2.h"
#include "machine/machine.h"

// Current image layout: {fixed header, [tag, ver, len, payload]*}:
//
//   header: magic[8]="DCT3MACH" version=11 nsec u32 flags u32 mcu_steps u64
//           ram_fnv u64   (36 bytes, explicit little-field order)
//   section: tag[8] (NUL-padded, e.g. "ARM") ver u32 len u32 payload[len]
//
// Known sections and their single accepted versions: ARM(1), MAD2(4 =
// component payload, see below), COBBA(18 = whole-RF-state schema), DSP(1),
// SIMOVL(1), SIM(1), RAM(1). The reader requires every known section exactly
// once at its exact live-contract size and rejects trailing bytes; unknown
// tags are skipped (forward compatible). Any known-section version or size
// mismatch fails.
typedef struct {
    uint32_t gprs[16];
    int32_t  cpsr, spsr;
    int32_t  bankedRegisters[6][7];
    int32_t  bankedSPSRs[6];
    int32_t  cycles, nextEvent;
    int32_t  halted;
    int32_t  shifterOperand, shifterCarryOut;
    uint32_t prefetch[2];
    int32_t  executionMode, privilegeMode;
} MachSnapArm;

// Slice 3.3 moved the MDI observer + GSM-bridge cell state out of Mad2 into
// Dct3Machine (schema 4 -> 5, MAD2 payload gained D2MOBS + MDIGSM). Slice 3.4
// moved cobba_rf the same way (schema 5 -> 6; component offsets shift, no
// count change). Slice 10A-1 moved the reset/diag narrative the same way
// (schema 6 -> 7; MCORE offsets shift, no count change). The selected DSP
// program/DROM identity extends MCORE (schema 8 -> 9); resolved runtime
// identity extends it again (schema 9 -> 10). Pending flash WSM extends
// MCORE/FLASH (schema 10 -> 11, MAD2 section 3 -> 4). Single current schema
// throughout, no historical decoders.
#define MACHSNAP_VERSION 11u

int machsnap_write(const char* path, DCT3Core* c, Dct3Machine* mach, long steps);
long machsnap_load(const char* path, DCT3Core* c, Dct3Machine* mach);

// ARM register-file section pack/unpack.
void mach_arm_pack(MachSnapArm* a, const struct ARMCore* cpu);
void mach_arm_unpack(struct ARMCore* cpu, const MachSnapArm* a);

// MAD2 section: strip live pointers for the image (pod), rebind them from
// the live machine after the image is copied back (rebind also clears the
// PCM source latch, which is transport state, not snapshot state).
void mach_mad2_pod(const Mad2* m, Mad2* pod);
void mach_mad2_rebind(Mad2* m, const Mad2* pod, const Mad2* live);

// Whole-machine pod/rebind: the Mad2 device part delegates to the helpers
// above; the machine layer additionally strips the DSP selection mirror and
// clears the observer's one-tick supplied-snapshot handoff (runtime state,
// never image state — same rule as the PCM latch).
void mach_machine_pod(const Dct3Machine* m, Dct3Machine* pod);
void mach_machine_rebind(Dct3Machine* m, const Dct3Machine* pod,
                         const Dct3Machine* live);

// MAD2 component sections (section ver 4): owned structs plus selected image
// travel as tagged components (tag[8] ver u32 len u32 payload, LE) plus MCORE
// (the full pod, strict, covering the un-split remainder).
#define MACHSNAP_MAD2_VER 4u
#define MACHSNAP_MAD2_NCOMP 11u   // 10 owned structs + MCORE

// Live-layout packed length of the payload (MCORE + components).
size_t mach_mad2_comp_packed_size(void);
// Pack pod's components into out (cap bytes); returns packed length, 0 if cap
// is short. The input must already be podded (no live pointers).
size_t mach_mad2_comp_pack(const Dct3Machine* pod, uint8_t* out, size_t cap);
// Strict unpack into pod (zero it first): every known component exactly once
// at its exact live-contract version and length, MCORE overlay-verified.
// Unknown tags skipped (forward compatible). Returns 0 on success, -1 on any
// mismatch.
int mach_mad2_comp_unpack(Dct3Machine* pod, const uint8_t* buf, size_t len);

// Shared FNV-1a64 (also used by RAMDUMP pins outside the snapshot image).
uint64_t mach_fnv1a(const uint8_t* p, size_t n);

#endif // DCT3_HARNESS_SNAPSHOT_H
