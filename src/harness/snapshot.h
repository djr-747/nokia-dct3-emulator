// Whole-machine snapshot service.
//
// Single current schema (tagged sections): the writer emits exactly one
// image format and the reader accepts exactly that format — any version,
// tag, or size mismatch fails closed. There are no legacy readers, no
// version dispatch, and no migration paths: historical images do not load.
//
// NATIVE-ONLY: the loader calls c54x_hub_lazy_init(), which has no
// wasm build. Native compositions link this TU (NAT_HARNESS); the web
// manifest excludes it via NATIVE_ONLY_SRCS.

#ifndef DCT3_HARNESS_SNAPSHOT_H
#define DCT3_HARNESS_SNAPSHOT_H

#include <stddef.h>

#include "core/dct3_core.h"
#include "hw/mad2/mad2.h"
#include "machine/machine.h"
#include "harness/provenance/provenance.h"

// Current image layout: {fixed header, [tag, ver, len, payload]*}:
//
//   header: magic[8]="DCT3MACH" version u32 nsec u32 flags u32 mcu_steps u64
//           ram_fnv u64   (36 bytes, explicit little-field order)
//   flags:  bit 0 selects the internal ARM bootstrap over vector RAM.
//           While mapped, bits 1..31 identify the page by FNV-1a.
//           Reject a different image before restoring CPU or device state.
//   section: tag[8] (NUL-padded, e.g. "ARM") ver u32 len u32 payload[len]
//
// Known sections and their single accepted versions: ARM(1), MAD2
// (MACHSNAP_MAD2_VER, see below), COBBA(whole-RF-state schema), DSP(1),
// SIM(2), RAM(1). The reader requires every known section exactly
// once at its exact live-contract size and rejects trailing bytes. An
// optional REPLAY(1) section carries the native absolute-input cursor
// and any key release in flight. Any known-section version or size
// mismatch fails. Optional PEER(1) must be consumed by the native host
// that owns it.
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
// MCORE/FLASH (schema 10 -> 11, MAD2 section 3 -> 4). Radio continuity
// extends MCORE and COBBA (schema 11 -> 12, MAD2 section 4 -> 5).
// Schema 13 replaces the overlay and external-card envelope with one
// mandatory, self-contained card section. MAD2 retains only the UART.
// Schema 14 preserves NOR die revision, JEDEC command and polling phase.
// Schema 15 preserves an in-flight Timer0 comparator write.
// Schema 16 preserves the master FIQ enable in transit.
// Schema 17 retains the serial transfer phase, deadline and receive latch.
// Schema 18 replaces the charger sample with the last CCONT conversion.
// Schema 19 stores the remapped vector RAM in the external SRAM bank.
// Schema 20 preserves the serial EEPROM latch, write control and busy interval.
// Schema 21 replaces the CCONT print budget with host-bound serial handlers.
// Schema 22 removes the host LCD capture ring from MAD2.
// Schema 23 stores independent watchdog deadlines and the pending source.
// Schema 24 includes the MBUS handset, its card and LCD, and vehicle ignition.
#define MACHSNAP_VERSION 24u
#define MACHSNAP_SIM_VER 2u

// data receives the validated payload only after a successful restore.
// restored is false on failure and for snapshots without a PEER section.
typedef struct MachSnapPeerRead {
    void* data;
    uint32_t size;
    unsigned audio_frame_count;
    // A dual-reader image may have registered another card since power-on.
    int (*validate)(const void* data, uint32_t size, void* context, const char* active_imsi);
    void* context;
    bool restored;
} MachSnapPeerRead;

// Step counts are nonnegative longs. Load returns the saved count or -1.
int machsnap_write_with_peer(const char* path, DCT3Core* c, Dct3Machine* mach,
                            long steps, const ProvenanceTimeline* timeline,
                            const void* peer, uint32_t peer_size);
long machsnap_load_with_peer(const char* path, DCT3Core* c, Dct3Machine* mach,
                             ProvenanceTimeline* timeline, MachSnapPeerRead* peer);

int machsnap_write(const char* path, DCT3Core* c, Dct3Machine* mach, long steps);
long machsnap_load(const char* path, DCT3Core* c, Dct3Machine* mach);
int machsnap_write_replay(const char* path, DCT3Core* c, Dct3Machine* mach,
                          long steps, const ProvenanceTimeline* timeline);
long machsnap_load_replay(const char* path, DCT3Core* c, Dct3Machine* mach,
                          ProvenanceTimeline* timeline);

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

// MAD2 component sections: owned structs plus selected image
// travel as tagged components (tag[8] ver u32 len u32 payload, LE) plus MCORE
// (the pod excluding the separately encoded card and host reader).
#define MACHSNAP_MAD2_VER 17u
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
