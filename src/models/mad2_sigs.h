// Shared MAD2 RTOS firmware-address signatures. These masked byte-patterns identify
// the universal OS functions (reboot sink, fatal handler, assert logger, reason setter,
// blocking allocator, SIM gate, task-14 state machine) by code SHAPE, with operands and
// pool addresses wildcarded — so they locate the same function across MAD2 DCT3 builds
// regardless of where the linker placed it. Hoisted out of src/models/3310/profile.c so
// every MAD2 model (3310, 3410, 8850, 7110, ...) resolves from one table.
//
// Search windows are left as 0/0 in the table so model_resolve() defaults each to the
// profile's own flash region. sig_find() returns the LOWEST match, and code only lives
// in the MCU partition (low addresses) — so a wider ceiling (PPM/EEPROM above) never
// changes the first match. The 3310's results are therefore identical to when these
// carried explicit 0x200000..0x340000 windows.
//
// Coverage note (empirically): the 3410 (NHM-2 v5.46 = a newer 3310, same base OS)
// resolves 7 of 10 fields — sim_gate / reboot_fn / reboot_reason / reboot_save /
// fatal_handler / assert_log / reason_setter (the last after wildcarding its trailing
// classifier's drifted register bits). malloc_fail and the task14 STATE_FANOUT still
// miss: their code shape was RESTRUCTURED for v5.46 (not just register drift), so they
// need real RE to re-anchor — both are post-boot (heap telemetry / DSP-keepalive gate),
// so non-blocking for bring-up.

#ifndef DCT3_MAD2_SIGS_H
#define DCT3_MAD2_SIGS_H

#include "models/model.h"

extern const SigResolve MAD2_SIGS[];
// Macro (not a const int) so it is a compile-time constant usable in the static
// ModelProfile initializers (.n_sigs = MAD2_N_SIGS). mad2_sigs.c static-asserts that
// it equals the actual array length.
#define MAD2_N_SIGS 20

// Shared FAID boot-gate cells (check function, stored expected value, addend).
// The NAM-2 2100 uses a register-drifted shape and has its own overlay below.

// 5210-specific overlay table (wired via ModelProfile.sigs2). Signature-resolves the two
// per-build gate RAM variables — verdict and dsp_uploaded — whose code shape recurs across
// the 5210 build line (v5.13..v5.40) but whose VALUE drifts per build (dsp_uploaded:
// v5.13=0x13A8EC, v5.18-22=0x13B150, v5.25-40=0x13B528). Kept OUT of the shared MAD2_SIGS
// because the dsp_uploaded writer shape also recurs on 8210/8850/8855 where the faithful
// site differs — see model.h ModelProfile.sigs2.
extern const SigResolve MAD2_SIGS_5210[];
#define MAD2_N_SIGS_5210 2

// NHM-line overlay table (wired via ModelProfile.sigs2 on 3310/3330/3350).
// Signature-resolves verdict + dsp_uploaded — the 5210 sigs above don't match the NHM
// code shapes, so the line carries its own anchors. Verified on v5.79 (== old constants,
// byte-identical boot), v6.39 and the v5.57 mod (each a distinct true cell) — plus the
// MM LU-complete registered flag (mmi_serving_state, MMFLAG shape): 3310 v5.79/v6.39
// → 0x11FF1F, 3330 v4.50/v4.16 → 0x13FE63, 3350 v5.22 → 0x13FE6B. See mad2_sigs.c.
extern const SigResolve MAD2_SIGS_3310[];
#define MAD2_N_SIGS_3310 3

extern const SigResolve MAD2_SIGS_2100[];
#define MAD2_N_SIGS_2100 3

// MMI registration-latch overlays (wired via ModelProfile.sigs2). Shared MMI_BASE
// shape (the serving-publish prologue's `ldr r4,=mmi_base` + #76/#76 indexed-compare
// head); per-LINE tables because the struct layout drifts per build, so the serving /
// state addends differ. NSE lattice (5110 NSE-1 + 8810 NSE-6): serving = base+29,
// state = base+39. NSE-3 line (6110): serving = base+28 (state cell unlocated —
// no entry, stays 0).
// Verified single-hit: 5110 v5.30 @0x21FF68 (base 0x109B60), 6110 v5.48 @0x218A1E
// (base 0x10AAB4); the 6110 serving byte 0x10AAD0 is RAM-confirmed (02->80 at
// MCU PC 0x218A50, step 43,434,032 — docs/research/rom4-provisioning-handoff-2026-09-14.md).
// See mad2_sigs.c.
extern const SigResolve MAD2_SIGS_MMI_NSE[];
#define MAD2_N_SIGS_MMI_NSE 2
extern const SigResolve MAD2_SIGS_MMI61[];
#define MAD2_N_SIGS_MMI61 1
extern const SigResolve MAD2_SIGS_MMI_NSK[];
#define MAD2_N_SIGS_MMI_NSK 1
#ifdef DCT3_NME3
extern const SigResolve MAD2_SIGS_MMI_NME[];
#define MAD2_N_SIGS_MMI_NME 1
#endif

// NSB-line MMI serving lattice (6190 NSB-3 v6.13): the serving publish is an
// ORR-0x80 tail (`mov r0,#128 ; ldrb r1,[r4,#28] ; orr r0,r1 ; strb r0,[r4,#28]`
// at 0x210846, twin at 0x2108D6) inside the dispatch fn 0x210754 — not the
// ldr-base prologue head the NSE/NSK tables sig. The table anchors the linear
// run from the base load (`ldr r4,=0x1089C4` at 0x2108A2) through the publish
// store; serving = base+28 (6110 NSE-3 packing, not NSK +25). Single-hit on
// v6.13 @0x2108A2 (gen_sig 31/60 fixed). No state entry (unlocated — same gap
// as NSE-3/MMI61 and the NSK line). Wired via ModelProfile.sigs2 on 6190.
extern const SigResolve MAD2_SIGS_MMI6190[];
#define MAD2_N_SIGS_MMI6190 1

// MMI_BASE #N-head prologue table (shared by 6150/3210/7110): the ldr-base
// shape with wildcarded mov immediates (#84 on 6150, #80 on 3210/7110).
// Serving = base+30, state = base+29; single-hit per image (6150 v5.23
// @0x21CE34, 3210 v6.00 @0x222318, 7110 v5.01 @0x2D8D0C). Wired via
// ModelProfile.sigs2 on all three. 6150 note: phases 00->0D->02 advance
// in-emu but LU-complete (0x80) never fires — ROM-4 degradation, gate closed
// until it does. See mad2_sigs.c.
extern const SigResolve MAD2_SIGS_MMI_BASE[];
#define MAD2_N_SIGS_MMI_BASE 2

// NSM-5/NPE-3 serving lattice (5210 + 6210): prologue variant
// (`B510 push ; 4C.. ldr r4,=base ; 7FA0 ldrb+30 ; 2880 cmp#128 ;
// D1.. bne ; 7F20 ldrb+28 ; 2801 cmp#1 ; D1.. bne`). Only the ldr pool
// offset and branch displacements are wildcarded. Verified single-hit:
// 5210 v5.40 @0x24DDB8 (base 0x13B490), 6210 v5.56 @0x2E2DE0 (base
// 0x16FE18). Serving = base+30 reads 0x80 with SIM (0x02 without),
// state = base+28 (00 with SIM / 01 without); writers (mov#128; strb +30)
// fire camp-grade (5210 @28.7M/@37.4M, 6210 @36.0M/@45.4M), each gated
// behind the PLMN-carrying op=0x80 DSP->MCU MDI receive. (6250's lattice is
// drifted by one — it carries its own MMI6250 table below.)
// Wired via ModelProfile.sigs3 on 5210 (sigs2 already holds MAD2_SIGS_5210),
// via sigs2 on 6210. See mad2_sigs.c.
extern const SigResolve MAD2_SIGS_MMI5210[];
#define MAD2_N_SIGS_MMI5210 2

// NHM-3 line (6250): same serving-lattice logic drifted by one (serving =
// base+29, state = base+27). Verified single-hit v5.00 @0x2E4130 (base
// 0x16E17C); writer @0x2E415E fires camp-grade @37.1M + @45.5M behind the
// PLMN op=0x80 MDI receive. Wired via ModelProfile.sigs2. See mad2_sigs.c.
extern const SigResolve MAD2_SIGS_MMI6250[];
#define MAD2_N_SIGS_MMI6250 2

// NSM-family +29/+27 lattice table (6250 derivation; also verified single-hit
// on 8850 FuBu v5.31 @0x22524C and 8210 v5.31-EEPROM @0x22524C — shared
// codebase, same prologue address). Wired via ModelProfile.sigs2 on
// 6250/8850/8210. 8850/8210 live camp unobserved (identity-blocked
// registration); 0x80 value by sibling homology + entry-gate cmp#128,
// fail-safe (bytes read 02). See mad2_sigs.c.

// NSM-3D line (8250): third offset variant (serving = base+28, state =
// base+26). Verified single-hit v6.02 @0x22288C (base 0x12F46C); same
// identity-blocked caveat as 8850/8210. Wired via ModelProfile.sigs2.
extern const SigResolve MAD2_SIGS_MMI8250[];
#define MAD2_N_SIGS_MMI8250 2

// ROM6 NSM/NSB serving-lattice overlays.  These are kept per exact model
// profile even where the instruction shape is shared: a miss leaves both RAM
// addresses zero (the profile fallback), so registration-source consumers fail
// closed rather than borrowing a sibling image's cell.
extern const SigResolve MAD2_SIGS_MMI8290[];
#define MAD2_N_SIGS_MMI8290 2
extern const SigResolve MAD2_SIGS_MMI8855[];
#define MAD2_N_SIGS_MMI8855 2
extern const SigResolve MAD2_SIGS_MMI8890[];
#define MAD2_N_SIGS_MMI8890 2

// 3310 camp-publisher overlay (wired via ModelProfile.sigs3 — sigs2 already
// holds the NHM-line table). Resolves the CALL_STATUS base the camp publisher
// block loads, +0x51 = GU2_LOGGED_INTO_NETWORK (== CALL_STATUS+0x0B — same cell,
// the sig extracts the 0x11FCB8 base). Single-hit on v5.79 @0x2E8480 and v6.39
// @0x2E92FC (same base both v6.39 files: the run-canonical FuBu3310 (PPM B) and
// the Nokia-named image); the offset is live-verified on all three images
// (00->01 @~29.5M). Re-verify the offset per new build via RAMWATCH — it is
// table-driven, not code. See mad2_sigs.c.
extern const SigResolve MAD2_SIGS_MMCAMP[];
#define MAD2_N_SIGS_MMCAMP 1

// NPB-1 uses a different value record for the same camp publisher.
extern const SigResolve MAD2_SIGS_3390[];
#define MAD2_N_SIGS_3390 2

// NPB-1BB v4.03 uses a separate serving byte.
extern const SigResolve MAD2_SIGS_3395[];
#define MAD2_N_SIGS_3395 1

// 3330/3350 camp-publisher overlays (wired via ModelProfile.sigs3). Same
// MMCAMP block shape, per-model addends — the CALL_STATUS struct drifts by one
// per model while the record SET is shared (same burst values, shifted):
// 3310 +0x51=01 / 3330 +0x52=01 / 3350 +0x56=01 (publisher bursts at 29.5M /
// 4.8M / 6.0M; 3330 burst fields +0x52=01,+0x55=3E,+0x5B=0B vs 3350
// +0x56=01,+0x59=3E,+0x5F=0B — identical values, +4 struct drift). 3310's cell
// is screen-proven camp-grade (standby renders across its edge); 3330/3350's
// cells ride the same homology (edge-exact screen proof impossible — the MMI
// renders on its own cadence after camp). See mad2_sigs.c.
extern const SigResolve MAD2_SIGS_MMCAMP33[];
#define MAD2_N_SIGS_MMCAMP33 1
extern const SigResolve MAD2_SIGS_MMCAMP35[];
#define MAD2_N_SIGS_MMCAMP35 1

// NHM-2 line (3410): SIM-gate serving writer — `mov r0,#1 ; ldr r1,=<base> ;
// strh r0,[r1]` inside the SIM-gate dispatch region, preceded by the jump-table
// + 0x5DD/0x5F3 literal loads. The strh writes the ODD byte (BE core), so the
// cell is base+1. Single-hit on all four v5.46 images @0x301158 (base 0x17FC36
// → cell 0x17FC37); live 00->01 @~31.2M, holds through 100M. See mad2_sigs.c.
extern const SigResolve MAD2_SIGS_MMI3410[];
#define MAD2_N_SIGS_MMI3410 1

#endif // DCT3_MAD2_SIGS_H
