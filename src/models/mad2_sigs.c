// Shared MAD2 RTOS firmware-address signatures (see mad2_sigs.h). Moved verbatim from
// src/models/3310/profile.c; the per-entry search windows are now 0/0 (model_resolve
// defaults them to each profile's flash region — first-match is unchanged, see header).

#include "models/mad2_sigs.h"

#include <stddef.h>   // offsetof

// disp49 (sim_func) prologue signature → the SIM-gate bypass byte. Locates the
// function regardless of firmware version; the gate byte is the RAM base literal it
// loads (ldr r1,=<base> at +0x0E) + 29.
//   PUSH{lr}; cmp r0,=0x366; beq; cmp r0,=0x367; beq; ldr r1,=<base>; ...
static const uint8_t SIM_PAT[16] = {0xB5,0x00,0x49,0x30,0x42,0x88,0xD0,0x23,
                                    0x49,0x2D,0x42,0x88,0xD0,0x20,0x49,0x20};
static const uint8_t SIM_MSK[16] = {0xFF,0xFF,0xFF,0x00,0xFF,0xFF,0xF8,0x00,
                                    0xFF,0x00,0xFF,0xFF,0xF8,0x00,0xFF,0x00};

// Universal reboot fn prologue (0x2EEBAE on 3310 v5.79). The fn is a noreturn sink: every
// reset path bl's it with a reason in r0. Distinctive opening: it saves the reason to
// r4, calls a notify helper, then dispatches on r4 ∈ {3,4,2} with a tight cmp/beq chain.
//   mov r4,r0; bl ???; cmp r4,#3; beq; cmp r4,#4; beq; cmp r4,#2; bne ???
// SIG_LITERAL piggybacks: at offset 0x30 from the prolog sits `ldr rX, =reboot_reason`.
// The save block lives 0x0C bytes earlier (struct: 12 bytes {saved_LR,SPSR,CPSR} then the
// reason byte) so we sig the same ldr twice — addend 0 for the reason, -0x0C for the save.
static const uint8_t REBOOT_PAT[18] = {
    0x1C,0x04,  0xF0,0x00,0xF8,0x00,  0x2C,0x03,  0xD0,0x00,
    0x2C,0x04,  0xD0,0x00,  0x2C,0x02,  0xD1,0x00
};
static const uint8_t REBOOT_MSK[18] = {
    0xFF,0xFF,  0xF8,0x00,0xF8,0x00,  0xFF,0xFF,  0xFF,0x00,
    0xFF,0xFF,  0xFF,0x00,  0xFF,0xFF,  0xFF,0x00
};

// reboot_fn prologue VARIANT without the early `bl notify` (NSM-2 8850 v5.31):
//   1C04 mov r4,r0 ; 2C03 cmp r4,#3 ; D0xx beq ; 2C04 cmp #4 ; D0xx beq ; 2C02 cmp #2 ; D1xx bne
// The 3310/3410 REBOOT_PAT has a `bl` between mov r4,r0 and the cmp chain; this one does
// not, so it is a separate pattern. The ldr=reboot_reason sits 4 bytes earlier than the
// 3310's (shorter prologue) → lit_off 0x2C instead of 0x30. first-hit-wins keeps the
// 3310/3410 on REBOOT_PAT (this variant doesn't match their bl prologue anyway).
static const uint8_t REBOOT8_PAT[14] = {
    0x1C,0x04,  0x2C,0x03,  0xD0,0x00,  0x2C,0x04,  0xD0,0x00,  0x2C,0x02,  0xD1,0x00
};
static const uint8_t REBOOT8_MSK[14] = {
    0xFF,0xFF,  0xFF,0xFF,  0xFF,0x00,  0xFF,0xFF,  0xFF,0x00,  0xFF,0xFF,  0xFF,0x00
};

// reason-stamp leaf VARIANT (8850): a minimal `49xx ldr r1,=X ; 7008 strb r0,[r1] ; 46F7
// mov pc,lr`. This shape recurs (function tails), so SIG_CODE_VLIT accepts only the match
// whose loaded literal == reboot_reason. lit_off 0 (the ldr is the first insn).
static const uint8_t RSET8_PAT[6] = { 0x49,0x00, 0x70,0x08, 0x46,0xF7 };
static const uint8_t RSET8_MSK[6] = { 0xFF,0x00, 0xFF,0xFF, 0xFF,0xFF };

// ARM fatal-exception handler entry (0x2F0BA4 on 3310 v5.79). The four fatal vectors all
// B here. ARM mode, starts with `ldr r0,=<saved-state-base>` + a distinctive save+mode-flip:
//   E59F00xx ; ldr r0,=save  | E1A0100E ; mov r1,lr | E14F2000 ; mrs r2,spsr
//   E10F3000 ; mrs r3,cpsr   | E880000E ; stmia r0,{r1-r3} | E28F0001 ; add r0,pc,#1
//   E12FFF10 ; bx r0  (-> Thumb). SIG_CODE: the match offset IS the address.
static const uint8_t FATAL_PAT[28] = {
    0xE5,0x9F,0x00,0x00,  0xE1,0xA0,0x10,0x0E,
    0xE1,0x4F,0x20,0x00,  0xE1,0x0F,0x30,0x00,
    0xE8,0x80,0x00,0x0E,  0xE2,0x8F,0x00,0x01,
    0xE1,0x2F,0xFF,0x10,
};
static const uint8_t FATAL_MSK[28] = {
    0xFF,0xFF,0x00,0x00,  0xFF,0xFF,0xFF,0xFF,
    0xFF,0xFF,0xFF,0xFF,  0xFF,0xFF,0xFF,0xFF,
    0xFF,0xFF,0xFF,0xFF,  0xFF,0xFF,0xFF,0xFF,
    0xFF,0xFF,0xFF,0xFF,
};

// Generic assertion logger entry (0x2EDD4A on 3310 v5.79). Prologue: push lr + 1-word slot
// + strh r1 + a 3-way cmp/beq chain against three special codes (rest fall through):
//   B500 push{lr}; B081 sub sp,#4; 466A mov r2,sp; 8011 strh r1,[r2];
//   49xx ldr r1,=0x5C12; 4288 cmp r0,r1; D0xx beq; (x3 against 0x5C12/0x5C0F/0x5C13)
static const uint8_t ASSERT_PAT[22] = {
    0xB5,0x00, 0xB0,0x81, 0x46,0x6A, 0x80,0x11,
    0x49,0x00, 0x42,0x88, 0xD0,0x00,
    0x49,0x00, 0x42,0x88, 0xD0,0x00,
    0x49,0x00,
};
static const uint8_t ASSERT_MSK[22] = {
    0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF,
    0xFF,0x00, 0xFF,0xFF, 0xFF,0x00,
    0xFF,0x00, 0xFF,0xFF, 0xFF,0x00,
    0xFF,0x00,
};

// Reason-byte setter (0x2E0ED8 on 3310 v5.79). ldr r1,=reason; strb r0,[r1]; bx lr — the
// 3-byte body matches ~15 setters, so the sig extends through the adjacent boot-state
// classifier's opener (state read + cmp chain against {1,6,11,104}):
//   49xx ldr r1,=reason; 7008 strb r0,[r1]; 46F7 mov pc,lr;
//   2x00 mov rA,#0; 4xxx ldr rB,=state; 78xx ldrb rB,[rB]; 2x01 cmp rB,#1
// The trailing classifier's register allocation drifts between builds (3310 v5.79 uses
// r1/r0; 3410 v5.46 swaps to r0/r1), so the rd/rn bits are wildcarded (0xF8 on the
// mov/ldr/cmp opcodes, 0x80 on the ldrb offset byte). Resolves 3310 0x2E0ED8 + 3410
// 0x3B3D9A, each uniquely.
static const uint8_t REASON_SETTER_PAT[14] = {
    0x49,0x00, 0x70,0x08, 0x46,0xF7,
    0x20,0x00, 0x48,0x00, 0x78,0x00, 0x28,0x01,
};
static const uint8_t REASON_SETTER_MSK[14] = {
    0xFF,0x00, 0xFF,0xFF, 0xFF,0xFF,
    0xF8,0xFF, 0xF8,0x00, 0xFF,0x80, 0xF8,0xFF,
};

// Heap allocation-failure / block-retry PC (0x299B26 on 3310 v5.79). On NULL from the heap
// core the blocking allocator branches here: zero a flag, strb busy-state, park on a memory
// semaphore, restore state, retry. SIG_CODE anchored AT the fail block:
//   4648 mov r0,r9; 7006 strb r6,[r0]; 4640 mov r0,r8; 7328 strb r0,[r5,#12];
//   F0..F8.. bl <sema>; 732F strb r7,[r5,#12]; 1C20 mov r0,r4; F0..F8.. bl <heap>;
//   2800 cmp r0,#0; D0.. beq <fail>
static const uint8_t MALLOC_FAIL_PAT[24] = {
    0x46,0x48, 0x70,0x06, 0x46,0x40, 0x73,0x28,
    0xF0,0x00,0xF8,0x00,  0x73,0x2F, 0x1C,0x20,
    0xF0,0x00,0xF8,0x00,  0x28,0x00, 0xD0,0x00,
};
static const uint8_t MALLOC_FAIL_MSK[24] = {
    0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF,
    0xF8,0x00,0xF8,0x00,  0xFF,0xFF, 0xFF,0xFF,
    0xF8,0x00,0xF8,0x00,  0xFF,0xFF, 0xFF,0x00,
};

// Task-14 readiness STATE_FANOUT entry (0x265588 on 3310 v5.79). Loads the task-14 state
// base (ldr r4,=base; state = [base+9]) and the per-state status table (ldr r6,=status).
// Both are what the DSP keep-alive READS to gate the 0xE4 cancel.
//   B5F0 push{r4-r7,lr}; 4641 mov r1,r8; B402 push{r1}; 4680 mov r8,r0;
//   4Cxx ldr r4,=state_base; 7A60 ldrb r0,[r4,#9]; 2158 mov r1,#88; 4341 mul r1,r0;
//   4Axx ldr r2,=struct_base; 1855 add r5,r2,r1; 4Exx ldr r6,=status_base
static const uint8_t STATE_FANOUT_PAT[22] = {
    0xB5,0xF0, 0x46,0x41, 0xB4,0x02, 0x46,0x80,
    0x4C,0x00, 0x7A,0x60, 0x21,0x58, 0x43,0x41,
    0x4A,0x00, 0x18,0x55, 0x4E,0x00,
};
static const uint8_t STATE_FANOUT_MSK[22] = {
    0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF,
    0xFF,0x00, 0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF,
    0xFF,0x00, 0xFF,0xFF, 0xFF,0x00,
};

// 3410 v5.46 STATE_FANOUT variant (0x2871C8). SAME readiness dispatcher (state*88
// struct stride, status table indexed, cmp #17 jump table) as the 3310 entry above,
// but a different prologue and state-byte offset, so the 22-byte pattern misses:
//   3310: B5F0 4641 B402 4680 (saves r8) ; ldrb r0,[r4,#9]
//   3410: B5F0 B081 1C07      (push;sub sp,#4;mov r7,r0) ; ldrb r0,[r4,#2]
//   B5F0 push{r4-r7,lr}; B081 sub sp,#4; 1C07 mov r7,r0;
//   4Cxx ldr r4,=state_base; 78A0 ldrb r0,[r4,#2]; 2158 mov r1,#88; 4341 mul r1,r0;
//   4Axx ldr r2,=struct_base; 1855 add r5,r2,r1; 4Exx ldr r6,=status_base
// → task14_state = state_base(0x121A38)+2 = 0x121A3A ; task14_status = 0x121DD4.
static const uint8_t STATE_FANOUT2_PAT[20] = {
    0xB5,0xF0, 0xB0,0x81, 0x1C,0x07, 0x4C,0x00,
    0x78,0xA0, 0x21,0x58, 0x43,0x41, 0x4A,0x00,
    0x18,0x55, 0x4E,0x00,
};
static const uint8_t STATE_FANOUT2_MSK[20] = {
    0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF, 0xFF,0x00,
    0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF, 0xFF,0x00,
    0xFF,0xFF, 0xFF,0x00,
};

// --- 5210 per-build gate writers (overlay table MAD2_SIGS_5210, ModelProfile.sigs2) ---
//
// VERDICT writer prologue (5210 v5.40 @0x25D274 / v5.22 @0x25D268). The MMI-ready/self-test
// verdict byte = base 0x17FD7C + 0x69 (the 0x69 offset is the 3310/3410/8850 invariant). The
// fn sets `mov r6,#0x69 ; ldr r5,=<base> ; mov r0,r5 ; mov r1,#imm` — sig the ldr (lit_off 2)
// and add 0x69. Unique single hit across every 5210 build (and the wider DCT3 family it
// resolves correctly: 7110→0x17FE15, 8250→0x13FDD9, ... — hence family-wide-safe but kept
// 5210-scoped because dsp_uploaded below is NOT).
static const uint8_t VERDICT5_PAT[8] = { 0x26,0x69, 0x4D,0x00, 0x1C,0x28, 0x21,0x00 };
static const uint8_t VERDICT5_MSK[8] = { 0xFF,0xFF, 0xFF,0x00, 0xFF,0xFF, 0xFF,0x00 };

// DSP_UPLOADED setter (5210 v5.40 @0x345E1C / v5.22 @0x345D7C). The DSP-ready ISR's sticky
// gate byte: `mov r0,#16 ; strb r0,[r5,#9] ; ldr r4,=<gate> ; mov r9,r5 ; ldrb r0,[r4] ; cmp
// r0,#0`. Sig the ldr (lit_off 4), addend 0. The drifting value this resolves: v5.13=0x13A8EC,
// v5.18-22=0x13B150, v5.25-40=0x13B528 — the constant 0x13B528 fallback only fit v5.25+, which
// is why a v5.22 dump stalled pre-MMI. Distinctive 12-byte shape, unique per 5210 build.
static const uint8_t DSPUP5_PAT[12] = { 0x20,0x10, 0x72,0x68, 0x4C,0x00, 0x46,0xA9, 0x78,0x20, 0x28,0x00 };
static const uint8_t DSPUP5_MSK[12] = { 0xFF,0xFF, 0xFF,0xFF, 0xFF,0x00, 0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF };

// --- 3310/NHM-5 per-build gate sites (overlay table MAD2_SIGS_3310, ModelProfile.sigs2) ---
//
// Same job as the 5210 overlay below, but for the NHM-5 (3310) build line. The 5210's
// VERDICT5/DSPUP5 writer shapes DO NOT occur in the 3310 firmware (verified: they fall back
// to the profile constant on every 3310 build), so the 3310 line needs its own anchors.
// Both resolve UNIQUELY and correctly on v5.79 + v6.39 + a community v5.57 mod — and each
// build genuinely places these RAM cells differently (dsp_uploaded: v5.79=0x11038C,
// v6.39=0x11079C, v5.57=0x110360), which is exactly why a single hardcoded constant was
// silently wrong off-v5.79.
//
// VERDICT site (3310 v5.79 @0x241276): the self-test verdict-byte bit3 gate —
//   `4D.. ldr r5,=verdict ; 7828 ldrb r0,[r5] ; 08C0 lsr r0,#3 ; D3.. bcc ; 201B mov r0,#27`.
// The verdict byte IS the loaded literal (lit_off 0, addend 0). r5/r0 + the #3 shift + the
// mov #27 follow-on make it a single hit family-line-wide; the bcc displacement is wildcarded.
static const uint8_t VERDICT3_PAT[10] = { 0x4D,0x00, 0x78,0x28, 0x08,0xC0, 0xD3,0x00, 0x20,0x1B };
static const uint8_t VERDICT3_MSK[10] = { 0xFF,0x00, 0xFF,0xFF, 0xFF,0xFF, 0xFF,0x00, 0xFF,0xFF };

// DSP_UPLOADED site (3310 v5.79 @0x2BAF82): the upload-complete flag STRUCT initializer.
// `48.. ldr r0,=dsp_uploaded ; 2101 mov #1 ; 03C9 lsl #15 ; 8041 strh[r0,#2] ; 2109 mov #9 ;
//  0309 lsl #12 ; 8081 strh[r0,#4] ; 2104 mov #4 ; 81C1 strh[r0,#14]`. The `#1<<15, #9<<12,
// #4` constant payload is highly distinctive (single hit per build); the loaded literal is the
// flag base the gate reads (lit_off 0, addend 0). Only the ldr's pool-offset byte is wildcarded.
static const uint8_t DSPUP3_PAT[18] = { 0x48,0x00, 0x21,0x01, 0x03,0xC9, 0x80,0x41, 0x21,0x09,
                                        0x03,0x09, 0x80,0x81, 0x21,0x04, 0x81,0xC1 };
static const uint8_t DSPUP3_MSK[18] = { 0xF8,0x00, 0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF,
                                        0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF };

// MMI message poster (send_message): `lsl r0,#16; stmdb sp!,{r0-r3}; stmdb sp!,{r4,r5,r7,lr};
// add r7,sp,#16`. The shift-msgid-into-high-half + 4-arg shadow-save + push is a distinctive,
// build-invariant prologue — verified UNIQUE on 3310 v5.79 (0x2E8A1A), 3410 v5.46 (0x39FF9C),
// 8850 v5.31 (0x301564). Fully fixed bytes (no operand drift in the prologue).
static const uint8_t MMI_SEND_PAT[8] = { 0x04,0x00, 0xB4,0x0F, 0xB5,0xB0, 0xAF,0x04 };
static const uint8_t MMI_SEND_MSK[8] = { 0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF };

// MM LU-complete registered-flag writer (NHM-5/NHM-6 line): the ldr at the match
// start loads the MMI base; the flag store lands at base+0x73 (`mov r0,#115 ;
// mov r1,#1 ; strb r1,[r0,r4]`). Both bl targets and both ldr pool offsets are
// wildcarded; the 114/2 + 116/117/115/#1 store run is fixed (42 bytes, 32 fixed).
// Verified single-hit: 3310 v5.79 @0x2A487C (base 0x11FEAC → 0x11FF1F), v6.39
// @0x2A55A8 (same cells), 3330 v4.50 @0x2C080C (→ 0x13FE63), v4.16 @0x2C05C0
// (same cells), 3350 v5.22 @0x2C85CE (base 0x13FDF8 → 0x13FE6B, both images).
// Clean miss on 5210/3410/8850/5110/6110 (different shape).
static const uint8_t MMFLAG_PAT[42] = { 0x4C,0x00, 0x20,0x72, 0x21,0x02, 0x55,0x01,
                                        0x00,0x00,0x00,0x00, 0x20,0x1B, 0x21,0xFF,
                                        0x31,0xF6, 0x00,0x00,0x00,0x00, 0x20,0x00,
                                        0x49,0x00, 0x70,0x08, 0x21,0x74, 0x55,0x08,
                                        0x21,0x75, 0x55,0x08, 0x20,0x73, 0x21,0x01,
                                        0x55,0x01 };
static const uint8_t MMFLAG_MSK[42] = { 0xFF,0x00, 0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF,
                                        0x00,0x00,0x00,0x00, 0xFF,0xFF, 0xFF,0xFF,
                                        0xFF,0xFF, 0x00,0x00,0x00,0x00, 0xFF,0xFF,
                                        0xFF,0x00, 0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF,
                                        0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF,
                                        0xFF,0xFF };

// FAID (Flash Authenticity ID) boot-gate check. The Security-code prompt's
// upstream compare is stable across the verified MAD2 builds; only branch,
// literal and call operands drift. Register-drifted variants are kept in
// model-specific overlays so a miss fails closed.
static const uint8_t FAID_PAT[38] = {
    0xB5,0x70, 0xB0,0x84,
    0x46,0x68, 0xF0,0x00,0xF8,0x00, 0x46,0x68, 0x21,0x10,
    0xF0,0x00,0xF8,0x00, 0x48,0x00, 0x78,0x31, 0x18,0x08,
    0x04,0x00, 0x0C,0x00, 0x48,0x00, 0x88,0x09, 0x42,0x81,
    0xD0,0x00, 0x25,0x01
};
static const uint8_t FAID_MSK[38] = {
    0xFF,0xFF, 0xFF,0xFF,
    0xFF,0xFF, 0xF8,0x00,0xF8,0x00, 0xFF,0xFF, 0xFF,0xFF,
    0xF8,0x00,0xF8,0x00, 0xF8,0x00, 0xFF,0xFF, 0xFF,0xFF,
    0xFF,0xFF, 0xFF,0xFF, 0xF8,0x00, 0xFF,0xFF, 0xFF,0xFF,
    0xFF,0x00, 0xFF,0xFF
};

// lo/hi = 0,0 → model_resolve() uses [flash_base, flash_base+flash_size) per profile.
const SigResolve MAD2_SIGS[] = {
    { "sim_gate", offsetof(FwAddrs, sim_gate),
      { SIG_LITERAL, SIM_PAT, SIM_MSK, 16, /*lit_off*/0x0E, /*addend*/29, 0, 0 } },
    { "reboot_fn", offsetof(FwAddrs, reboot_fn),
      { SIG_CODE, REBOOT_PAT, REBOOT_MSK, 18, 0, 0, 0, 0 } },
    { "reboot_reason", offsetof(FwAddrs, reboot_reason),
      { SIG_LITERAL, REBOOT_PAT, REBOOT_MSK, 18, /*lit_off*/0x30, /*addend*/0, 0, 0 } },
    { "reboot_save", offsetof(FwAddrs, reboot_save),
      { SIG_LITERAL, REBOOT_PAT, REBOOT_MSK, 18, /*lit_off*/0x30, /*addend*/-0x0C, 0, 0 } },
    { "fatal_handler", offsetof(FwAddrs, fatal_handler),
      { SIG_CODE, FATAL_PAT, FATAL_MSK, 28, 0, 0, 0, 0 } },
    { "assert_log", offsetof(FwAddrs, assert_log),
      { SIG_CODE, ASSERT_PAT, ASSERT_MSK, 22, 0, 0, 0, 0 } },
    { "reason_setter", offsetof(FwAddrs, reason_setter),
      { SIG_CODE, REASON_SETTER_PAT, REASON_SETTER_MSK, 14, 0, 0, 0, 0 } },
    { "malloc_fail", offsetof(FwAddrs, malloc_fail),
      { SIG_CODE, MALLOC_FAIL_PAT, MALLOC_FAIL_MSK, 24, 0, 0, 0, 0 } },
    { "task14_state", offsetof(FwAddrs, task14_state),
      { SIG_LITERAL, STATE_FANOUT_PAT, STATE_FANOUT_MSK, 22, /*lit_off*/0x08, /*addend*/9, 0, 0 } },
    { "task14_status", offsetof(FwAddrs, task14_status),
      { SIG_LITERAL, STATE_FANOUT_PAT, STATE_FANOUT_MSK, 22, /*lit_off*/0x14, /*addend*/0, 0, 0 } },
    // --- prologue-variant fallbacks (NSM-2 8850 etc.): only fire when the primary
    //     pattern above missed (model_resolve is first-hit-wins per field). ---
    { "reboot_fn", offsetof(FwAddrs, reboot_fn),
      { SIG_CODE, REBOOT8_PAT, REBOOT8_MSK, 14, 0, 0, 0, 0 } },
    { "reboot_reason", offsetof(FwAddrs, reboot_reason),
      { SIG_LITERAL, REBOOT8_PAT, REBOOT8_MSK, 14, /*lit_off*/0x2C, /*addend*/0, 0, 0 } },
    { "reboot_save", offsetof(FwAddrs, reboot_save),
      { SIG_LITERAL, REBOOT8_PAT, REBOOT8_MSK, 14, /*lit_off*/0x2C, /*addend*/-0x0C, 0, 0 } },
    // reason_setter VLIT must come AFTER reboot_reason (verifies against it).
    { "reason_setter", offsetof(FwAddrs, reason_setter),
      { SIG_CODE_VLIT, RSET8_PAT, RSET8_MSK, 6, /*lit_off*/0, 0, 0, 0, offsetof(FwAddrs, reboot_reason) } },
    // task14 STATE_FANOUT variant (3410 v5.46 prologue): only fires when the primary
    // 22-byte pattern above missed. ldr r4,=state_base at byte 6 (+2 = state byte);
    // ldr r6,=status_base at byte 18.
    { "task14_state", offsetof(FwAddrs, task14_state),
      { SIG_LITERAL, STATE_FANOUT2_PAT, STATE_FANOUT2_MSK, 20, /*lit_off*/6, /*addend*/2, 0, 0 } },
    { "task14_status", offsetof(FwAddrs, task14_status),
      { SIG_LITERAL, STATE_FANOUT2_PAT, STATE_FANOUT2_MSK, 20, /*lit_off*/18, /*addend*/0, 0, 0 } },
    // MMI message poster — SIG_CODE (match offset IS the fn entry). Diagnostic-only
    // (SENDLOG monitor); not boot-critical, so a miss on an untested build is harmless.
    { "mmi_send", offsetof(FwAddrs, mmi_send),
      { SIG_CODE, MMI_SEND_PAT, MMI_SEND_MSK, 8, 0, 0, 0, 0 } },
    { "faid_check", offsetof(FwAddrs, faid_check),
      { SIG_CODE, FAID_PAT, FAID_MSK, 38, 0, 0, 0, 0 } },
    { "faid_expected", offsetof(FwAddrs, faid_expected),
      { SIG_LITERAL, FAID_PAT, FAID_MSK, 38, 28, 0, 0, 0 } },
    { "faid_addend", offsetof(FwAddrs, faid_addend),
      { SIG_LITERAL, FAID_PAT, FAID_MSK, 38, 18, 0, 0, 0 } },
};
// Build-time guard: the MAD2_N_SIGS macro (mad2_sigs.h) must match the table length.
// (Portable C99 static assert via a negative array size on mismatch.)
typedef char mad2_n_sigs_check[(sizeof(MAD2_SIGS) / sizeof(MAD2_SIGS[0]) == MAD2_N_SIGS) ? 1 : -1];

// NAM-2 2100's register-drifted FAID check. Keep this overlay model-specific:
// the common table must not resolve a similarly shaped FAID-off build.
static const uint8_t FAID2100_PAT[38] = {
    0xB5,0x70, 0xB0,0x84, 0x46,0x68, 0xF7,0xE3,0xF8,0x30, 0x46,0x68, 0x21,0x10,
    0xF7,0xF2,0xFC,0x3E, 0x4D,0x60, 0x88,0x29, 0x18,0x08,
    0x04,0x00, 0x0C,0x00, 0x49,0x60, 0x88,0x09, 0x42,0x81,
    0xD0,0x01, 0x20,0x01
};
static const uint8_t FAID2100_MSK[38] = {
    0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF, 0xF8,0x00,0xF8,0x00, 0xFF,0xFF, 0xFF,0xFF,
    0xF8,0x00,0xF8,0x00, 0xFF,0x00, 0xFF,0xFF, 0xFF,0xFF,
    0xFF,0xFF, 0xFF,0xFF, 0xFF,0x00, 0xFF,0xFF, 0xFF,0xFF,
    0xFF,0x00, 0xFF,0xFF
};
const SigResolve MAD2_SIGS_2100[] = {
    { "faid_check", offsetof(FwAddrs, faid_check),
      { SIG_CODE, FAID2100_PAT, FAID2100_MSK, 38, 0, 0, 0, 0 } },
    { "faid_expected", offsetof(FwAddrs, faid_expected),
      { SIG_LITERAL, FAID2100_PAT, FAID2100_MSK, 38, 28, 0, 0, 0 } },
    { "faid_addend", offsetof(FwAddrs, faid_addend),
      { SIG_LITERAL, FAID2100_PAT, FAID2100_MSK, 38, 18, 0, 0, 0 } },
};
typedef char mad2_n_sigs_2100_check[(sizeof(MAD2_SIGS_2100) / sizeof(MAD2_SIGS_2100[0]) == MAD2_N_SIGS_2100) ? 1 : -1];

// 5210 overlay (ModelProfile.sigs2): the two per-build gate writers above. Layered on top
// of MAD2_SIGS so the 5210 self-heals verdict + dsp_uploaded for any build in its line,
// without forcing those resolutions onto the rest of the family. See mad2_sigs.h.
const SigResolve MAD2_SIGS_5210[] = {
    { "verdict", offsetof(FwAddrs, verdict),
      { SIG_LITERAL, VERDICT5_PAT, VERDICT5_MSK, 8, /*lit_off*/2, /*addend*/0x69, 0, 0 } },
    { "dsp_uploaded", offsetof(FwAddrs, dsp_uploaded),
      { SIG_LITERAL, DSPUP5_PAT, DSPUP5_MSK, 12, /*lit_off*/4, /*addend*/0, 0, 0 } },
};
typedef char mad2_n_sigs_5210_check[(sizeof(MAD2_SIGS_5210) / sizeof(MAD2_SIGS_5210[0]) == MAD2_N_SIGS_5210) ? 1 : -1];

// 3310/NHM-5 overlay (ModelProfile.sigs2): self-heals verdict + dsp_uploaded for any build in
// the 3310 line, so neither is a per-version hardcode. On v5.79 both resolve to the existing
// profile constants (0x11FF15 / 0x11038C) → byte-identical boot; on v6.39 / v5.57 they resolve
// to that build's true cells. See mad2_sigs.h.
const SigResolve MAD2_SIGS_3310[] = {
    { "verdict", offsetof(FwAddrs, verdict),
      { SIG_LITERAL, VERDICT3_PAT, VERDICT3_MSK, 10, /*lit_off*/0, /*addend*/0, 0, 0 } },
    { "dsp_uploaded", offsetof(FwAddrs, dsp_uploaded),
      { SIG_LITERAL, DSPUP3_PAT, DSPUP3_MSK, 18, /*lit_off*/0, /*addend*/0, 0, 0 } },
    // MM LU-complete registered flag (mmi_serving_state, MMFLAG shape above):
    // the ldr at the match start loads the MMI base; the flag store lands at
    // base+0x73. Kept in this NHM-LINE table (not shared MAD2_SIGS) per the
    // VERDICT5 precedent: the shape is line-specific, and a shared entry would
    // risk resolving a wrong cell on an untested build. Expected value is
    // per-profile mmi_serving_value (= 1 here, not 0x80).
    { "mmi_serving_state", offsetof(FwAddrs, mmi_serving_state),
      { SIG_LITERAL, MMFLAG_PAT, MMFLAG_MSK, 42, /*lit_off*/0, /*addend*/0x73, 0, 0 } },
};
typedef char mad2_n_sigs_3310_check[(sizeof(MAD2_SIGS_3310) / sizeof(MAD2_SIGS_3310[0]) == MAD2_N_SIGS_3310) ? 1 : -1];

// MMI struct-base shape (NSE-1/NSE-3 MMI core): the serving-publish head —
//   `4C.. ldr r4,=mmi_base ; 204C mov r0,#76 ; 1900 add r0,r4 ; 214C mov r1,#76 ;
//    5D0A ldrb r2,[r1,r4] ; 4669 mov r1,sp ; 7809 ldrb r1,[r1] ; 4291 cmp r1,r2`.
// The #76/#76 indexed-compare head is the distinctive part (single hit per build);
// only the ldr's pool-offset byte is wildcarded. lit_off 0 = the ldr itself.
//   5110 v5.30: @0x21FF68 → base 0x109B60 (serving +29 = 0x109B7D, state +39 = 0x109B87).
//   6110 v5.48: @0x218A1E → base 0x10AAB4 (serving +28 = 0x10AAD0, RAM-confirmed).
static const uint8_t MMI_BASE_PAT[16] = { 0x4C,0x00, 0x20,0x4C, 0x19,0x00, 0x21,0x4C,
                                          0x5D,0x0A, 0x46,0x69, 0x78,0x09, 0x42,0x91 };
static const uint8_t MMI_BASE_MSK[16] = { 0xFF,0x00, 0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF,
                                          0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF };

// NSE MMI serving lattice (serving = base+29, state = base+39). Wired by the
// NSE-1 (5110: base 0x109B60) and NSE-6 (8810: base 0x11F2F8) profiles — same
// shape, same addends (8810 serving 02->80 @0x218EE4, step 53,349,336; state
// 28->13->2D->22 progression). NSE-3 (6110) drifts by one and keeps its own table.
const SigResolve MAD2_SIGS_MMI_NSE[] = {
    { "mmi_serving_state", offsetof(FwAddrs, mmi_serving_state),
      { SIG_LITERAL, MMI_BASE_PAT, MMI_BASE_MSK, 16, /*lit_off*/0, /*addend*/29, 0, 0 } },
    { "mmi_state", offsetof(FwAddrs, mmi_state),
      { SIG_LITERAL, MMI_BASE_PAT, MMI_BASE_MSK, 16, /*lit_off*/0, /*addend*/39, 0, 0 } },
};
typedef char mad2_n_sigs_mmi_nse_check[(sizeof(MAD2_SIGS_MMI_NSE) / sizeof(MAD2_SIGS_MMI_NSE[0]) == MAD2_N_SIGS_MMI_NSE) ? 1 : -1];

// NSE-3 line overlay (6110): serving = base+28. No state entry (unlocated).
const SigResolve MAD2_SIGS_MMI61[] = {
    { "mmi_serving_state", offsetof(FwAddrs, mmi_serving_state),
      { SIG_LITERAL, MMI_BASE_PAT, MMI_BASE_MSK, 16, /*lit_off*/0, /*addend*/28, 0, 0 } },
};
typedef char mad2_n_sigs_mmi61_check[(sizeof(MAD2_SIGS_MMI61) / sizeof(MAD2_SIGS_MMI61[0]) == MAD2_N_SIGS_MMI61) ? 1 : -1];

// NSK-line MMI struct-base shape: the same serving-publish head with the
// indexed-compare immediates packed four tighter (`2048 mov r0,#72 ;
// 2148 mov r1,#72`, vs #76 on NSE-1/NSE-3) and the 0x80 publish at +25.
//   5130 NSK-1 v5.30: @0x221EC6 → base 0x10A8E0 (serving +25 = 0x10A8F9).
//   6130 NSK-3 v5.61: @0x21B4A6 → base 0x10ADE0 (serving +25 = 0x10ADF9).
// Both unique single-hits (87% fuzzy of the 5110 v5.30 head @0x21FF68),
// same bl-twin + mov #128 / strb tail. No state entry (unlocated — same gap
// as NSE-3's MMI61).
static const uint8_t MMI_NSK_PAT[16] = { 0x4C,0x00, 0x20,0x48, 0x19,0x00, 0x21,0x48,
                                         0x5D,0x0A, 0x46,0x69, 0x78,0x09, 0x42,0x91 };
static const uint8_t MMI_NSK_MSK[16] = { 0xFF,0x00, 0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF,
                                         0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF };
const SigResolve MAD2_SIGS_MMI_NSK[] = {
    { "mmi_serving_state", offsetof(FwAddrs, mmi_serving_state),
      { SIG_LITERAL, MMI_NSK_PAT, MMI_NSK_MSK, 16, /*lit_off*/0, /*addend*/25, 0, 0 } },
};
typedef char mad2_n_sigs_mmi_nsk_check[(sizeof(MAD2_SIGS_MMI_NSK) / sizeof(MAD2_SIGS_MMI_NSK[0]) == MAD2_N_SIGS_MMI_NSK) ? 1 : -1];

#ifdef DCT3_NME3
// NME-3 5.13 A has the same indexed comparison as NSK. Its
// NME_MMI_SERVING_PUBLISH tail stores the serving byte at base + 26.
const SigResolve MAD2_SIGS_MMI_NME[] = {
    { "mmi_serving_state", offsetof(FwAddrs, mmi_serving_state),
      { SIG_LITERAL, MMI_NSK_PAT, MMI_NSK_MSK, 16, 0, 26, 0, 0 } },
};
_Static_assert(sizeof MAD2_SIGS_MMI_NME / sizeof MAD2_SIGS_MMI_NME[0] ==
               MAD2_N_SIGS_MMI_NME, "NME-3 MMI signature count");
#endif

// NSB-line MMI serving latch (6190 NSB-3 v6.13 @0x21B880, cell 0x10AE26).
// The old base+28 lattice (0x1089E0 via the ORR-0x80 tail @0x210846) never
// fires live headless (reads 0x40 camped and searching); the true register
// latch is the display-struct byte 0x10AE26 (struct base 0x10AE0C +0x1A),
// written by an ACTIVE `ldr r0,=cell; mov r1,#0x80; strb r1,[r0]` store and
// read back by three `ldrb; cmp #0x80; bne` show-iff-!=0x80 sites. RAMWATCH
// 00->0D->02 staging plus 02->80 @49.5M with BTS COMPLETE + hold to 80M.
// Pattern anchors the store tail (self-scan UNIQUE on v6.13). Only the ldr
// pool-offset byte, branch displacements and bl targets are wildcarded; the
// mov #0x80 / strb / add-sp / pop register bytes are build-stable.
// lit_off 12 = the cell ldr; addend 0 (the pool holds the absolute cell).
static const uint8_t MMI6190_PAT[22] = { 0xD1,0x02, 0xF0,0x98, 0xFF,0x6D, 0xE0,0x01,
                                         0xF0,0x98, 0xFF,0x60, 0x48,0x50, 0x21,0x80,
                                         0x70,0x01, 0xB0,0x01, 0xBD,0x00 };
static const uint8_t MMI6190_MSK[22] = { 0xFF,0x00, 0xF8,0x00, 0xF8,0x00, 0xFF,0x00,
                                         0xF8,0x00, 0xF8,0x00, 0xFF,0x00, 0xFF,0xFF,
                                         0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF };
const SigResolve MAD2_SIGS_MMI6190[] = {
    { "mmi_serving_state", offsetof(FwAddrs, mmi_serving_state),
      { SIG_LITERAL, MMI6190_PAT, MMI6190_MSK, 22, /*lit_off*/12, /*addend*/0, 0, 0 } },
};
typedef char mad2_n_sigs_mmi6190_check[(sizeof(MAD2_SIGS_MMI6190) / sizeof(MAD2_SIGS_MMI6190[0]) == MAD2_N_SIGS_MMI6190) ? 1 : -1];

// MMI_BASE #N-head prologue table (shared): `4C.. ldr r4,=base ; 20.. mov #N ;
// 1900 add ; 21.. mov #N ; 5D0A ...`. The two mov immediates (#84 on the 6150,
// #80 on the 3210/7110) are wildcarded — only the shape is matched. Verified
// single-hit per image: 6150 v5.23 @0x21CE34 (base 0x10FF08), 3210 v6.00
// @0x222318 (base 0x10FCA8), 7110 v5.01 @0x2D8D0C (base 0x161F10). Serving =
// base+30, state = base+29 on all three (same writer tail: strb +30, reader
// +29). Wired via ModelProfile.sigs2 on 6150/3210/7110. See mad2_sigs.h.
static const uint8_t MMINHEAD_PAT[16] = { 0x4C,0x00, 0x20,0x00, 0x19,0x00, 0x21,0x00,
                                          0x5D,0x0A, 0x46,0x69, 0x78,0x09, 0x42,0x91 };
static const uint8_t MMINHEAD_MSK[16] = { 0xFF,0x00, 0xFF,0x00, 0xFF,0xFF, 0xFF,0x00,
                                          0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF };
const SigResolve MAD2_SIGS_MMI_BASE[] = {
    { "mmi_serving_state", offsetof(FwAddrs, mmi_serving_state),
      { SIG_LITERAL, MMINHEAD_PAT, MMINHEAD_MSK, 16, /*lit_off*/0, /*addend*/30, 0, 0 } },
    { "mmi_state", offsetof(FwAddrs, mmi_state),
      { SIG_LITERAL, MMINHEAD_PAT, MMINHEAD_MSK, 16, /*lit_off*/0, /*addend*/29, 0, 0 } },
};
typedef char mad2_n_sigs_mmi_base_check[(sizeof(MAD2_SIGS_MMI_BASE) / sizeof(MAD2_SIGS_MMI_BASE[0]) == MAD2_N_SIGS_MMI_BASE) ? 1 : -1];

// NSM-5 overlay (5210): serving-lattice prologue (push; ldr r4,=base;
// +30==0x80 gate; +28==1 gate). ldr pool offset + branch displacements
// wildcarded (10 fixed bytes). Verified single-hit v5.40 @0x24DDB8.
static const uint8_t MMI52_PAT[16] = { 0xB5,0x10, 0x4C,0x00, 0x7F,0xA0, 0x28,0x80,
                                       0xD1,0x00, 0x7F,0x20, 0x28,0x01, 0xD1,0x00 };
static const uint8_t MMI52_MSK[16] = { 0xFF,0xFF, 0xFF,0x00, 0xFF,0xFF, 0xFF,0xFF,
                                       0xFF,0x00, 0xFF,0xFF, 0xFF,0xFF, 0xFF,0x00 };
const SigResolve MAD2_SIGS_MMI5210[] = {
    { "mmi_serving_state", offsetof(FwAddrs, mmi_serving_state),
      { SIG_LITERAL, MMI52_PAT, MMI52_MSK, 16, /*lit_off*/2, /*addend*/30, 0, 0 } },
    { "mmi_state", offsetof(FwAddrs, mmi_state),
      { SIG_LITERAL, MMI52_PAT, MMI52_MSK, 16, /*lit_off*/2, /*addend*/28, 0, 0 } },
};
typedef char mad2_n_sigs_mmi5210_check[(sizeof(MAD2_SIGS_MMI5210) / sizeof(MAD2_SIGS_MMI5210[0]) == MAD2_N_SIGS_MMI5210) ? 1 : -1];

// NHM-3 overlay (6250): same serving-lattice logic drifted by one
// (gate readers +27/+29, clear +27, publish +29 — vs +28/+30 on the
// 5210/6210). Verified single-hit v5.00 @0x2E4130 (base 0x16E17C);
// +29 reads 0x80 with SIM (0x02 without), +27 reads 00/01; writer
// @0x2E415E fires camp-grade @37.1M + @45.5M behind the PLMN-carrying
// op=0x80 MDI receive. Wired via ModelProfile.sigs2. See mad2_sigs.h.
static const uint8_t MMI50_PAT[16] = { 0xB5,0x10, 0x4C,0x00, 0x7F,0x60, 0x28,0x80,
                                       0xD1,0x00, 0x7E,0xE0, 0x28,0x01, 0xD1,0x00 };
static const uint8_t MMI50_MSK[16] = { 0xFF,0xFF, 0xFF,0x00, 0xFF,0xFF, 0xFF,0xFF,
                                       0xFF,0x00, 0xFF,0xFF, 0xFF,0xFF, 0xFF,0x00 };
const SigResolve MAD2_SIGS_MMI6250[] = {
    { "mmi_serving_state", offsetof(FwAddrs, mmi_serving_state),
      { SIG_LITERAL, MMI50_PAT, MMI50_MSK, 16, /*lit_off*/2, /*addend*/29, 0, 0 } },
    { "mmi_state", offsetof(FwAddrs, mmi_state),
      { SIG_LITERAL, MMI50_PAT, MMI50_MSK, 16, /*lit_off*/2, /*addend*/27, 0, 0 } },
};
typedef char mad2_n_sigs_mmi6250_check[(sizeof(MAD2_SIGS_MMI6250) / sizeof(MAD2_SIGS_MMI6250[0]) == MAD2_N_SIGS_MMI6250) ? 1 : -1];

// NSM-3D overlay (8250): same serving-lattice logic, third offset variant
// (gate readers +26/+28, clear +26, publish +28). Verified single-hit v6.02
// @0x22288C (base 0x12F46C); SIM dump @60M reads +28=02/+26=01
// (unregistered — registration identity-blocked, see 8850 note). 0x80 value
// by sibling homology + entry-gate cmp#128; fail-safe wiring. Wired via
// ModelProfile.sigs2. See mad2_sigs.h.
static const uint8_t MMI28_PAT[16] = { 0xB5,0x10, 0x4C,0x00, 0x7F,0x20, 0x28,0x80,
                                       0xD1,0x00, 0x7E,0xA0, 0x28,0x01, 0xD1,0x00 };
static const uint8_t MMI28_MSK[16] = { 0xFF,0xFF, 0xFF,0x00, 0xFF,0xFF, 0xFF,0xFF,
                                       0xFF,0x00, 0xFF,0xFF, 0xFF,0xFF, 0xFF,0x00 };
const SigResolve MAD2_SIGS_MMI8250[] = {
    { "mmi_serving_state", offsetof(FwAddrs, mmi_serving_state),
      { SIG_LITERAL, MMI28_PAT, MMI28_MSK, 16, /*lit_off*/2, /*addend*/28, 0, 0 } },
    { "mmi_state", offsetof(FwAddrs, mmi_state),
      { SIG_LITERAL, MMI28_PAT, MMI28_MSK, 16, /*lit_off*/2, /*addend*/26, 0, 0 } },
};
typedef char mad2_n_sigs_mmi8250_check[(sizeof(MAD2_SIGS_MMI8250) / sizeof(MAD2_SIGS_MMI8250[0]) == MAD2_N_SIGS_MMI8250) ? 1 : -1];

// Exact ROM6 model overlays.  The code shapes are shared with the 8250/6250
// family, but the tables remain distinct so profiles never inherit a sibling's
// hardcoded fallback.  The resolver's zero fallback is the required fail-closed
// behavior when an image misses its passive signature.
const SigResolve MAD2_SIGS_MMI8290[] = {
    { "mmi_serving_state", offsetof(FwAddrs, mmi_serving_state),
      { SIG_LITERAL, MMI28_PAT, MMI28_MSK, 16, /*lit_off*/2, /*addend*/28, 0, 0 } },
    { "mmi_state", offsetof(FwAddrs, mmi_state),
      { SIG_LITERAL, MMI28_PAT, MMI28_MSK, 16, /*lit_off*/2, /*addend*/26, 0, 0 } },
};
typedef char mad2_n_sigs_mmi8290_check[(sizeof(MAD2_SIGS_MMI8290) / sizeof(MAD2_SIGS_MMI8290[0]) == MAD2_N_SIGS_MMI8290) ? 1 : -1];

const SigResolve MAD2_SIGS_MMI8855[] = {
    { "mmi_serving_state", offsetof(FwAddrs, mmi_serving_state),
      { SIG_LITERAL, MMI50_PAT, MMI50_MSK, 16, /*lit_off*/2, /*addend*/29, 0, 0 } },
    { "mmi_state", offsetof(FwAddrs, mmi_state),
      { SIG_LITERAL, MMI50_PAT, MMI50_MSK, 16, /*lit_off*/2, /*addend*/27, 0, 0 } },
};
typedef char mad2_n_sigs_mmi8855_check[(sizeof(MAD2_SIGS_MMI8855) / sizeof(MAD2_SIGS_MMI8855[0]) == MAD2_N_SIGS_MMI8855) ? 1 : -1];

const SigResolve MAD2_SIGS_MMI8890[] = {
    { "mmi_serving_state", offsetof(FwAddrs, mmi_serving_state),
      { SIG_LITERAL, MMI50_PAT, MMI50_MSK, 16, /*lit_off*/2, /*addend*/29, 0, 0 } },
    { "mmi_state", offsetof(FwAddrs, mmi_state),
      { SIG_LITERAL, MMI50_PAT, MMI50_MSK, 16, /*lit_off*/2, /*addend*/27, 0, 0 } },
};
typedef char mad2_n_sigs_mmi8890_check[(sizeof(MAD2_SIGS_MMI8890) / sizeof(MAD2_SIGS_MMI8890[0]) == MAD2_N_SIGS_MMI8890) ? 1 : -1];

// CALL_STATUS camp-publisher block (3310 v5.79 @0x2E8480): `cmp r0,#0 ; beq ;
// mov#4 ; add ; ldr r4,=valtab ; ... ; ldr r5,=CALL_STATUS ; ldrb/ldrh field
// extract (lsl#26/lsr#26) ; strb [r5,r6]`. The beq displacement and both ldr
// pool offsets are wildcarded (26 fixed bytes). lit_off 0x14 = the CALL_STATUS
// ldr; addend +0x0B = the LOGGED_INTO_NETWORK field (live-verified v579+v639;
// table-driven — re-verify per new build).
static const uint8_t MMCAMP_PAT[32] = { 0x28,0x00, 0xD0,0x00, 0x20,0x04, 0x18,0xC1,
                                        0x4C,0x00, 0x22,0x00, 0x00,0x50, 0x5A,0x08,
                                        0x00,0xC0, 0x18,0x20, 0x4D,0x00, 0x78,0x06,
                                        0x78,0x80, 0x06,0x80, 0x0E,0x80, 0x55,0xA8 };
static const uint8_t MMCAMP_MSK[32] = { 0xFF,0xFF, 0xFF,0x00, 0xFF,0xFF, 0xFF,0xFF,
                                        0xFF,0x00, 0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF,
                                        0xFF,0xFF, 0xFF,0xFF, 0xFF,0x00, 0xFF,0xFF,
                                        0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF, 0xFF,0xFF };
const SigResolve MAD2_SIGS_MMCAMP[] = {
    // addend is BASE-relative (+0x51 from the extracted 0x11FCB8 literal), NOT the
    // CALL_STATUS-relative +0x0B the overlay quotes (0x11FCB8+0x51 == 0x11FCFE+0x0B
    // == 0x11FD09 — same cell, two bases; the sig extracts the 0x11FCB8 one).
    { "mmi_serving_state", offsetof(FwAddrs, mmi_serving_state),
      { SIG_LITERAL, MMCAMP_PAT, MMCAMP_MSK, 32, /*lit_off*/0x14, /*addend*/0x51, 0, 0 } },
};
typedef char mad2_n_sigs_mmcamp_check[(sizeof(MAD2_SIGS_MMCAMP) / sizeof(MAD2_SIGS_MMCAMP[0]) == MAD2_N_SIGS_MMCAMP) ? 1 : -1];

// NPB-1 v7.13, v7.14 and v7.16 use a halfword field offset and the
// fourth byte of the value record. The publisher loads the base at
// instruction offset 0x14. The serving byte is 0x58 from that base.
static const uint8_t MMCAMP3390_PAT[32] = {
    0x28,0x00, 0xD0,0x00, 0x20,0x04, 0x18,0xC1,
    0x4C,0x00, 0x22,0x00, 0x00,0x50, 0x5A,0x08,
    0x00,0xC0, 0x18,0x20, 0x4D,0x00, 0x88,0x06,
    0x78,0xC0, 0x06,0x80, 0x0E,0x80, 0x55,0xA8
};
const SigResolve MAD2_SIGS_3390[] = {
    { "mmi_serving_state", offsetof(FwAddrs, mmi_serving_state),
      { SIG_LITERAL, MMCAMP3390_PAT, MMCAMP_MSK, 32, 0x14, 0x58, 0, 0, 0 } },
    { "verdict", offsetof(FwAddrs, verdict),
      { SIG_LITERAL, VERDICT5_PAT, VERDICT5_MSK, 8, 2, 0x69, 0, 0, 0 } },
};
_Static_assert(sizeof MAD2_SIGS_3390 / sizeof *MAD2_SIGS_3390 == MAD2_N_SIGS_3390,
               "NPB-1 signature count");

// The NPB-1BB v4.03 publisher uses the same instruction sequence.
// Its value table places the serving flag one byte later than NPB-1.
const SigResolve MAD2_SIGS_3395[] = {
    { "mmi_serving_state", offsetof(FwAddrs, mmi_serving_state),
      { SIG_LITERAL, MMCAMP3390_PAT, MMCAMP_MSK, 32, 0x14, 0x59, 0, 0, 0 } },
};
_Static_assert(sizeof MAD2_SIGS_3395 / sizeof *MAD2_SIGS_3395 == MAD2_N_SIGS_3395,
               "NPB-1BB signature count");

// 3330 (+0x52) and 3350 (+0x56) camp cells: same MMCAMP block shape and literals
// extraction, per-model addends (struct drift documented in mad2_sigs.h).
const SigResolve MAD2_SIGS_MMCAMP33[] = {
    { "mmi_serving_state", offsetof(FwAddrs, mmi_serving_state),
      { SIG_LITERAL, MMCAMP_PAT, MMCAMP_MSK, 32, /*lit_off*/0x14, /*addend*/0x52, 0, 0 } },
};
typedef char mad2_n_sigs_mmcamp33_check[(sizeof(MAD2_SIGS_MMCAMP33) / sizeof(MAD2_SIGS_MMCAMP33[0]) == MAD2_N_SIGS_MMCAMP33) ? 1 : -1];
const SigResolve MAD2_SIGS_MMCAMP35[] = {
    { "mmi_serving_state", offsetof(FwAddrs, mmi_serving_state),
      { SIG_LITERAL, MMCAMP_PAT, MMCAMP_MSK, 32, /*lit_off*/0x14, /*addend*/0x56, 0, 0 } },
};
typedef char mad2_n_sigs_mmcamp35_check[(sizeof(MAD2_SIGS_MMCAMP35) / sizeof(MAD2_SIGS_MMCAMP35[0]) == MAD2_N_SIGS_MMCAMP35) ? 1 : -1];

// NHM-2 overlay (3410): SIM-gate serving writer. Pattern spans the jump-table
// tail into the store: `E1.. b ; 4F.. ldr r7,=x ; E1.. b ; 2001 mov#1 ;
// 49.. ldr r1,=base ; 8008 strh ; 48.. ldr r0,=y`. Branch displacements and all
// three ldr pool offsets wildcarded (8 fixed bytes — verified unique on all
// four v5.46 images). lit_off 6 = the base ldr; addend +1 (BE strh writes the
// odd byte).
static const uint8_t MMI3410_PAT[14] = { 0xE1,0x00, 0x4F,0x00, 0xE1,0x00, 0x20,0x01,
                                         0x49,0x00, 0x80,0x08, 0x48,0x00 };
static const uint8_t MMI3410_MSK[14] = { 0xFF,0x00, 0xFF,0x00, 0xFF,0x00, 0xFF,0xFF,
                                         0xFF,0x00, 0xFF,0xFF, 0xFF,0x00 };
const SigResolve MAD2_SIGS_MMI3410[] = {
    { "mmi_serving_state", offsetof(FwAddrs, mmi_serving_state),
      { SIG_LITERAL, MMI3410_PAT, MMI3410_MSK, 14, /*lit_off*/6, /*addend*/1, 0, 0 } },
};
typedef char mad2_n_sigs_mmi3410_check[(sizeof(MAD2_SIGS_MMI3410) / sizeof(MAD2_SIGS_MMI3410[0]) == MAD2_N_SIGS_MMI3410) ? 1 : -1];

// (MMFLAG_PAT/MSK live with the other patterns above.)
