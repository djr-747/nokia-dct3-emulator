// DCT3 model profile — the per-model facts the platform + shells read instead of
// hardcoding the 3310.
//
// The core (src/core) is model-agnostic; the MAD2 platform (src/mad2) models the
// shared ASIC; this layer carries everything that differs between DCT3 phones
// (3310 / 8850 / 7110 / 3330 / ...): the memory map, the LCD, the keypad, the
// battery ADC defaults, ASIC config, the firmware-build-specific RAM/code
// addresses (located by signature, see below), and the boot/HLE knobs.
//
// See docs/multi-model-architecture.md for the design and rationale.

#ifndef DCT3_MODEL_H
#define DCT3_MODEL_H

#include <stdint.h>

#include "models/audio_connector.h"
#include "models/battery_pack.h"
#include <stddef.h>
#include "core/dct3_flash_id.h"
#include "dsp/host/dsp_services.h"   // DspHostServices: every hook's second parameter (10C flip)
#include "models/dsp54_model_contract.h"
#include "models/model_eeprom.h"

// LCD framebuffer is a static array sized to the largest geometry we support, so a
// runtime-variable LCD needs no heap. The active region is profile->lcd.{width,banks}.
//   3310 PCD8544 = 84x48 (6 banks); 8850/7110 candybar/Navi = 96x65 (9 banks).
// The array is sized to the largest CONTROLLER RAM, not the visible glass: the 3410's
// controller holds 102x72 internal RAM (96x65 visible), so LCD_MAX_W is 104 (>=102),
// not 96. See LcdSpec.ctrl_width below.
#define LCD_MAX_W      104
#define LCD_MAX_H      72
#define LCD_MAX_BANKS  (LCD_MAX_H / 8)   // 9

// --- Firmware-address signatures (NokiX LOCATE/SMARTFIND style) ---------------
// Firmware-build-dependent addresses move when the image is recompiled, so they are
// located by a masked byte-signature over the loaded flash rather than hardcoded.
// Mirrors main.c's sig_find()/resolve_spike() and NokiX's find/findfunc macros
// (ref/NokiX-scripts/.../macros/). Each address has a constant fallback (today's
// value) used when the signature misses, so day-one behaviour is unchanged.
typedef enum {
    SIG_NONE = 0,   // no signature; use the fallback constant verbatim
    SIG_CODE,       // the match offset IS the wanted code address (a function entry)
    SIG_LITERAL,    // the match locates a fn that loads a RAM base literal; the wanted
                    // RAM address = sig_ldr_literal(match + lit_off) + addend
    SIG_CODE_VLIT,  // like SIG_CODE, but the pattern is ambiguous (matches several leaves)
                    // so accept only the match whose loaded literal (at lit_off) equals an
                    // already-resolved FwAddrs field (verify_off) — e.g. the reason-stamp
                    // leaf that loads reboot_reason. The match offset is the wanted address.
} SigKind;

typedef struct {
    SigKind        kind;
    const uint8_t* pat;       // pattern bytes
    const uint8_t* mask;      // 0xFF = must match, 0x00 = wildcard
    uint8_t        len;       // bytes in pat/mask
    uint16_t       lit_off;   // SIG_LITERAL/SIG_CODE_VLIT: offset (from match) of the ldr-literal
    int32_t        addend;    // SIG_LITERAL: added to the extracted literal
    uint32_t       lo, hi;    // search window (0,0 = profile flash region)
    uint16_t       verify_off; // SIG_CODE_VLIT: offsetof(FwAddrs, field) the loaded literal must equal
} Sig;

// Firmware-build-specific addresses the platform + shells need. All filled by
// model_resolve(): a signature hit overrides the fallback constant in `fw`.
//
// The DSP shared-RAM mailbox block (0x100xx/0x101xx on the 3310) is the MAD2 DSP
// HPI layout + the firmware's standard MDIRCV queue convention — typically constant
// across MAD2 DCT3, but carried here so the platform reads it uniformly. The scratch
// flags (verdict, dsp_uploaded) are genuine per-build RAM variables → signatures.
typedef struct {
    // Boot/self-test scratch (per-build RAM variables).
    uint32_t verdict;        // self-test verdict byte  (3310 v5.79 = 0x11FF15)
    uint32_t sim_gate;       // disp49 SIM-gate bypass byte (3310 = 0x11FD1B)
    uint32_t dsp_uploaded;   // DSP-code-uploaded flag      (3310 = 0x11038C)
    // DSP shared-RAM mailbox / MDIRCV queue (HPI layout).
    uint32_t cobba;          // DSP Cobba command field      (3310 = 0x100E0)
    uint32_t dsp_cb_req;     // code-block request halfword  (3310 = 0x100E2)
    uint32_t dsp_cb_reply;   // code-block reply halfword    (3310 = 0x100E4)
    uint32_t dsp_mbox0;      // boot-ack mailbox slot 0      (3310 = 0x100FE)
    uint32_t dsp_mbox1;      // mailbox slot 1 / MDIRCV base (3310 = 0x10100)
    uint32_t mdircv_q;       // MDIRCV queue word0 base      (3310 = 0x10100)
    uint32_t mdircv_head;    // MDIRCV read pointer          (3310 = 0x101CA)
    uint32_t mdircv_tail;    // MDIRCV write pointer         (3310 = 0x101C8)
    // MDISND (MCU->DSP) queue — the DSP-visible request stream. Records are BE words
    // {len<<8|group, payload...}; the firmware bumps the write pointer after each
    // enqueue. The DSP self-test responder watches this queue (the {0x70,0x0D}
    // "run self-test" record) instead of peeking the MCU-private verdict byte.
    // 0 = not RE'd for this model (self-test trigger unavailable).
    uint32_t mdisnd_q;       // MDISND queue word0 base      (3310 = 0x10000)
    uint32_t mdisnd_tail;    // MDISND write pointer         (3310 = 0x100A4)
    // Shell-side helpers (string tracer + security lock).
    uint32_t get_string;     // get_string()                 (3310 v6.39 = 0x2BBFAC)
    uint32_t w_get_string;   // wide get_string()            (3310 v6.39 = 0x2BBCB8)
    // Security-code oracle (firmware's own cipher; used by the web "reset code 12345"
    // hook + seccode reader). encrypt(r0,r1=ascii,r2=out) writes the 4-byte ciphertext;
    // verify(r0=ascii)->1 if accepted; store = RAM addr of the stored code verify reads.
    uint32_t seccode_encrypt; // encrypt fn                   (2100 v5.84 = 0x2FE780)
    uint32_t seccode_verify;  // verify fn                    (2100 v5.84 = 0x2FE992)
    uint32_t seccode_store;   // stored code RAM addr         (2100 v5.84 = 0x10FE78)
    // DSP boot-status mailbox slot: the firmware parks this halfword at 0xFFFF and
    // polls it for the DSP's ready/version reply before uploading the DSP code blocks.
    // mad2 returns dsp_boot_ready while the slot reads 0xFFFF. 0 = unused (model has
    // no such slot, or uses the legacy 0x10002->0 path). (8850 v5.31 = 0x10004, reply 6.)
    uint32_t dsp_boot_status; // DSP boot-status/ready slot   (8850 = 0x10004)
    uint16_t dsp_boot_ready;  // ready/version reply value    (8850 = 6)
    // Second DSP boot-status word the firmware cross-checks against the first (5110/serial-bus
    // loader 0x271AF4 requires [0x10004]==[0x10006] before it builds the DSP branch table
    // and sets the dsp_uploaded flag; without a matching second word the table is malformed
    // and "DSP ROM MISMATCH" persists). mad2 returns dsp_boot_ready for it too. 0 = unused
    // (3310/8850 loaders have no such cross-check). See docs/archive/5110-dsp/dsp-5110-mad1.md §7e/§8e.
    uint32_t dsp_boot_status2; // second ready word (5110 = 0x10006); 0 = none
    // Reset/reboot path (mad2 catches [0x20001]|=4 and discriminates by reason; see
    //). All three addresses are sig-located so the
    // reset-recovery framework is firmware-agnostic — a missing signature falls back
    // to a build-specific constant or 0 (mad2 then degrades to warm-reboot).
    // `reboot_fn`     — universal reboot fn entry; LR + r0 captured at this PC give
    //                   the original caller's return addr + reason byte BEFORE the
    //                   noreturn fn's internal bl's clobber them. Used to recover
    //                   reasons 12 / 104 (no RAM-saved state) via LR-return.
    // `reboot_reason` — RAM byte the reboot fn stores the reason at right before it
    //                   raises the CCONT/MCU reset bit.
    // `reboot_save`   — start of the fatal handler's 3-word state save (LR, SPSR,
    //                   CPSR); populated only on reason 5 (watchdog/fatal). Recovery
    //                   loads PC <- *reboot_save, CPSR <- *(reboot_save+4) — lands
    //                   back at the instruction the panic interrupted.
    uint32_t reboot_fn;       // reboot fn entry              (3310 v5.79 = 0x2EEBAE)
    uint32_t reboot_reason;   // reboot reason byte           (3310 v5.79 = 0x11FF94)
    uint32_t reboot_save;     // saved fault state base       (3310 v5.79 = 0x11FF88)
    // ARM fatal-exception handler (undef/swi/pabort/dabort vectors @0x04/0x08/0x0C/0x10
    // all B here). On entry banked LR_<mode> = interrupted PC and SPSR_<mode> =
    // interrupted CPSR — the *earliest* point at which reason 5 ("CPU exception") can be
    // intercepted, *before* the handler stmia's the save block to RAM and bl's the
    // universal reboot fn with r0=5. The reboot_early intercept reads cpu->gprs[ARM_LR]
    // + cpu->spsr.packed here to recover without entering the reboot chain at all.
    // 0 = unknown (no signature hit, fallback constant not set) → eager intercept of
    // reason 5 degrades gracefully to the existing late `[0x20001]|=4` exc-return catch.
    uint32_t fatal_handler;   // ARM fatal-exception entry    (3310 v5.79 = 0x2F0BA4)
    // Generic assertion logger (~99 call sites in v5.79). Signature: `assert_log(code:r0,
    // data:r1)` — dispatches three special codes (0x5C12 / 0x5C0F / 0x5C13) and falls
    // through to a writer. r0 is the firmware's own fault code (one per failure site);
    // r1 is a code-specific data half-word; LR is the asserting call site. The platform
    // hooks PC == assert_log and records {cyc,code,data,lr} into a small ring buffer so
    // every reset catch can dump the firmware's own narrative of what went wrong. See
    //.1.
    uint32_t assert_log;      // generic assertion logger     (3310 v5.79 = 0x2EDD4A)
    // Reason-byte setter — 3-instruction Thumb fn (ldr r1,=reboot_reason; strb r0,[r1];
    // bx lr). 13 callers in v5.79 — every code path that wants to STAGE a future reset
    // (with a graceful-shutdown sequence in between) writes the reason through this fn,
    // then posts a shutdown request. Hooking it captures the *cause* of a reset, often
    // many seconds before the visible [0x20001]|=4 edge fires. See
    // (the 22-second gap between stage and fire) and
    //.8.
    uint32_t reason_setter;   // staged-reset reason-byte setter (3310 v5.79 = 0x2E0ED8)
    // Heap allocation-failure PC. The blocking allocator (v5.79 = 0x299AF8, ~1564 callers)
    // calls the heap core (0x2E533E); when that returns NULL (no free block) it branches to
    // a fail/block-retry block — it zeroes a flag, parks the task on a memory semaphore, then
    // retries. That branch target is malloc_fail (v5.79 = 0x299B26). Hooking PC==malloc_fail
    // counts allocation FAILURES (not allocations): a few = transient pressure, a sustained
    // climb = heap exhaustion — and a common precursor to a heap-smash wild-PC. At that PC r9
    // = the heap accounting struct and LR = the caller left waiting for memory. 0 = no sig.
    uint32_t malloc_fail;     // alloc-fail / block-retry PC   (3310 v5.79 = 0x299B26)
    // Task-14 (readiness state machine) cancel state — READ-ONLY for the DSP
    // keep-alive emitter (src/mad2/dsp/dsp_rom4.c bodies + rom6_idle_heartbeat). The emulated DSP supplies the
    // post-boot MDIRCV traffic the firmware consumes to advance task-14 to its
    // state-6 completion, so task-14's OWN STATE_FANOUT (0x267734) cancels the 0xE4
    // (MSG_T4_MDI_FAULT) DSP-liveness watchdog soft-timer (docs/dsp-reset-chain-3310-
    //.5). The keep-alive READS these to confirm/gate the cancel — it
    // NEVER writes them (the firmware owns every write; the keep-alive only delivers
    // the mailbox message + FIQ0). Both are sig-located off STATE_FANOUT's prologue
    // (ldr r4,=0x10AE58 + 9 = state byte; ldr r6,=0x10B1FC = per-state status base).
    // task14_state  — the task-14 current-state byte ([0x10AE58+9] = 0x10AE61): the
    //                 readiness state machine writes 0..7 then 0xFF (idle). The
    //                 emitter reads it to confirm boot reached state 6 (the 0xE4 arm).
    // task14_status — the per-state status table base ([0x10B1FC + state]): a state's
    //                 byte goes to 2 ("pending") while its subsystem watchdog is armed
    //                 and is advanced on completion. Read-only cancel-confirmation.
    uint32_t task14_state;    // task-14 state byte           (3310 v5.79 = 0x10AE61)
    uint32_t task14_status;   // per-state status table base  (3310 v5.79 = 0x10B1FC)
    // MMI message poster (the "send a UI message" entry, SDK send_message). Distinctive
    // prologue: `lsl r0,#16; stmdb sp!,{r0-r3}` — the msg id is shifted into r0's high
    // half and the 4 args are shadow-saved. Every menu/handler/dialog/note is raised
    // through here (r0 high-16 = msgid|argc, r1/r2/r3 = argv, LR = caller), so hooking it
    // gives a model-agnostic MMI message monitor (SENDLOG default). 3310 v5.79 = 0x2E8A1A,
    // 3410 v5.46 = 0x39FF9C, 8850 v5.31 = 0x301564.
    uint32_t mmi_send;        // MMI message poster / send_message
    // MMI registration latch pair (the firmware-owned bytes the call/SMS harness
    // gates on: serving == 0x80 means registered). The MMI core keeps a state
    // struct whose base the serving-publish fn loads (`ldr r4,=base`); the struct
    // LAYOUT drifts per build (5110 v5.30: serving = base+29, state = base+39;
    // 6110 v5.48: serving = base+28), so each model line carries its own sigs2
    // with its own addends over the shared MMI_BASE shape. 0 = unlocated for this
    // build → harness gates fail closed (never report registered).
    uint32_t mmi_serving_state; // registered-latch byte (5110 = 0x109B7D, 6110 = 0x10AAD0,
                                // 3310 = 0x11FF1F, 3330 = 0x13FE63)
    uint32_t mmi_state;         // setup progression      (5110 = 0x109B87)
    uint32_t mmi_serving_value; // byte value meaning registered (NSE-1/NSE-3 MMI = 0x80;
                                // 3310/3330 MM LU-complete flag = 1)
    // FAID (Flash Authenticity ID) boot gate — the Security-code prompt's
    // upstream compare. These cells are signature-located from the check
    // shape; zero means unresolved for this build.
    uint32_t faid_check;
    uint32_t faid_expected;
    uint32_t faid_addend;
    // OrigIMEI record slot in the ACTIVE_EEPROM_BLOCK+0x24 mirror namespace
    // (NOT a flash address — the fill base is per image). The MBUS 0x40
    // record 0x1CC is served from this slot (5210 = 0x15C, 8250 = 0x13C);
    // 0 = not RE'd for this model (provisioner leaves the record alone).
    uint32_t origimei_slot;
    // Self-test chunk descriptors ({stored u32, len u32, tag[4]} each,
    // flash runtime addresses). The firmware's chunk walker (3610 check2
    // 0x3DA6E6) warm-resets on a stale stored sum (donor PPM, factory
    // rewrite); the provisioner recomputes each at load. 3610 = TEXT
    // 0x4C4B34 (+ MCU slot when RE'd); zero entries are unused, and a
    // model with all zeros skips the step entirely.
    uint32_t chunk_descs[4];
} FwAddrs;

// Table-driven signature → FwAddrs field. model_resolve() walks the profile's sigs[]
// and writes the resolved value into *(uint32_t*)((char*)fw + field_off).
typedef struct {
    const char* name;        // diagnostic ("sim_gate", "verdict", ...)
    size_t      field_off;   // offsetof(FwAddrs, <field>)
    Sig         sig;
} SigResolve;

// --- Memory map ---------------------------------------------------------------
// flash_base/boot_entry/io_lo/io_hi are constant across MAD2 DCT3; flash_size and
// eeprom_base are what shift (2 MB 3310/8850 vs ~4 MB 7110/3330 → EEPROM lands late).
typedef struct {
    uint32_t flash_base;   // 0x200000
    uint32_t flash_size;   // 0x200000 (2 MB) / 0x400000 (4 MB)
    uint32_t boot_entry;   // 0x200040, first ARM instruction following the flash header
    uint32_t io_lo;        // 0x010000 — start of the I/O-hook window (DSP mbox/MMIO)
    uint32_t io_hi;        // 0x100000 — RAM proper starts here (end of I/O window)
    uint32_t mmio_base;    // 0x020000 — MAD2 register window
    uint32_t mmio_size;    // 0x000100
    uint32_t eeprom_base;  // NVRAM/EEPROM partition start (3310 = 0x3D0000)
    uint32_t eeprom_size;  // partition length
    // Device-owned flash range for the core's io_range2 = [flash_base, flash_end).
    // flash_end = flash_base + flash_size (4 MB images extend past 0x400000).
    // Boot-block (top-boot Intel) parameter region: the high-churn FFS/PMM records rotate
    // through SMALL erase blocks at the TOP of the device, while the bulk array uses 64 KB
    // main blocks. This is the SHARED DCT3 MAD2 chip family — the generic default (applied
    // when param_base==0, see hw/flash/flash.c flash_erase_blk) is the top 64 KB = 8x 8 KB
    // parameter blocks, verified in-image on 3310/3410/8850 (f0f0/"PMM" headers at every
    // 8 KB boundary). Modelling this is REQUIRED for a faithful warm reboot: the firmware's
    // FFS garbage-collector erases ONE param block, and a too-coarse 64 KB erase would wipe
    // the neighbouring param blocks (incl. the active EEPROM block) → next-boot FFS validate
    // fails → CONTACT SERVICE. These two fields are OVERRIDES for a chip that deviates from
    // the generic default (set param_base!=0 to pin a custom region/size).
    uint32_t param_base;        // OVERRIDE: start of the small param region (0 = generic top-64 KB default)
    uint32_t param_block_size;  // OVERRIDE: erase-block size there (0 with a set base = 8 KB)
} MemMap;

// --- LCD ----------------------------------------------------------------------
// GD40 (UE4/UE4S) horizontal-to-vertical dot pitch, measured on two working panels.
#define LCD_GD40_PIXEL_ASPECT 0.857f

typedef enum {
    LCD_PCD8544 = 0,    // 3310: 84x48 monochrome, GENSIO data/cmd. 3410 uses the same
                        // PCD8544-compatible controller/command set — only the geometry
                        // differs (102x72 RAM, 96x65 visible; see LcdSpec.ctrl_*).
    LCD_CANDYBAR,       // 8850/8210-class: ~96x65 (controller TBD)
    LCD_NAVI,           // 7110-class: 96x65 Navi (controller TBD)
} LcdController;

typedef struct {
    LcdController controller;
    // VISIBLE geometry — the rendered/cropped output the shells (web/gui/png) display.
    uint8_t  width;     // visible pixels wide  (3310 = 84; 3410 = 96)
    uint8_t  height;    // visible pixels tall  (3310 = 48; 3410 = 65)
    uint8_t  banks;     // ceil(visible height/8) (3310 = 6; 3410 = 9)
    uint8_t  io_data;   // MMIO offset for a data byte (3310 GENSIO = 0x2E)
    uint8_t  io_cmd;    // MMIO offset for a command byte (3310 GENSIO = 0x6E)
    // CONTROLLER-RAM geometry — the LCD chip's internal RAM, which is the framebuffer
    // stride the decode path writes into and the renderer reads with before cropping to
    // width x height. Differs from VISIBLE only when the controller RAM is larger than
    // the glass (3410: 102x72 RAM, 96x65 visible). 0 = "same as the visible field"
    // (3310/8850/7110: controller == visible, so these stay 0 and consumers fall back).
    uint8_t  ctrl_width;   // controller columns (3410 = 102; 0 -> use width)
    uint8_t  ctrl_height;  // controller rows    (3410 = 72;  0 -> use height)
    uint8_t  ctrl_banks;   // ceil(ctrl_height/8)(3410 = 9;   0 -> use banks)
    // Horizontal panel mirror: 1 = the LCD's column/segment order is REVERSED relative
    // to the 3310's PCD8544 (the glass is mounted/wired mirrored, so the firmware writes
    // DDRAM left-to-right but column 0 is physically the RIGHTMOST pixel). The decode
    // path maps logical column c -> physical (width-1-c) at write time so the stored fb
    // is correctly oriented for every consumer (web unpack, native ASCII, PNG). The
    // 5210 (NSM-5) needs this; 3310/3410/8850 etc. = 0 (normal order)..
    uint8_t  x_mirror;
    // SED1565 (LCD_NAVI) DDRAM column of the leftmost VISIBLE pixel. The SED1565's
    // internal RAM is 132 columns; a narrower glass is mounted centered, so the
    // firmware addresses visible content at DDRAM cols col_offset..col_offset+width-1
    // (7110: (132-96)/2 = 18 — confirmed from the firmware's own full-frame writes,
    // always cols 18..113). The decode path translates DDRAM column -> visible column
    // at write time; writes outside the window scan to no glass and are dropped.
    // 0 = window starts at DDRAM col 0 (and is the PCD8544 don't-care default).
    uint8_t  col_offset;
    // Physical dot pitch, horizontal / vertical. Zero means unmeasured. Used
    // for presentation only; controller addressing and DDRAM stay in pixels.
    float pixel_aspect;
} LcdSpec;

// --- Keypad -------------------------------------------------------------------
// Per-model keypad: the matrix LINES (which row/col a logical key drives) live in
// the model profile (HW truth, RE'd per build); the VISUAL layout + on-screen glyphs
// + host-keyboard bindings live in the GUI, selected by `family`. The GUI presses a
// key by asserting that model's (row,col) so the firmware's keymap table decodes it.

// Logical keys shared across DCT3 model families. Not every model has every key
// (e.g. only Family A/C have soft keys + send/end; only Family A has volume).
typedef enum {
    KK_NONE = 0,
    KK_0, KK_1, KK_2, KK_3, KK_4, KK_5, KK_6, KK_7, KK_8, KK_9,
    KK_STAR, KK_HASH,
    KK_UP, KK_DOWN,
    KK_SOFT1,    // left soft key  (Family B 3310 = "Menu")
    KK_SOFT2,    // right soft key (Family B 3310 = "Names"/C clear)
    KK_SEND,     // green / call
    KK_END,      // red / hang-up
    KK_VOLUP, KK_VOLDOWN,
    KK_PWR,      // power: special-scan, not the normal matrix
    // Scroll wheel (7110 Navi Roller). A detent = a momentary key tap, so the
    // KeyLine machinery absorbs it; no model maps these yet (7110 wiring = open
    // RE item). APPEND-ONLY here: web/main.js hardcodes the
    // KK numbering — never renumber existing ids.
    KK_WHEEL_UP, KK_WHEEL_DOWN, KK_WHEEL_PRESS,
    // Nokia 5510 (NPM-5) full-QWERTY board (KP_FAMILY_5510): 26 letters, space,
    // shift, chr(=alt), radio + mp3-player music keys, and the 5 QWERTY
    // punctuation keys (+ , . : ?). The 5510's digits/nav/soft/vol reuse the
    // shared ids above; it has NO send/end (no PICKUP/HANGUP producer in the
    // key dispatchers) and NO hash (no '#' producer — KK_HASH stays unmapped).
    // Raw daughterboard codes in src/models/5510/keymap.c (DEBT D4).
    KK_A, KK_B, KK_C, KK_D, KK_E, KK_F, KK_G, KK_H, KK_I, KK_J, KK_K, KK_L, KK_M,
    KK_N, KK_O, KK_P, KK_Q, KK_R, KK_S, KK_T, KK_U, KK_V, KK_W, KK_X, KK_Y, KK_Z,
    KK_SPACE, KK_SHIFT, KK_CHR, KK_RADIO, KK_PLAYER,
    KK_PLUS, KK_COMMA, KK_DOT, KK_COLON, KK_QUESTION,
    // Retain the old public ID. NPM-5 reads slash as Shift + KK_STAR
    // and hash as Shift + KK_PLUS, with no separate slash or hash keys.
    KK_SLASH,
    KK_COUNT
} KeyId;

// One keypad button's HW mapping for a specific model. If `special` != 0 the key is
// driven via m->kbd_special_cols (mask = special) and (row,col) are ignored (PWR);
// otherwise it sets m->kbd_norm_cols[row] bit `col`.
typedef struct {
    uint8_t id;        // KeyId
    uint8_t row, col;  // normal-scan matrix position
    uint8_t special;   // !=0 -> special-scan mask instead of (row,col)
} KeyLine;

// Visual layout family (GUI rendering + which keys exist). Matrix LINES are still
// per-model — two Family-A models can share a layout but differ in (row,col).
typedef enum {
    KP_FAMILY_3310 = 0,  // B: Menu/Names(C), up/down, digits, * #  (no soft/send/end/vol)
    KP_FAMILY_8210 = 1,  // A: 2 soft keys, up/down, send/end, vol+/-, digits, * #
    KP_FAMILY_3410 = 2,  // C: 2 soft keys, up/down, send/end, digits, * #  (no vol)
    KP_FAMILY_7110 = 3,  // 7110/NSE-5: 2 soft keys, send/end, digits, * #, Navi ROLLER
                         // (scroll up/down + press-select) + slide; NO up/down or vol keys.
    KP_FAMILY_5510 = 4,  // 5510/NPM-5: full QWERTY (letters + space/shift/chr/radio/
                         // player/punct), Menu/Names, up/down, digits, * (no #/send/end).
                         // Matrix lines are daughterboard-bridge placeholders (see the
                         // 5510 keymap); the shells render the QWERTY grid from these ids.
} KeypadFamily;

// Matrix scan style — honest hardware capability, not a model flag. The scan
// differs in two composable ways (row isolation + whether 0xE0 is a dedicated
// power special-scan); the three real combinations on DCT3 are named here.
typedef enum {
    KP_SCAN_PLAIN = 0,    // 3310-class: 0xE0 = power special-scan; no row isolation
    KP_SCAN_DIR_AWARE,    // 8850-class: 0xE0 = power special-scan; row isolated by DIR
    KP_SCAN_SERIAL,       // early-MAD2 serial keypad (5110): row isolated; 0xE0 is an
                          // upper-row scan PHASE, not a power special-scan
} KeypadScan;

enum { KP_SLIDE_IRQ0 = 1, KP_SLIDE_IRQ7, KP_SLIDE_SERIAL_IRQ0 };

typedef struct {
    uint8_t      power_special_cols;  // m->kbd_special_cols at reset (3310 = 0x02, col 1)
    KeypadFamily family;              // GUI visual-layout selector
    const KeyLine* lines;             // per-model matrix (NULL = legacy/unmapped)
    int            n_lines;
    // --- Behaviour as composable capability DATA -----------
    // These describe what the keypad HARDWARE does — the model owns its behaviour
    // through them; the shared scan/dispatch never branch on model identity.
    KeypadScan     scan;              // matrix scan style (default PLAIN = 3310-class)
    uint8_t        uif_irq;           // 1 = the IRQ0 dispatcher source-decodes a matrix
                                      // interrupt-source register (I/O 0x2B read / 0x6B ack).
                                      // 0 = IRQ0 routes straight to the keypad ISR.
    uint8_t        has_slide;         // KP_SLIDE_* reed input wiring, or 0 if absent.
    uint8_t        reg33_im_c;        // 1 = I/O 0x33 is the keypad interrupt-MASK register
                                      // (IM_C, RAM-backed); 0 = it is the keypad-LED line.
    uint8_t        irq_src34;         // 1 = the keypad IRQ handler gates on a matrix interrupt-
                                      // SOURCE register at I/O 0x34 (bits[4:0]) before it scans:
                                      // the later serial-keypad ISR (8810/NSE-6, 0x2DE292) reads
                                      // [0x34], and only masks IM_C + posts the scan when a
                                      // column bit is set. Unlike the 5110/6110 (which scan
                                      // straight off IRQ0), a bare IRQ0 is ignored — so the
                                      // platform must set 0x34 on a matrix-key edge. Read-to-
                                      // clear (the firmware never writes 0x34). 0 = no such gate.
    long           hold_insns;        // harness key-hold floor (0 -> KEY_HOLD_INSNS default);
                                      // the serial keypad's debounce FSM needs a longer hold.
    // Matrix scan I/O ports — per-model addressing as DATA. col_port is a READ,
    // row/dir are WRITES, so they don't collide with the serial CCONT/GENSIO ports.
    uint8_t        col_port;          // COLUMN read    (3310-class 0x2A / serial 0x30; 0 -> 0x2A)
    uint8_t        row_port;          // ROW-select wr  (3310-class 0x28 / serial 0x31; 0 -> 0x28)
    uint8_t        dir_port;          // ROW-dir wr     (3310-class 0xA8 / serial 0x2F; 0 -> 0xA8)
} KeypadSpec;

// --- Backlight LED colour (presentation data, period-correct per model) -------
// 0xRRGGBB; 0 = the classic Nokia yellow-green default (harness fallback). The
// on/off STATE stays m->led_lcd / m->led_kbd; this is only what colour the lit
// state renders as (5210 = orange, 8250 = blue,...)..
typedef struct {
    uint32_t lcd_rgb;   // LCD backlight glow
    uint32_t kbd_rgb;   // keypad button backlight (0 = follow lcd_rgb)
    // The LCD-backlight ENABLE bit differs by ASIC. MAD2 drives it on McuGenIO I/O 0x20
    // bit3 (0x08). The early-serial 5110 MULTIPLEXES that same I/O 0x20 (PUP_GENIO): bits
    // 0/2 bit-bang the external-EEPROM I2C (SDA/SCL) and bit6 (0x40, MADos PUP_GENIO_LED)
    // is the EL backlight — off at the idle screen, lit on a keypress. (bit5/0x20 =
    // PUP_GENIO_DISP, the LCD-module power line, NOT the backlight.) 0 = the MAD2 default
    // (mask 0x08); set per-model to relocate the bit (5110 = 0x40, latched in ext_eeprom).
    uint8_t  lcd_mask;  // backlight bit mask within control_port (0 -> MAD2 default 0x08)
    uint8_t  kbd_mask;  // keypad-light bit mask within I/O 0x33 (0 -> MAD2 default 0x02)
    uint8_t  control_port; // shared/LCD control I/O offset (0 -> 0x20, NAM family = 0x33)
    // Some phones use one physical control line for both the LCD and keypad.
    // When set, lcd_mask is the sole control and the renderer mirrors its state to
    // both surfaces; writes to any later keypad-only line are ignored.
    uint8_t  single_backlight;
    // Per-model output-device absence. When set, the
    // GUI hides the corresponding indicator glyph so it can't show a dead/always-off tile.
    uint8_t  no_kbd_led; // 1 = model genuinely has no keypad illumination
    uint8_t  no_vibra;   // 1 = model has no vibra motor (5110 NSE-1: no internal vibra)
    uint8_t  cobba_lcd_mask; // COBBA PData output for LCD lights, 0 = use MAD2 wiring.
    uint8_t  cobba_kbd_mask; // COBBA PData output for keypad lights.
} LedSpec;

// --- Factory identity (MSID / COBBA / IMEI) -----------------------------------
// The MSID is the ROOT of a DCT3 phone's identity. The MCU builds an m2d {70 13} setup
// from a 4-byte seed and the DSP answers {74 34} with THIRTEEN bytes, which the MCU
// stores and reports as MBUS service command 0xB5. Decoded, those 13 bytes are
// (flash CRC | COBBA s/n | hash) — so the COBBA id a service tool displays is NOT stored
// anywhere, it is derived from the MSID, and every security record (FLASH ID / SIMlock /
// IMEI) is encoded with tables XOR-ed against that COBBA. One MSID, one coherent identity.
//
// Our HLE DSP responder mints the {74 34} MSID live per session (see
// dsp_mint_34_msid): flash_crc = the MCU's downloaded seed, COBBA = decoded
// from the pinned MSID, hash = A8A9AA60 — verified byte-for-byte against the 6110 +
// 5110 cosim responders. The pinned MSID stays as the stable fallback (and
// the identity service tools read); because the COBBA falls out of the MSID,
// pinning the MSID pins the COBBA. A valid decoded persistent identity on a
// ROM6 profile is installed at the machine edge and takes runtime precedence.
//
// MINTED, not captured: these are example identities for an emulated handset, generated
// and documented by tools/dct3_identity.py (`check-c` verifies these literals still match
// it).
typedef struct {
    uint8_t     msid[13];   // 13-byte MSID for the {74 34} reply. ALL-ZERO = none pinned
                            // -> the DSP mints live from the downloaded seed (the default
                            // for every model that has not been minted one).
    const char* imei14;     // first 14 IMEI digits (the 15th is the Luhn check digit).
                            // NULL = none pinned. The IMEI lives in an EEPROM record, so
                            // this is the value tools/dct3_reprovision.py writes via B6 —
                            // it is not injected behind the firmware's back.
    uint8_t use_board_cobba;  // the device's serial bank derives from the pinned MSID
} IdentitySpec;

// --- GENSIO / serial-bus transport ports (per-model addressing) ---------------
// The CCONT chip is reached over the GENSIO bus, but at DIFFERENT I/O ports on
// MAD2 (memory-mapped GENSIO) vs serial-bus (bit-banged serial). The chip model
// (mad2_ccont.c) is the same silicon; only WHERE it's addressed varies, so the
// ports are profile DATA (: addressing as data, principle 3).
// 0 = the MAD2 default (IO_GENSIO_* in hw/mad2/mmio.h). Collisions across
// models are resolved by ACCESS DIRECTION: e.g. 0x2D is the MAD2 START (write)
// but the serial-bus ccont_r (read) — ccont_r is matched on reads, start on writes.
// (The GENSIO STATUS port stays in the dispatcher: its read VALUE differs per
// model — serial-bus ORs the ready bits into RAM, MAD2 returns a flat 0x07 — so it is
// not pure routing.)
typedef struct {
    uint8_t ccont_w;   // CCONT write (reg-select / value).  MAD2 0x2C / serial-bus 0x2A
    uint8_t ccont_r;   // CCONT readback.                    MAD2 0x6C / serial-bus 0x2D
    uint8_t start;     // begin-transaction (reset addr).    MAD2 0x2D / serial-bus 0 (self-framed)
} GensioSpec;

// --- ASIC variant config (per-model chip values, not behavioural flags) -------
typedef struct {
    uint8_t irq_sources;   // CTSI IRQ width: 3310 = 8; 8850 noted as 16
    uint8_t asic_version;  // MAD2 ASIC version byte read at I/O 0x20000 (offset 0x00).
                           // 3310 v5.79 = 0xA1 (real-HW confirmed). Firmware copies it to
                           // the DSP shared-mem ASIC-ID slot 0x101E2 (0x2BB6DE) + NetMonitor.
                           // 0 = unset -> read falls through to RAM (legacy behaviour).
    uint8_t dsp_reset_running;  // I/O 0x20002 after firmware releases the DSP.
                           // Clock, ready and API bits give 0x53 on a fresh 3310 boot.
                           // Zero retains the legacy RAM-backed release bit alone.
    uint8_t dsp_release_mask;   // which [0x20002] bit the firmware sets to release the DSP,
                           // gating the dsp_reset_running status read-back. 3310 releases via
                           // bit0 (0x2BAE22); the 3410 releases via bit2 then polls bit4 for
                           // ready. 0 = default 0x01 (bit0) so existing models are unchanged.
    uint8_t hookdet_mask;  // HookDet bit in the CTSI trigger input register.
    uint8_t headdet_mask;  // Active-low HeadDet bit for the legacy system connector.
    uint32_t dsp_accif_baud; // DSP-facing FBUS cadence, 0 if the transport is unmodeled.
} AsicConfig;

// --- Boot / HLE knobs ---------------------------------------------------------
typedef struct {
    // (pin_verdict_default REMOVED 2026-07-15 — no image needs the verdict pin;
    // the DSP responder passes the self-test organically on every model.)
} BootConfig;

// --- Firmware identification (autodetect) -------------------------------------
typedef struct {
    const char* match;     // substring to find in the dump (product code / version)
    const char* match2;    // optional 2nd accepted code (OR'd with match); NULL = unused.
                           // For a profile that serves more than one product code at the
                           // same size — e.g. the 3330 (NHM-6) also covers cooked 4 MB
                           // images that carry the 3310's NHM-5 code.
    uint32_t    flash_size;// expected dump/flash size (0 = don't care)
} FwIdent;

// --- Per-model DSP engine selection -----------------------------------------
// Model profiles choose a DspOps implementation from the host/backend
// contract. ROM-specific implementations remain shared by compatible models.
// Shared HLE tone reader (src/dsp/hle/tone.c): reads the model-invariant COBBA tone
// registers (DCT3_TONE_*). Every HLE DSP backend points .hle_tone at this; the cosim leaves
// it NULL. Kept in the DSP layer (not the mixer) because tone generation is a DSP function.
int dsp_hle_tone(const DspHostServices* svc, int* f1_hz, int* f2_hz);
// HLE DSP engines are organised BY Nokia DSP ROM revision: ROM 4 = 5110/6110/
// 3210 + variants (src/mad2/dsp/dsp_rom4.c, cosim-grounded), ROM 6 = the faithful engine
// (src/mad2/dsp/dsp_rom6.c) for the whole v6 family incl. 7110 and 6210/6250. Distinct TUs so
// ROM-4 fidelity work can't regress the guarded ROM-6 boots. See
// docs/research/5110-cosim-vs-hle-conversation.md.
extern const DspOps mad2_dsp_rom4;      // ROM-4 (5110/6110/3210 + variants) engine — shared
extern const DspOps mad2_dsp_rom6;      // ROM-6 faithful engine (also declared in mad2/dsp/dsp_rom6.h)
// (The former per-model responders mad2_dsp_7110 / mad2_dsp_6210 and the legacy shared
// mad2_dsp_default were retired 2026-07-24: the whole ROM-6 family — incl. 7110 and
// 6210/6250 — runs the faithful rom6 engine, whose own SIML + self-test paths cover them.)
// The native and opt-in browser compositions include the C54x backend.
struct Mad2; // opaque platform type used by bus hooks on native and wasm
#if !defined(DCT3_HLE_ONLY) && (!defined(__EMSCRIPTEN__) || defined(DCT3_WEB_COSIM))
#define DCT3_HAS_C54X 1
#else
#define DCT3_HAS_C54X 0
#endif

#if DCT3_HAS_C54X
extern const DspOps mad2_dsp_c54x;
// Composition-edge owner bind (10C flip, F-B3): c54x init allocates ownerless;
// machine_init attaches the Mad2* owner link right after storing the context.
void mad2_dsp_c54x_bind_owner(void* ctx, struct Mad2* m);
/* Composition-edge hot-view install: copies value-only clock/radio services
 * before direct C54x lazy-init paths can run. */
void dsp54_install_tick_services(void *ctx, const DspTickServices *svc);
#endif

// --- Per-model bus transport --------------------------------------------------
// It is all MAD2 — but the EARLY MAD2 models (5110/6110/3210/…) hang their CCONT
// and an external 24C16 EEPROM off a BIT-BANGED SERIAL bus instead of the later
// memory-mapped GENSIO + in-flash EEPROM. That is a genuine BEHAVIOUR difference
// (transport), so it is a model implementation, NOT a flag the shared dispatcher
// branches on. A model with `bus` set gets first crack at an
// MMIO access: read sets *out + returns 1 when it owns the port; write returns 1
// when handled. `bus == NULL` = the default memory-mapped MAD2 path (most models).
typedef struct BusOps {
    const char* name;
    int (*read)(struct Mad2* m, uint32_t addr, int size, uint32_t ram_value, uint32_t* out);
    int (*write)(struct Mad2* m, uint32_t addr, int size, uint32_t value);
} BusOps;
extern const BusOps mad2_bus_serial;   // early-MAD2 serial-attached EEPROM + bus status

typedef struct ModelProfile {
    const char*    name;          // "3310", "8850", "7110"
    const char*    description;
    MemMap         mem;
    struct {
        uint16_t manufacturer; // JEDEC flash ID; zero fields use the shared Intel default
        uint16_t device;
        Dct3FlashProtection protection; // optional C3-compatible PR/OTP register image
    } flash_id;
    struct {
        uint8_t vpp_port, vpp_mask; // board voltage control; zero = unbound compatibility supply
    } flash_pins;
    LcdSpec        lcd;
    KeypadSpec     keypad;
    BatterySpec    battery;
    LedSpec        led;           // backlight colours (0 = classic yellow-green)
    GensioSpec     gensio;        // CCONT bus transport ports (0 = MAD2 default)
    IdentitySpec   identity;      // minted MSID/IMEI (all-zero/NULL = none -> DSP seed echo)
    Dct3AudioConnector audio_connector;  // Modeled physical audio attachment wiring.
    AsicConfig     asic;          // per-model ASIC values (version, DSP-reset readback, IRQ width)
    FwAddrs        fw;            // constant fallbacks for every firmware address
    const SigResolve* sigs;       // signature overrides (signature-first)
    int            n_sigs;
    // Optional SECOND sig table, layered on top of `sigs` (model_resolve walks both,
    // sharing first-hit-wins). For per-build addresses whose code SHAPE recurs across the
    // DCT3 family but whose VALUE must NOT be force-resolved on every model (e.g. the
    // 5210's verdict / dsp_uploaded writers — the dsp_uploaded shape also matches 8210/
    // 8850/8855 but at a DIFFERENT, faithfully-hardcoded site there). Scoping these to one
    // model's sigs2 keeps them out of the shared MAD2_SIGS. NULL/0 = unused (every other
    // model). See src/models/mad2_sigs.c MAD2_SIGS_5210.
    const SigResolve* sigs2;
    int            n_sigs2;
    // Optional THIRD sig table, layered after `sigs2` (same first-hit-wins walk).
    // For a model that needs TWO overlays at once (3310: the NHM-line table for
    // verdict/dsp_uploaded/MM-flag plus its own camp-publisher table for the
    // serving cell) — one pointer can't hold both. NULL/0 = unused.
    const SigResolve* sigs3;
    int            n_sigs3;
    BootConfig     boot;
    FwIdent        ident;
    const DspOps*  dsp;           // Legacy binding. New profiles let the machine use the image family.
    uint8_t        dual_band;     // ROM4 HLE paces the 3210, 6150 and 7110 initial scans more slowly.
    Dsp54ImageId        dsp_image_default;
    Dsp54RfProtocolMask dsp_rf_protocol_mask;
    Dsp54RfTopology      rf_topology;
    ModelDspBoard        alternate_board;
    uint8_t              dsp_c54x_capable; // native C54x composition edge (5110)
    // The BTS and HLE use this carrier unless BTS_ARFCN overrides it.
    uint16_t     default_arfcn;   // Zero selects ARFCN 1. DCS and PCS boards specify an in-band channel.
    RfSynthModel rf_synth_model;  // P31/P32 divider decoding model
    uint8_t      rf_offchannel_noise; // Include receiver noise when measuring vacant channels.
    int8_t       rf_adc_full_scale_dbm; // input-referred ADC scale at unity gain
                                      // (0 selects the shared lab default)
    uint8_t      serve_defer;     // serving-cycle report pacing in frames (0 = legacy
                                // 51): strict revalidators (8810/6130/6190) need
                                // the COSIM-dense 5-frame stream or they drop
                                // serving at the revalidation timer.
    const BusOps*  bus;           // per-model bus transport (NULL = memory-mapped MAD2)
    // External I2C-EEPROM (24Cxx) baked default for early-MAD2 serial-bus models (5110/6110/…):
    // the NokiX virgin blob, auto-selected per model from src/models/eeprom_blobs.h. NULL = the
    // model has no external I2C EEPROM (in-flash-EEPROM models, e.g. 3310). ext_eeprom.c loads this
    // (or an EE5110 file override) into m->i2c_eeprom; the web build relies on it (no MEMFS file).
    const uint8_t* i2c_eeprom_default;
    uint32_t       i2c_eeprom_size;
    // FAID / factory-identity provisioning for this model's external EEPROM (see EepromFaid
    // above). NULL = no identity provisioning (the model's other checksum fix-ups still run).
    const EepromFaid* eeprom_faid;
    // ROM-4 low-record provisioning (IMEI @0x00, FLASH-ID @0x14, SIMlock @0x20/0x2C,
    // sum @0x3E — the set the MCU ships to the DSP as {70 15}/{70 14}/{70 16}).
    // Non-NULL opts into the generic offline family in eeprom_provision.c, which binds
    // the whole set to the loaded firmware's footer seed, the EEPROM's plain identity
    // and the modeled COBBA serial. NULL = legacy path (5110/5110i record-derive).
    const EepromLowRec* eeprom_lowrec;
    // ROM-6 in-flash-EEPROM identity block: legacy fixed payload offset retained
    // for the current boot-trace edge until its scan migration lands. New code
    // should use rom6_identity below and locate the active block from image bytes.
    uint32_t       rom6_identity_off;
    // Verified ROM6 models opt in. The service scans the image for the active block.
    int rom6_identity;
    const EepromAudioDefaults* flash_audio_defaults; // NULL: no verified factory audio baseline
    int origimei_journal; // the original-identity checksum follows Store A deltas
    uint32_t ringing_profiles_fnv1a; // zero disables factory profile discovery
    // DSP HPI bulk code-upload window alias (C54x co-sim only; NATIVE). Most DCT3 map the
    // DSP DARAM upload window at the SAME MCU base as the control/mailbox cells (0x10000),
    // so the firmware writes uploaded DSP code into 0x10000-0x10FFF (DSP word = 0x800 + k).
    // Bulk-upload window alias: on some models the control/mailbox cells stay at
    // 0x100xx but the BULK code-upload window is aliased 0x1000 higher — the
    // firmware writes loader1/blocks to 0x11xxx (swept 2026-10-11: every ROM-6
    // model plus the 3210 lands loader1 at MCU 0x11E00, not 0x10E00; same DSP
    // word 0xF00).
    // The cosim's window logic is anchored at 0x10000, so set this to the alias base
    // (0x11000) and the backend normalises a [base, base+0x1000) access down to the
    // 0x10000 window before mapping it to the DSP. 0 = no alias (the upload window
    // already coincides with the control window, so behaviour is unchanged).
    uint32_t       dsp_hpi_alias_base;
    // Early-MAD serial-bus external-EEPROM I2C bit-bang pin positions within I/O 0x20
    // (PUP_GENIO). The early-MAD2 serial-bus default (5110/6110) is SDA=bit0, SCL=bit2. The 3210 (oddball)
    // keeps SDA=bit0 but drives SCL on bit3 (RE'd: its bit-bang routine 0x2B0332 sets bit3
    // as the clock; bit2 is held high there, so a fixed bit2-SCL reader sees a constant
    // "clock high" and never advances the I2C FSM → the EEPROM never reads). 0 values =
    // the early-MAD2 serial-bus default (sda_bit 0 = bit0; scl_bit 0 = bit2). ext_eeprom.c reads these.
    uint8_t        i2c_sda_bit;   // SDA bit in I/O 0x20 (0 = bit0)
    uint8_t        i2c_scl_bit;   // SCL bit in I/O 0x20 (0 = early-MAD2 serial-bus default bit2)
    uint8_t        i2c_two_byte_addr; // 1 = firmware drives a 2-byte word address even on a
                                  // 2K device (NSB-1/NSB-3 v6.x); 0 = infer from size (>2K).
    // NSB calibration-record checksum finalize (ext_eeprom.c). Distinct from the fixed-value
    // calib_cksum_* repair below: this COMPUTES a checksum over EEPROM data. The NSB-1/NSB-3
    // self-test BUILDER validates it before keeping verdict bit6:
    //   stored[nsb_cksum_off] (BE u16) == ( Σ EEPROM[beg .. beg+len) − adj_hi − adj_lo ) & 0xFFFF
    // where adj = EEPROM[nsb_cksum_adj] (BE u16), split into its two bytes. A factory phone
    // ships a self-consistent EEPROM; the NokiX virgin blob does not, so we finalize the stored
    // field on load — exactly like the 5110 tune checksum. 0 off = model has no such record.
    uint16_t       nsb_cksum_off;  // BE stored checksum offset (5190/6190 = 0x1FE)
    uint16_t       nsb_cksum_beg;  // sum range begin            (= 0x120)
    uint16_t       nsb_cksum_len;  // sum range length in bytes  (= 0xDE)
    uint16_t       nsb_cksum_adj;  // adjustment word offset     (= 0x154)
    // Second NSB checksum — self-test result item 18 (5190 validator 0x26CC4C): a 16-bit
    // byte-sum over EEPROM[0 .. off) stored as a BIG-endian u32 at [off] (DCT3 = big-endian
    // ARM; upper 2 bytes 0). off is word-aligned and excluded from its own sum. 0 = none.
    uint16_t       nsb_cksum2_off;  // BE u32 stored checksum offset (5190/6190 = 0x11C)
    // CCONT power-on cause (reg 0x0E) latched at cold power-on. The DCT3 power button is
    // wired to the CCONT (PWRONX), not (only) the keypad matrix: at startup the firmware
    // reads CCONT reg 0x0E and, if no power-on-cause bit is set, treats the boot as having
    // no valid power-on reason and powers straight back off. Most models (3310/5110/...)
    // OR the keypad power-key into their reason chain, so they don't need this. The 3210
    // (oddball) reads ONLY CCONT reg 0x0E in its power-on classifier (0x2AF0AE): bit1 =
    // "powered on by PWR key" (→ normal boot). A cold boot = the user holding PWR, so the
    // latch is set at reset. 0 = no CCONT power-on cause (default; keypad-driven models).
    uint8_t        ccont_poweron_int;  // CCONT reg 0x0E power-on-cause bit(s); 0 = none
    // CCONT A/D channel MUX routing. The firmware selects a CCONT A/D channel N (reg-0
    // bits[6:4]) and the model returns m->adc[N]. The MAD2/3310 standard wiring is
    // VBATT=ch2, BSI=ch3, BTEMP=ch4, VCHAR=ch5 — and m->adc[] is indexed by that
    // convention (adc[2]=vbatt, ...). On the 3210 (NSE-8), channel 0 measures
    // EAD and channel 1 measures VBATT using the input normally wired for RSSI.
    // adc_route[N] != 0 remaps a firmware-selected channel to the adc[] index
    // holding its input. An entry of zero retains the identity mapping.
    uint8_t        adc_route[8];   // CCONT A/D channel -> m->adc[] index (0 = identity)
    // In-flash RF-calibration checksum repair (the in-flash analog of the 5110's external tune-
    // checksum fix in ext_eeprom.c). A library-extract flash image can ship an RF-calibration
    // checksum record that is inconsistent with its own calibration data, so the firmware's boot
    // self-test recomputes the sum, finds it != the stored checksum, and fails -> CONTACT SERVICE.
    // A factory phone is self-consistent; model that by writing the correct checksum into the
    // loaded flash before the self-test reads it. calib_cksum_off is the FLASH DEVICE ADDRESS of
    // the 2-byte checksum value (the value half of the {offset:2,value:2} FFS entry) and
    // calib_cksum_val is the correct BE halfword. 0 = no repair (every other model). Applied once,
    // early, by the SHARED platform tick (machine/scheduler.c) so it is reusable by ANY model regardless
    // of its DSP responder (m->mem isn't set at mad2_init, but is by the first tick). See the 6250
    // (NHM-3 v5.00): FFS entry {EEPROM off 0x254, 0x7095} @ flash 0x5FAAEE, correct sum = 0x6D57.
    //
    // calib_cksum_i2c selects the TARGET: 0 = the in-flash EEPROM (calib_cksum_off is a flash
    // device address, e.g. the 6250). 1 = the EXTERNAL I2C EEPROM (calib_cksum_off is an OFFSET
    // into m->i2c_eeprom) — for the serial-bus "reprint"/repair-blob variants (5110/6110/6150/8810
    // …), whose calibration lives in the 24Cxx chip, not flash. (Those models' tune-checksum +
    // DSP-fault latch are already provisioned by ext_eeprom.c; this is the escape hatch for a
    // per-build calib checksum ext_eeprom.c's generic algorithm doesn't cover.) Same knob, two
    // stores — the mechanism is universal across in-flash and I2C Contact-Service boots.
    uint32_t       calib_cksum_off;  // checksum location: flash device addr (i2c=0) or i2c offset (i2c=1)
    uint16_t       calib_cksum_val;  // correct checksum value (BE halfword)
    uint8_t        calib_cksum_i2c;  // 0 = target in-flash EEPROM (m->mem); 1 = external I2C (m->i2c_eeprom)
    // C54x DSP OVLY window end (program-space upper bound; window is [0x80, end)).
    // Silicon differs per DSP mask: the 5110/ROM4 LEAD maps DARAM up to 0x2800
    // (its ROM holds ~500 static F-block refs into program-[0x2000,0x2800), e.g.
    // MVPD-source 0x2523 from 0x0B25/0x0B4B/0x0B8F/0x0C49, plus the 0x23C4 branch
    // table and the 0x241A RTOS-tick dispatcher — all DARAM-backed fetches), while
    // the 8210/ROM6 bench proves DARAM ends at 0x2000 (razor edge 0x1FFF->0x2000;
    // [0x2000,0x2800) is mask ROM). 0 = legacy default 0x2800 (current behavior).
    uint16_t       dsp_ovly_end;
    // C54x DSP single-page (C542-class) mode. Silicon differs per DSP mask:
    // the ROM6 DSP is single-page (fetch ignores XPC; far CALLs push PC-only,
    // FRET pops PC-only), while ROM4 keeps the banked 0x8000-0xDFFF window +
    // 2-word far frames. 0 = legacy banked behavior (current; ROM4 profiles
    // leave this unset), nonzero = single-page.
    uint8_t        dsp_c542;
} ModelProfile;

// Board family is independent of the selected runtime engine, including
// a ROM5 co-simulation on a compatible ROM6-default handset.
static inline int model_defaults_to_rom6(const ModelProfile *prof) {
    return prof && prof->dsp_image_default == DSP54_IMAGE_ROM6_PROGRAM;
}

static inline ModelDspBoard model_dsp_board(const ModelProfile *prof,
                                           Dsp54RfProtocol protocol) {
    if (prof && protocol != DSP54_RF_PROTOCOL_UNKNOWN &&
        prof->alternate_board.protocol == protocol)
        return prof->alternate_board;
    ModelDspBoard board = { protocol, DSP54_RF_TOPOLOGY_UNKNOWN, 0, 0 };
    if (prof) {
        board.rf_topology = prof->rf_topology;
        board.asic_version = prof->asic.asic_version;
        board.external_identity_format = prof->identity.msid[0];
    }
    return board;
}

// Effective C54x OVLY program-window end for a profile: the profile's bound,
// or the legacy 0x2800 when the profile leaves it unset. NULL-safe.
static inline uint16_t model_dsp_ovly_end(const ModelProfile* prof) {
    return (prof && prof->dsp_ovly_end) ? prof->dsp_ovly_end : 0x2800u;
}

// C542-class single-page mode for a profile: nonzero when the profile opts
// in (ROM6), 0 for unset/NULL (ROM4 legacy banked behavior). NULL-safe.
static inline int model_dsp_c542(const ModelProfile* prof) {
    return (prof && prof->dsp_c542) ? 1 : 0;
}

// Registry / selection.
const ModelProfile* model_default(void);                  // 3310
static inline const uint8_t *model_board_cobba_msid(const ModelProfile *model)
{
    return model && model->identity.use_board_cobba ? model->identity.msid : NULL;
}

const ModelProfile* model_by_name(const char* name);      // NULL if unknown
const ModelProfile* model_detect(const uint8_t* flash, uint32_t len);  // autodetect, NULL if none
int                 model_count(void);
// Capability query: does this model have logical key `id`? (present in lines[];
// KK_PWR counts via special-scan). Harnesses render/accept only what exists.
int                 model_key_present(const ModelProfile* prof, int id);
const ModelProfile* model_at(int i);

// Resolve firmware addresses against the loaded flash (in the core RAM buffer).
// Copies prof->fw into *out, then applies each signature hit. `ram` is the core RAM
// (flash mapped at prof->mem.flash_base); `ram_mask` is DCT3_RAM_MASK.
void model_resolve(const ModelProfile* prof, const uint8_t* ram, uint32_t ram_mask, FwAddrs* out);

#endif // DCT3_MODEL_H
