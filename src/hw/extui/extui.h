/* Nokia 5510 EXT-UI daughterboard — MBUS peer model.
 *
 * The 5510's UI board (own MCU + DSP + NAND, "Maverick") talks to the CMT over
 * the internal MBUS UART (0x20018/0x19/0x1A, FIQ2) using 0x1F-headed frames:
 *   [1F][dst][src][type][LENH][LENL][payload LEN bytes][seq][ck]
 * (RE'd from the CMT RX state machine 0x384176, the XOR validator 0x38B1DC and
 * the dedup gate 0x38B442; v3.53 addrs, v3.50 identical modulo layout.)
 *
 * Wire behavior modeled (proven end-to-end with boot_trace MBUSFRAME runs):
 *  - POWER_UP_IND (unsolicited, opcode 06) once the CMT's MBUS RX is up, in
 *    the EXT_UI waiter's listening window. Valid XOR checksum + seq 0, so the
 *    CMT dispatcher (task 7, 0x362D88) validates, ACKs, dedups, REGISTERs
 *    endpoint 0x28 (bitmap 0x123890 bit 40 — unblocks CMT->UI TX incl. REQ)
 *    and forwards the frame to the waiter (task 29).
 *  - SELFTEST-PASS reply (opcode 6F, five 0x03 results, seq 1) answering the
 *    CMT's SELFTEST forward ([9]=71): armed by the forward's stage-1 flag
 *    (the builder ORs ST1FLAG with 0x04 right after posting), secondarily
 *    by observing the forward bytes on MBUS TX — well within the waiter's
 *    1129-tick window either way. (TX observation alone never fires: task
 *    8 stages the forward but the engine never kicks it out.) The CMT ACKs
 *    every valid frame; ACKs need no reply (link-level) and REQ ([9]=254)
 *    gets none (POWER_UP_IND is the announcement; no REQ-reply frame
 *    exists in the captures).
 *
 * KNOWN FIRMWARE GAP (v3.50 + v3.53, both builds): the waiter match (M1) wants
 * [0]==30 (FBUS media) but every wire frame necessarily has [0]==31 (MBUS
 * media: RX state 0 only accepts 0x1F/0x00, proven by 0x1E-reject run), and no
 * firmware path rewrites 31->30 (local delivery preserves [0] on the RX path;
 * verified byte-for-byte in RAM dumps). So a wire-faithful POWER_UP_IND
 * registers endpoint 40 and unblocks TX but does NOT satisfy M1/timer-295.
 * Patching [0] 31->30 on the delivered copy DOES match M1 and stops 295
 * (POKE2 experiment) — but those bytes are unproducible on the wire.
 *
 * RESOLUTION — USER-AUTHORIZED, UNFAITHFUL DIAGNOSTIC SHIM (see extui.c):
 * The user explicitly authorized synthesizing the M1-satisfying bytes as a
 * labeled diagnostic shim while the wire truth is unknown. Firmware-side
 * closure is exhaustive (all RX engines, post sites, [0] rewrites, timers,
 * 0x20019 pollers and validators enumerated — no legitimate [0]=30 source,
 * no bit-banged second RX): tmp/build-tmp/extui/VERDICT.md,
 * tmp/build-tmp/extui/hunt30-, tmp/build-tmp/extui/hunt30b-.
 * DEBT: the shimmed [0]=30 media byte is UNPRODUCIBLE ON THE WIRE (RX state
 * 0 rejects a 0x1E first byte), so the shim manufactures it by patching the
 * assembled frame copy — it does NOT model peer wire bytes. Retire this
 * shim when a real-HW BtoB J301 wire capture during boot shows what the
 * UI board actually sends: a 1E-headed capture reopens the RX analysis
 * (contradicting proven rejection); a 1F-headed capture means M1 fails on
 * real HW too and registration routes elsewhere (re-examine case0-silent).
 *
 * Hooking: the 5510 profile points .bus at extui_bus_ops.
 *  - reads: OWNS I/O 0x2B only (UIF interrupt-source: bit1 = keypad source
 *    latch from KeypadState, blended over the RAM-backed byte; the ISR
 *    dispatches its keypad path on bit1). Every other port returns 0
 *    (unowned, default handling proceeds).
 *  - writes (always return 0 = unowned): pump one pending RX byte when the
 *    firmware has RX enabled and the FIFO drained (same pacing the MBUSFRAME
 *    harness uses; the firmware does >=1 port access per byte it consumes).
 *  - writes of 0x1A feed the TX-pattern matcher (SELFTEST-fwd detector).
 *  - every write additionally runs the authorized [0]=30 shim patch check
 *    (framebuf media-byte fixup in the RX-post window; see extui.c).
 * State lives in MbusState.peer_priv (opaque to mbus.c): zero-init valid,
 * snapshot-transparent (MbusState is snapshotted wholesale), no heap.
 * No env parsing or logging policy in this file (arch: app-edge owns
 * diagnostics); A/B the peer by unhooking .bus in the 5510 profile.
 *
 * --- 5510 digit/QWERTY key bridge (daughterboard key frames) ---------------
 * Digits/QWERTY/music keys reach this firmware ONLY as RTOS messages: the
 * EXT-UI demux (0x335CFA) routes a RESP-format frame ([0]=30,[2]=40,[7]=66)
 * to 0x335C1C, whose tail (0x335C76) gates on link state [0x125C25]==12 /
 * [0x125C24]==0 (organic at standby, verified in RAM dumps) and [9]==1, then
 * dispatches KEY_DOWN (0x313D84) / KEY_UP (0x313B2C) with r0=[12] (rawkey)
 * and down/up=[10] (special raws 44-46,50-54 go via the repeat gate
 * 0x335BF0). The dispatchers post MSG 0xC8/0xC9 to MMI. There is NO MAD2
 * matrix digit path (see the profile keymap comment); the web/nav key
 * sequencer therefore routes 5510 daughterboard keys here (extui_key_event)
 * instead of the matrix. PWR stays on the matrix (col 1 + 0x2B-bit1 latch).
 *
 * Wire key frame (internal-MBUS 0x1F format, LEN=7, 15 bytes on the wire):
 *   [1F][00][28][00][00][07][D2][42][00][01][dir][00][raw][seq][ck]
 *    0   1   2   3   4   5   6   7   8   9  10   11  12   13  14
 * msg bytes after RX-post are the framebuf bytes verbatim ([0] patched, rest
 * identical), so [9]=1 (opcode), [10]=dir (1=down,0=up), [12]=rawkey.
 * DEBT ledger (matches the [0]=30 shim labeling standard; every shimmed byte
 * is marked at its point of use in extui.c):
 *   D1 [0]=30 patch .... ASSUMED: real board's key-frame head byte unknown
 *      (RX state 0 rejects 0x1E; proven for the RESP path, same engine here).
 *      PROVEN: [0]=30 delivered copy -> [9]==1 -> DOWN/UP (MBUSFRAME sweep).
 *      RETIRE: real-HW BtoB J301 wire capture during a keypress.
 *   D2 [8]=0 (TRAN) .... ASSUMED (RESP1 shape; nonzero would stop timer 294).
 *      RETIRE: J301 capture of a key frame.
 *   D3 [11]=0 .......... ASSUMED (unused by the [9]==1 path; real value
 *      unknown). RETIRE: J301 capture of a key frame.
 *   D4 rawkey map ...... KeyId->raw table lives in src/models/5510/keymap.c
 *      (fwpurity home; was profile.c). PROVEN: raw->[9]==1->DOWN(r0)->MSG
 *      C8/C9 argv (MBUSFRAME sweep S1-S7); the raw->keycode half is now
 *      FIRMWARE-GROUNDED (DOWN 0x313D84 + UP 0x313B2C fully enumerated: T1
 *      digits, T2 nav/soft/shift/chr/space/radio/player/vol, EXT default =
 *      (43,raw)) and the KeyId<->raw seating is CALIBRATED against MMI
 *      behavior (code submit U1, dialer glyphs U3/U8, NokiX EKEY table).
 *      STAR = 37 (EKEY_ASTERISK; the dialer renders '*' ONLY for 37 —
 *      NokiX: "the KEY_ASTERISK isn't used on 5510"). Raw 56 is the CHR key
 *      (dispatcher r4=45 = KEY_CHR; opens the abc special-char table
 *      organically, watch-proven @87.85M — earlier work mis-seated STAR at
 *      56; KK_CHR = 56 keeps that behavior). RADIO = 53 (r4=47 KEY_RADIO).
 *      HASH UNMAPPED (0/sentinel): r4=11 has NO producer in either
 *      dispatcher and the exhaustive organic sweep of raws 0-65 in
 *      abc-editor AND dialer (H1-H9/D1-D4) found no '#' producer (NokiX
 *      0x20='#' REFUTED: 32 = EKEY_QUESTION). SEND/END have NO lines: the
 *      5510 has no call keys (r4=14/15 unproducible). PWR = -1 (matrix).
 *      RETIRE: J301 capture showing actual [12] per physical key.
 *   D5 seq toggle ...... ASSUMED: seq increments per key frame (dedup is
 *      skipped on the [0]!=0x1F task-7 path, same as RESP1/2, so any seq
 *      works; distinct seqs keep the option open). RETIRE: J301 capture.
 *   D6 pacing gate ..... The peer holds frame N+1 until the CMT consumed
 *      frame N (RX FIFO empty AND engine back at 0 = rearmed), a proxy for
 *      the real board's ACK pacing (see EXTUI_OUT_ESC_WRITES). Without it
 *      an RX reopen blasts DOWN+UP back-to-back and the UP desyncs (3-sink
 *      cascade), wedging the repeat gate [0x125C0C] (nav-proven). The
 *      engine-ready read is the same observation class as the D1 probe.
 *      RETIRE with D1 (pace on TX ACK bytes on real wire bytes).
 */
#ifndef HW_EXTUI_H
#define HW_EXTUI_H

#include <stdint.h>

struct Mad2;

/* MBUS UART port offsets (from MMIO_BASE 0x20000). */
#define EXTUI_MBUS_CTRL 0x18u
#define EXTUI_MBUS_STAT 0x19u
#define EXTUI_MBUS_DATA 0x1Au

/* Inter-frame pacing gate: a frame must NOT start while the previous frame
 * is still unconsumed. The CMT is "ready" when its RX FIFO is empty AND the
 * MBUS engine is back at 0 (RX-post + rearm done). Without this, an
 * RX-window reopen (or any drain stall past the key hold) blasts DOWN+UP
 * back-to-back; the DOWN's rearm then eats the UP's head byte, the engine
 * desyncs (3-sink cascade), the UP never assembles, and the firmware
 * repeat-gate cell [0x125C0C] wedges -- all later T2 keys die while T1
 * digits live (nav-proven). DEBT D6: the engine-ready observation is a proxy
 * for the real board's ACK pacing (next frame only after the CMT ACKs the
 * previous one); ACKs are unobservable here (TX stall + the [0]-shim path
 * skips ACK), so readiness is read off the engine state like the D1 probe.
 * The escape reopens the gate after EXTUI_OUT_ESC_WRITES bus writes even if
 * the frame was never consumed (sluggish keys, never stuck keys).
 * RETIRE with D1: on real wire bytes every frame is ACKed and the peer can
 * pace on TX ACK bytes instead of this observation. */
#define EXTUI_OUT_ESC_WRITES 2000000u

/* POWER_UP_IND schedule: first pump with MBUS RX enabled AND no CMT TX byte
 * in the last EXTUI_TX_QUIET_WRITES bus writes. The MBUS is half-duplex
 * (RX/TX share the 0x11CDD8 engine state), so announcing mid-TX collides and
 * the frame is lost (observed: first-RX-enable delivery at ~2.9M never
 * assembles); the CMT's serial-init TX burst must drain first. Bus writes
 * (not rtc_mono, which advances in event-driven bursts under the quiescent
 * bypass, and not bus reads, which the core fast-paths past the hook) are
 * the silence-proof progress clock: CCONT/display/MMI writes tickle
 * continuously while firmware runs, so this trigger cannot deadlock.
 * Additionally the first TX byte must have been seen (or a write-count
 * fallback passed), so a not-yet-started init TX burst cannot collide with
 * the announcement. Queue delivery is safe early (task queues exist from
 * RTOS init; the waiter consumes whenever it runs). End-to-end delivery
 * proven live at 3M and 13M steps. */
#define EXTUI_TX_QUIET_WRITES 2000u
#define EXTUI_MIN_WRITES 150000u

/* Authorized [0]=30 shim — CMT MBUS RX driver RAM layout (same driver, both
 * builds; v3.50 = v3.53 - 0x30C): engine state byte at STATE (0..6 RX states,
 * 7 TX, 8 frame-done/sink), 16-bit BE remaining-count at STATE+6, assembled
 * frame bytes at FRAMEBUF. The shim probes both builds' addresses; the
 * triple gate (state==6, count==0, complete-frame signature) can only fire
 * at the live build's buffer. v3.53 engine 0x384176/state 0x11CDD8/framebuf
 * 0x11CDE4; v3.50 engine 0x3822E2/state 0x11CACC/framebuf 0x11CAD8.
 * ST1FLAG: the stage-1 completion flag the SELFTEST-fwd builder ORs with
 * 0x04 (v3.53 0x335AE4 -> [0x125C2A]; v3.50 0x334670 -> [0x1257AE]).
 * Unlike the framebuf gate, the flag is single-bit, so it is selected by
 * build (MCU version header "V 03.5X" at 0x2001FC), never dual-probed. */
#define EXTUI_SHIM_NCAND 2u
extern const uint32_t extui_shim_state[EXTUI_SHIM_NCAND];
extern const uint32_t extui_shim_framebuf[EXTUI_SHIM_NCAND];
extern const uint32_t extui_shim_st1flag[EXTUI_SHIM_NCAND];
extern const uint32_t extui_mcu_version_base;

/* Key-frame shape (single definition; builder + shim matcher + the
 * regression test all derive from these). Offsets into the 15-byte wire
 * frame; see the bridge comment above for the layout. */
#define EXTUI_KEY_WIRELEN 15u
#define EXTUI_KEY_PAYLEN 7u
#define EXTUI_KEY_OPCODE 1u
#define EXTUI_KEY_O_DIR 10u
#define EXTUI_KEY_O_RAW 12u
#define EXTUI_KEY_O_SEQ 13u

/* Peer state. Must fit MbusState.peer_priv and be zero-init valid. */
typedef struct {
    uint8_t phase;      /* 0=idle 1=sending-powerup 2=powerup-done
                           3=sending-resp2 4=key-idle 5=sending-key */
    uint8_t tx_len;     /* TX sliding-window fill (<=11) */
    uint8_t tx_win[11]; /* last 11 TX bytes (SELFTEST-fwd matcher) */
    uint8_t pend[20];   /* pending RX frame bytes */
    uint8_t pend_len;   /* pending frame length */
    uint8_t pend_idx;   /* next pending byte to push */
    uint8_t armed2;     /* SELFTEST fwd seen -> load RESP2 */
    uint8_t tx_seen;    /* a CMT TX byte has been observed since boot */
    uint8_t keyq[4];    /* queued key events: (raw,dir) pairs, FIFO */
    uint8_t keyq_n;     /* queued events (0..2) */
    uint8_t keyq_seq;   /* next key-frame seq (DEBT D5: toggles per frame) */
    uint8_t out;        /* frame outstanding (DEBT D6 pacing gate) */
    uint32_t tx_quiet;  /* bus writes since last CMT TX byte (saturating) */
    uint32_t writes;    /* total bus writes observed (saturating, fallback) */
    uint32_t out_w;     /* writes since frame push (D6 escape; saturating) */
} ExtUiState;

/* BusOps for the 5510 profile (.bus). Defined in extui.c. */
struct BusOps;
extern const struct BusOps extui_bus_ops;

/* Key bridge (defined in extui.c; the rawkey table lives in the 5510
 * profile, reached via extui_5510_rawkey). */
int extui_key_frame(uint8_t *out, uint8_t dir, uint8_t rawkey, uint8_t seq);
int extui_shim_key_match(const uint8_t *mem, uint32_t mask, uint32_t fb);
void extui_key_event(struct Mad2 *m, uint8_t rawkey, int down);
/* KeyId -> daughterboard rawkey, or -1 when the key has no key-frame
 * encoding (PWR: matrix; unknown: unmapped). Defined in profile.c. */
int extui_5510_rawkey(int key_id);
/* (row,col) -> rawkey reverse lookup for the matrix-shaped key APIs, or -1.
 * Defined in keymap.c. */
int extui_5510_rawkey_by_line(int row, int col);

/* Both-direction UART traffic ring (diagnostic seam; see extui.c). The app
 * edge owns policy: enable/reset with extui_traf_on(1), read out with
 * extui_traf_w/at (wasm: dct3_web_extui_traf_*, nav --traf). Entry bit15 =
 * dir (1 = CMT->peer TX, 0 = peer->CMT RX), bits[7:0] = byte. */
void extui_traf_on(int en);
uint32_t extui_traf_w(void);
uint16_t extui_traf_at(uint32_t i);

#endif /* HW_EXTUI_H */
