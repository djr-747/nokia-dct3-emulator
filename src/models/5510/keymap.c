// Nokia 5510 keymap: matrix lines + daughterboard rawkey table.
//
// Split out of profile.c so the regression test (tests/test_5510_digit_bridge.c)
// links the REAL tables without dragging the whole model profile (whose shim
// address constants would collide with the test's fixtures). This file is still
// the fwpurity-sanctioned home for the literals (DEBT D4 in extui.h); the 5510
// profile reaches the lines via extern (keylines_5510/keylines_5510_n) and the
// shells reach the raw codes via extui_5510_rawkey* (declared in extui.h).
//
// 5510 keypad matrix — RE'd MAD2 path (v3.53; v3.50 same shape).
//
// The MAD2 matrix carries ONLY the PWR button: the IRQ0 ISR (0x3A73D8) reads
// the UIF source at 0x2002B and dispatches msg 0x41 (task 1) iff bit1 is set;
// the 0x41 decode (0x39DC14 <- 0x3A738C) reads the 0x2A column level with all
// rows driven and yields keycode 60 (PWR) iff column 1 is low, else 62 (none).
// There is NO row scan anywhere (0x28/0xA8 written once at init, never again
// through 120M steps): no MAD2 matrix position other than column 1 can ever
// decode. Verified end-to-end: col-1 edge + 0x2B bit1 -> keydown(60) ->
// MSG_KEYPRESS(60). The 0x2B-bit1 latch + read blend live in the keypad
// package + 5510 bus glue (src/hw/keypad/keypad.c, src/hw/extui/extui.c).
//
// The ISR's 0x2B-bit3 branch is NOT keypad: it arms timer 296 (EXT-UI
// presence-detect debounce, case2 = re-REQ). Digits/QWERTY/music arrive as
// RTOS messages only ([9]==1 via the EXT-UI task -> the same key down/up
// 0x313D84/0x313B2C); the 25-key QWERTY consumer (0x39DB9C + map 0x44D164)
// is dead (its init 0x39DB54 has no callers). The daughterboard key bridge
// (key frames through the extui peer + [0]-shim coverage, user-authorized
// 2026-10-02 like RESP1/RESP2) feeds that path; the KeyId -> rawkey table
// below is its fwpurity home (DEBT D4).
//
// Every (row,col) below must reverse-map to exactly one KeyId (the web key
// sequencer routes 5510 lines to the daughterboard bridge by line). PWR row
// is arbitrary: rows are never driven (all-low OR read), so every row decodes
// identically; column 1 is the load-bearing fact. All non-PWR lines are
// PLACEHOLDERS that decode 62 (none) — honest, since no MAD2 digit path
// exists. Do not "fix" them by repositioning; digits need the message bridge,
// not new (row,col). New keys avoid column 1 (the PWR line) except the
// pre-existing DOWN seat, so a stuck matrix bit can never ghost PWR.

#include "models/model.h"
#include "hw/extui/extui.h"  // extui_5510_rawkey* decls (defined here)
#include "models/5510/keymap.h"
#include "models/5510/mu4.h"

/* NPM-5 MU4 keypad. Each contact joins a P5 column to a P1 row.
 * P1.1 is not part of the seven sense lines. Nominal DCO frequency
 * follows the serial divider. The watch crystal supplies the timebase. */
const Mu4Profile mu4_npm5 = {
    .mclk_hz = 68u * 115200u, .crystal_hz = 32768,
    .key = {
        [ 1] = {3, 0x04}, [ 2] = {3, 0x40}, [ 3] = {3, 0x20}, [ 4] = {4, 0x04},
        [ 5] = {3, 0x01}, [ 6] = {4, 0x40}, [ 7] = {3, 0x80}, [ 8] = {2, 0x04},
        [ 9] = {2, 0x40}, [10] = {4, 0x20}, [11] = {2, 0x80}, [12] = {4, 0x01},
        [13] = {2, 0x01}, [14] = {4, 0x80}, [15] = {1, 0x20}, [16] = {0, 0x20},
        [17] = {2, 0x20}, [18] = {2, 0x10}, [19] = {4, 0x08}, [20] = {0, 0x08},
        [21] = {2, 0x08}, [22] = {1, 0x80}, [23] = {0, 0x80}, [24] = {5, 0x08},
        [25] = {3, 0x10}, [26] = {4, 0x10}, [27] = {0, 0x10}, [28] = {3, 0x08},
        [29] = {1, 0x01}, [30] = {0, 0x01}, [31] = {1, 0x08}, [32] = {0, 0x40},
        [33] = {0, 0x04}, [34] = {1, 0x10}, [35] = {5, 0x10}, [36] = {1, 0x04},
        [37] = {1, 0x40}, [38] = {5, 0x20}, [39] = {5, 0x04}, [40] = {5, 0x01},
        [41] = {5, 0x40}, [42] = {5, 0x80}, [43] = {7, 0x20}, [44] = {6, 0x01},
        [45] = {6, 0x08}, [46] = {6, 0x10}, [47] = {6, 0x20}, [48] = {6, 0x40},
        [49] = {6, 0x80}, [50] = {7, 0x01}, [51] = {7, 0x04}, [52] = {7, 0x08},
        [53] = {7, 0x10}, [54] = {6, 0x04}, [55] = {7, 0x40}, [56] = {7, 0x80},
    },
};

const KeyLine keylines_5510[] = {
    {KK_1,1,2,0}, {KK_2,1,3,0}, {KK_3,4,5,0},
    {KK_4,2,4,0}, {KK_5,2,3,0}, {KK_6,2,2,0},
    {KK_7,3,4,0}, {KK_8,3,3,0}, {KK_9,3,2,0},
    {KK_STAR,4,4,0}, {KK_0,0,2,0},
    {KK_SOFT1,4,3,0},   // "Menu"
    {KK_SOFT2,0,4,0},   // "Names" / C (clear)
    {KK_UP,0,3,0}, {KK_DOWN,1,1,0},
    // UP sits at (0,3), NOT its 3310-scaffold (0,1): (0,1) is the PWR line
    // and every (row,col) must reverse-map to exactly one KeyId (the web key
    // sequencer routes 5510 lines to the daughterboard bridge by line).
    // Still placeholder (decodes 62); the bridge, not the matrix, carries UP.
    {KK_PWR,0,1,0},     // normal col 1 (NOT special: the fw never runs the
                        // 0xE0 special scan, so special_cols is unreadable)
    // Full-QWERTY board (all bridge placeholders; col 1 avoided throughout):
    {KK_VOLUP,0,0,0}, {KK_VOLDOWN,1,0,0},
    {KK_SHIFT,0,5,0}, {KK_CHR,0,6,0}, {KK_SPACE,0,7,0},
    {KK_RADIO,1,4,0}, {KK_PLAYER,1,5,0},
    {KK_PLUS,1,6,0}, {KK_COMMA,1,7,0}, {KK_DOT,2,0,0},
    {KK_COLON,3,0,0}, {KK_QUESTION,4,0,0},
    {KK_A,5,0,0}, {KK_B,5,2,0}, {KK_C,5,3,0}, {KK_D,5,4,0},
    {KK_E,5,5,0}, {KK_F,5,6,0}, {KK_G,5,7,0},
    {KK_H,6,0,0}, {KK_I,6,2,0}, {KK_J,6,3,0}, {KK_K,6,4,0},
    {KK_L,6,5,0}, {KK_M,6,6,0}, {KK_N,6,7,0},
    {KK_O,7,0,0}, {KK_P,7,2,0}, {KK_Q,7,3,0}, {KK_R,7,4,0},
    {KK_S,7,5,0}, {KK_T,7,6,0}, {KK_U,7,7,0},
    {KK_V,2,5,0}, {KK_W,2,6,0}, {KK_X,2,7,0},
    {KK_Y,3,5,0}, {KK_Z,3,6,0},
    // KK_3 sits at (4,5), NOT its 3310-scaffold (4,1): column 1 is the PWR
    // line and seats only PWR + the legacy DOWN seat (see below).
    // NO KK_SEND/KK_END lines: the 5510 has no green/red keys (no
    // PICKUP/HANGUP producer in either key dispatcher — see below).
};
const int keylines_5510_n = (int)(sizeof(keylines_5510) / sizeof(keylines_5510[0]));
_Static_assert((int)(sizeof(keylines_5510) / sizeof(keylines_5510[0])) == KEYLINES_5510_N,
               "KEYLINES_5510_N drifted from keylines_5510");

// Daughterboard rawkey map (DEBT D4 in extui.h): logical KeyId -> key-frame
// [12] rawkey. This file is the fwpurity-sanctioned home for these literals;
// the web key sequencer reaches them via extui_5510_rawkey*.
// PROVEN by the MBUSFRAME sweep + unlock/dialer runs (S1-S7, U1-U12): frame
// -> [9]==1 (LR 0x335CC5 direct / 0x335C0B repeat gate) -> DOWN/UP(r0=raw)
// -> MSG C8/C9 with r4 below. NokiX keycode names from sdk/.../ui_messages.h
// (KEY_* base codes, EKEY_* extended codes, KEY_EXTENDED = 43 = 0x2B).
//
// The DOWN dispatcher (0x313D84; UP 0x313B2C mirrors it) decodes raw->r4 via
// two jump tables plus three singles (v3.53; disfw-verified, both dispatchers
// fully enumerated — every value below is a firmware mov r4,#K, not a guess):
//   T1 (raw 8..21 -> r4): 8:2 9:3 10:EXT 11:1 12:EXT 13:4 14:EXT 15:10
//                          16:9 17:5 18:7 19:EXT 20:8 21:6
//   T2 (raw 43..56 -> r4): 43:SPACE* 44:25 45:24 46:23 47:EXT 48:EXT 49:44
//                          50:48 51:17 52:16 53:47 54:26 55:EXT 56:CHR*
//   singles: raw 36,37 -> EXT; raw 60 -> r4=60 (PWR menu).
//   default (every other raw 0..255): EXT = MSG C8/C9 (43,raw).
// SPACE* (raw 43): r4=46 KEY_SPACE in numeric mode, EKEY_SPACE (43,43) in
// alpha mode (gated on [0x13FC4D]/[0x13FC57]). CHR* (raw 56): r4=45 KEY_CHR,
// or r4=12 KEY_ASTERISK iff [0x13FC50]==115 — a branch with no Thumb writer
// (setter(1) x4 BL callers + =1 + inc-while-<196; ARM writer not excluded;
// likely vestigial), so CHR in practice.
// Digits 1-9,0 = T1 raws yielding r4 1-9,10 (code "12345" accepted, U1;
// dialer glyphs "2"/"0", U3/U8). SOFT1/MENU=44, SOFT2/NAMES=54, UP=46,
// DOWN=45 (repeat-gated, r4 25/26/23/24; MENU submits the code, U1).
// Letters/punct: raw == EKEY_*, verified two ways — the dispatcher default
// arm posts (43,raw) for every one, and the abc-editor renders the matching
// glyph ((43,raw)->char: 1:s 2:d 3:g 4:w 5:f 6:e 7:a 10:t 12:R 14:q 19:y
// 22:p 23:o 24:n 25:j 26:u 27:i 28:h 29:; 30:l 31:, 32:' 33:k 34:. 35:m
// 36:+ 37:* 38:b 39:x 40:v 41:c 42:z 43:space; dialer renders p/w/+/* only).
// (NokiX names 29 COLON and 32 QUESTION; the editor's unshifted glyphs are
// ';' and '\'' — same physical keys, shifted legends.)
// STAR = 37 (EKEY_ASTERISK — NokiX: "the KEY_ASTERISK isn't used on 5510";
// the dialer renders "2*0" for 2/*/0 — nav-proven). Earlier work seated STAR
// at 56, but 56 is the CHR key (dispatcher mov r4,#45 = KEY_CHR; it opens the
// special-char table in the abc-editor — CHR behaviour, organically verified
// @87.85M — and is ignored by the dialer). KK_CHR = 56 keeps that behavior.
// The QWERTY shell has two punctuation contacts. The daughterboard
// sends the same raw value on press and release regardless of Shift.
// NPM-5 v3.50 and v3.53 process Shift (49) in firmware, either as a
// tap or a held key. In the text editor, 37 gives * or / and 36 gives
// + or #. The dialler accepts *, + and # and ignores the slash.
// Other shifted punctuation in the editor: 29 colon, 31 hyphen,
// 32 double quote, 34 question mark.
// The table's Use-select is the plain SELECT softkey (menu inserts the
// highlighted glyph — nav-proven; no separate table-select key exists).
// Music keys: PLAYER = 50 (r4=48 KEY_PLAYER, the music-note key), RADIO = 53
// (r4=47 KEY_RADIO). Volume: VOLUP = 52 (r4=16), VOLDOWN = 51 (r4=17) —
// NOTE the order (51=DOWN, 52=UP), straight from the dispatcher.
// MMI calibration (nav, v3.53): SMS abc-editor types letters + space
// ("hello world"), shift uppercases the next letter, punct renders +,.:'; the
// music player (Music#8 -> 8-1) opens to 00:00 and volup/voldown drive the
// Music-volume OSD. PLAYER/RADIO had no effect at standby or in the
// radio application without the music board. On v3.50 with MU4 R061,
// nav jack:stereo=on enables Music > Radio. Removing the plug displays
// "Please connect headset" with either controller.
// The 5510 menu honors up/down/select/back. Digits and letters fall
// through to their normal handlers. A digit opens the dialer for emergency
// calls, and a letter exits to standby. The same C8 digit delivery drives
// the code editor and dialer.
// HASH and SLASH have no separate raw codes. Neither dispatcher produces
// r4=11. Raw 32 is EKEY_QUESTION and gives an apostrophe in the editor.
// SEND/END UNMAPPED: r4=14/15 (PICKUP/HANGUP) have
// NO producer in either dispatcher or the matrix — the 5510 has no call keys.
// RAW 60 (r4=60 PWR menu) has no KeyId: PWR travels the matrix, never a frame
// (PWR = -1). Raws 0/47/48/55/57-59/61-65 post unknown extended codes the
// editor clamps to 'y' (47-65) or ignores (0) — not physical keys.
// NOTE: table value 0 = unmapped sentinel (no frame; falls to the matrix
// which decodes 62/none — honest for keys with no proven raw).
static const int kRawkeyH1[KK_COUNT] = {
    [KK_1] = 11, [KK_2] = 8, [KK_3] = 9,
    [KK_4] = 13, [KK_5] = 17, [KK_6] = 21,
    [KK_7] = 18, [KK_8] = 20, [KK_9] = 16,
    [KK_0] = 15, [KK_STAR] = 37, [KK_HASH] = 0,
    [KK_SOFT1] = 44, [KK_SOFT2] = 54, [KK_UP] = 46, [KK_DOWN] = 45,
    [KK_VOLUP] = 52, [KK_VOLDOWN] = 51,
    [KK_SPACE] = 43, [KK_SHIFT] = 49, [KK_CHR] = 56,
    [KK_RADIO] = 53, [KK_PLAYER] = 50,
    [KK_PLUS] = 36, [KK_COMMA] = 31, [KK_DOT] = 34,
    [KK_COLON] = 29, [KK_QUESTION] = 32, [KK_SLASH] = 0,
    [KK_A] = 7, [KK_B] = 38, [KK_C] = 41, [KK_D] = 2, [KK_E] = 6,
    [KK_F] = 5, [KK_G] = 3, [KK_H] = 28, [KK_I] = 27, [KK_J] = 25,
    [KK_K] = 33, [KK_L] = 30, [KK_M] = 35, [KK_N] = 24, [KK_O] = 23,
    [KK_P] = 22, [KK_Q] = 14, [KK_R] = 12, [KK_S] = 1, [KK_T] = 10,
    [KK_U] = 26, [KK_V] = 40, [KK_W] = 4, [KK_X] = 39, [KK_Y] = 19,
    [KK_Z] = 42,
};
int extui_5510_rawkey(int key_id) {
    if (key_id <= KK_NONE || key_id >= KK_COUNT) return -1;
    if (key_id == KK_PWR) return -1;
    {
        int r = kRawkeyH1[key_id];
        if (r <= 0) return -1;
        return r;
    }
}
int extui_5510_rawkey_by_line(int row, int col) {
    for (int i = 0; i < keylines_5510_n; i++)
        if (keylines_5510[i].row == row && keylines_5510[i].col == col)
            return extui_5510_rawkey(keylines_5510[i].id);
    return -1;
}
