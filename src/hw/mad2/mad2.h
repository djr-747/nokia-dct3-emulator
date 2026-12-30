// MAD2 platform device model (Phase 2/3; HW-handle home src/hw/mad2 since 10.14).
//
// Implements the peripheral behaviour the firmware needs to get past hardware
// bring-up, behind the dct3_core I/O hooks. Memory is still RAM-backed by the
// core; this layer overrides reads and observes writes for the device registers
// in the primary I/O window (0x20000) plus the GENSIO-attached chips (CCONT
// power controller, PCD8544 LCD) that hang off it.
//
// Registers/protocol are from Project Blacksphere.

#ifndef MAD2_H
#define MAD2_H

#include <stdint.h>

#include "core/dct3_clock.h"

#include "models/model.h"   // ModelProfile, FwAddrs, LCD_MAX_*
#include "dsp/hle/rom6.h"   // Rom6Dsp (clean-room ref DSP state), mad2_dsp_rom6
#include "dsp/hle/rom4.h"   // Rom4Dsp (ROM-4 network engine state), mad2_dsp_rom4
#include "hw/mbus/mbus.h"           // MbusState MBUS UART (owned instance, Phase 10)
#include "hw/keypad/keypad.h"       // KeypadState UIF keypad (owned instance, Phase 10)
#include "hw/eeprom/eeprom.h"       // SerialEeprom external 24Cxx
#include "hw/flash/flash.h"         // FlashState CFI flash (owned instance, Phase 10)
#include "hw/display/display.h"     // DisplayState PCD8544/SED1565 (owned instance, Phase 10)
#include "hw/mad2/gensio.h"
#include "hw/mad2/register_ports.h"
#include "hw/ccont/ccont.h"         // CcontState/RtcState/WdtState (owned instances, Phase 10)
#include "hw/sim/sim.h"             // SimState SIMI UART + T=0 (owned instance, Phase 10)
#include "mad2/cobba.h"           // CobbaRfState RF/BTS runtime (owned instance, Phase 6)
#include "host/rf_interference.h" // host-only RF speaker-demodulation state

// Forward-declared: the reset/diag entries below take the owning machine
// (Phase 10A). mad2.h cannot include machine/machine.h (it includes this
// header) — callers pass the machine they already hold.
#ifndef DCT3_MACHINE_TYPEDEF
#define DCT3_MACHINE_TYPEDEF
typedef struct Dct3Machine Dct3Machine;
#endif

typedef int (*Dct3AudioInput)(Mad2 *, int, uint64_t sample_cycle, int16_t *);

/* The programmed divider transfers to the running countdown on a
 * later prescaler edge. Counter and countdown are projections from
 * the last transfer, including when the divider is unchanged. */
typedef struct {
    uint64_t origin;           // elapsed Timer0 pulses at the last load
    uint64_t reload;           // pending divider transfer, ARM cycles
    uint64_t sample;           // next low or high sample, ARM cycles
    uint32_t matches;
    uint16_t base;             // count at origin
    uint16_t dest;
    uint16_t next_dest;        // halfword in transit on the peripheral bus
    uint8_t dest_pending;      // commit after servicing the store's cycles
    uint8_t divider;
    uint8_t next_divider;
    uint8_t wait_low;          // acknowledged, needs a sampled mismatch
} CtsiTimer0;

/* Command readback and delivery have different timing at FIQ enable.
 * The ARM and both DSP schedulers must see the same effective gate. */
static inline bool ctsi_fiq_blocked(uint8_t control, uint8_t enable_steps)
{
    return (control & 2u) || enable_steps;
}

enum { MAD2_RESET_COLD = 1u, MAD2_RESET_WATCHDOG = 2u, MAD2_RESET_SOFTWARE = 4u };

struct Mad2 {
    const CcontSerialOps *ccont_serial;
    Dsp54RfProtocol board_protocol;  // selected at construction, including warm reset

    // Active model profile (geometry, ASIC config, memory map, boot knobs) and the
    // firmware addresses resolved against the loaded image (signatures + fallbacks).
    // Set by mad2_init(); the shell fills `fw` via model_resolve() after loading flash.
    const ModelProfile* model;
    // Optional per-instance DSP backend override (COSIM/fallback selection).
    // NULL = use the model's default DSP ops.
    const struct DspOps* dsp_override;
    // Ownership root for DSP backends that carry per-instance runtime state
    // (dsp54 refactor Unit 2).  Allocated by the backend's DspOps.init, freed
    // by its destroy; the pointer is the ownership root, NOT the snapshot
    // format — snapshot state travels through the DspOps snapshot hooks.
    void*     dsp_backend;
    // Faithful ROM-6 DSP engine state machine — held BY VALUE so the core
    // memset builds/destroys it per boot. Only the DSP module interprets it; MAD2 just
    // stores the bytes. P0: engine delegates to legacy so this is unused until P1.
    Rom6Dsp   rom6;    // ROM-6 faithful engine state (by value, per-boot memset)
    Rom4Dsp   rom4;    // ROM-4 network engine state (by value, per-boot memset)
    /* Slice 3.3: native MCU-visible D2M observation lives in Dct3Machine
     * (machine/machine.h). It stays POD so whole-machine snapshots include
     * pending descriptors and cursor/dedup state; no file-static observer
     * state is permitted. */
    FwAddrs  fw;

    // Flash chip (Intel/Sharp command set). The array is the core's RAM backing
    // (code executes from it directly), so the device programs into `mem`.
    uint8_t* mem;               // core RAM backing (set by harness/web shim)
    uint32_t mem_mask;          // address mask for `mem`
    // Flash chip (Intel/Sharp command set) — hw/flash/flash.h carries the
    // CFI FSM contract (held by value; geometry seeded by flash_init).
    FlashState flash;

    // CCONT power/RTC/ADC/watchdog chip — hw/ccont/ccont.h carries the register,
    // cascade, wall-clock, and watchdog contract (held by value; seeded at init).
    // Scheduler-owned clock edges stay machine-side below.
    CcontState ccont;
    GensioState gensio;
    RtcState   rtc;
    WdtState   wdt;

    // Machine cycle clock. now(wall) = rtc.base (captured when the firmware
    // writes the RTC regs) + elapsed mono. A static RTC freezes the clock AND
    // leaves the backlight stuck on (firmware times backlight-off ~30 s off it).
    uint64_t rtc_mono;          // monotonic cycle accumulator (undoes the core's rebase)
    uint32_t rtc_last_cyc;      // last raw cpu->cycles seen (for the delta)
    uint32_t battery_rise_remaining; // Charge still needed for one voltage step while current is off

    // CCONT routes unmasked charger and RTC sources to MAD IRQ2.
    // The clock and wake comparator live in RtcState above.
    uint64_t battery_deadline; // next voltage step or end of supply hold-up (0 = disarmed)
    uint32_t rtc_last_min;      // last RTC minute index seen, for the RTC-MIN (INT5) edge
    uint64_t rtc_sec_next;      // next-second target for the RTC-SEC (INT4) edge (bitplane fires per-second)
    uint64_t rtc_min_edges;     // count of RTC-MIN (INT5) interrupts raised (diagnostic)
    uint32_t cur_io_pc;         // Issuing ARM PC when a DSP bus trace is attached

    // --- Clean power-off and alarm wake ------------------------------------
    // The runner observes power_off at instruction boundaries. An armed
    // RTC can start a new boot on battery with the power key released.
    uint8_t  reserved_power;    // Old MCORE copy of the CCONT calibration byte
    uint8_t  power_off;         // WDT/reg05 shutdown or loss of the battery supply
    uint8_t  power_off_commit;  // diagnostic power cut marker
    uint8_t  power_off_armed;   // POWEROFF enables the marker only

    // DSP stub: boot code-block upload handshake (two ping-pong mailbox slots).
    // (F-A: the ack slots/count moved into the backend-owned DspDriverState;
    // exactly one backend is active per boot, so no shared copy remains.)
    uint32_t dsp_boot_irq_ctr;  // per-model DSP ops scratch (e.g. 8850 IRQ4 pacing)

    // Bits 0..2 identify cold, watchdog and software starts. A pending
    // request is consumed once. The previous cause remains readable.
    uint8_t  reset_ctrl;        // 0x20001
    uint8_t  reset_request;     // next MAD2_RESET_* cause, zero when idle

    // Reset reason and fault-site context are diagnostic only. Firmware writes the reason
    // before requesting reset; host policy never resumes execution from saved PC/CPSR/LR.
    // --- Reset diagnostic narrative (10A-1: owned by Dct3Machine) ---
    // Was ~60 members here (reason discrimination, entry hooks,
    // assert/stage rings, heap/fatal attribution, post-mortem text). Now lives at
    // Dct3Machine.diag (machine/machine.h); narrative in docs/watchdog-*.md.

    // Interrupt controller (CTSI) + timers.
    uint8_t  fiq_pending;       // 0x08  (1=active; write 1 to clear)
    uint8_t  irq_pending;       // 0x09
    uint8_t  fiq_mask;          // 0x0A  (1=masked, 0=passed)
    uint8_t  irq_mask;          // 0x0B
    uint8_t  int_ctrl;          // 0x0C  (global enable)
    uint64_t fiq3_deadline_cyc; // rtc_mono deadline for MBUS timer kickoff FIQ3 (0 = inactive)

    CtsiTimer0 t0;
    uint64_t sleep_next;        // first count after the 15-bit wrap
    uint8_t  fiq8_ctrl;         // 0x16 EN, ACT and MSK
    uint8_t  intctrl_gate;      // master interrupt gating policy saved with the controller state
    uint8_t  fiq_enable_steps;  // advancing ARM boundaries until master FIQ opens
    uint64_t fiq8_next_cyc;     // next ACT deadline (0 = disabled)
    uint64_t fiq8_ticks;        // activity ticks, including masked ticks

    // MBUS UART transmit engine (0x18 control / 0x19 status / 0x1A data) +
    // receive FIFO — hw/mbus/mbus.h carries the register/behavior contract
    // (held by value; zeroed with the machine).
    MbusState mbus;
    uint8_t  audio_accessory; // Physical attachment, hook and GenIO edge state. Zero is empty.

    // DSP code-block upload handshake (boot). The MCU uploads DSP code blocks from
    // its own list; per block it copies the data into shared RAM, writes the reply
    // word [0x100E4] (=0x0002 "more", =0x0004 "done") and enables the DSP. The real
    // DSP would consume each block, clear [0x100E4], post the next request to
    // [0x100E2] and raise IRQ4. We don't run the DSP, so we model that ack: on a
    // "more" reply, after a short delay, clear [0x100E4], set a [0x100E2] request,
    // and raise IRQ4 so the firmware uploads its next block — until it writes "done".
    // (F-A: the code-block upload handshake moved into DspDriverState.)
    /* Threaded execution writes this clock on the DSP worker. Keep it away
     * from main's FIQ deadline reads and per-instruction MCU stamp writes.
     * Explicit spacing also works for ordinary, non-cache-aligned calloc. */
    uint8_t dsp_clock_guard_before[64];
    uint64_t dsp_steps;         // free-running per-step tick counter (the DSP tick runs
                                // once per emulated step). Used to time the keep-alive start
                                // off a fixed step budget instead of peeking MCU-private RAM.
    uint8_t dsp_clock_guard_after[64];
    uint64_t mcu_steps;         // MCU instruction-step clock, stamped by harness_observe()
                                // from the runner loop counter: the exact join key onto
                                // WATCH/SENDLOG/RAMDUMPAT lines. (rtc_mono is ARM cycles,
                                // dsp_steps is DSP ticks: neither joins onto MCU steps.)

    /* Reclaim eight reserved MCORE bytes next to the MCU stamp.
     * The derived wake time is cleared on save and on restore. */
    PeripheralClock peripherals;
    uint8_t  reserved_dsp_msg_config[27];
    uint32_t reserved_dsp_msg_delay;

    // DSP self-test responder (faithful organic boot, no verdict spike). The firmware
    // streams the DSP self-test request (records 19/20/21/22 + IMEI, then a [13,0]
    // "command 13" trigger) over MDISND, marks verdict bit2 ([0x11FF15] |= 0x04 =
    // "DSP self-test pending") and blocks the self-test task waiting for the result.
    // We model the DSP replying: when bit2 is set, post a group-0x74 result [13,0] into
    // MDIRCV + raise FIQ0 -> dispatcher 0x2EE9B6 -> 0x2C2824 -> self-test task command-13
    // (0x2414C2) which clears bit2 (keeping bit6) -> verdict 0xC8. The MCU does the
    // verdict write itself; we only deliver the mailbox reply. Disable with DSPNOSELFTEST.
    uint8_t  dsp_selftest_off;       // env DSPNOSELFTEST: disable the responder (A/B)
    // (F-A: the replied one-shot guard moved into DspDriverState.)
    // DSP-visible triggers — the HLE DSP drives EVERY decision from signals a real DSP can
    // see (its HPI shared RAM), NEVER MCU-private RAM ([verdict], [dsp_uploaded]). The
    // self-test reply triggers on the observed MDISND {group 0x70, sub 0x0D} "run self-test"
    // request record (fw.mdisnd_q/mdisnd_tail); the DSP-ready gates (IRQ4 raise, Cobba
    // auto-consume) use the internal dsp_running latch (set at the first REAL block-ack pump
    // cycle, cleared when the MCU re-parks the boot-status word — a warm reboot re-arms it).
    // (F-A: the self-test request latch moved into DspDriverState.)
    uint8_t  reserved_dsp_siml_config;  // original MCORE slot
    // (F-A: the running/armed/MDISND latches moved into DspDriverState.)
    /* Native worker reads this policy every tick. Isolate it from Timer0
     * writers even when the allocation is not cache-line aligned. */
    unsigned char dsp_quiet_guard_before[64];
    uint8_t  dsp_hle_quiet;         // suppress HLE DSP signals during co-simulation
    unsigned char dsp_quiet_guard_after[64];
    // (F-A: the keep-alive suppress latch moved into DspDriverState.
    // COSIM-GROUNDED: the real ROM-4 DSP is SILENT on MDIRCV at standby —
    // it has no 0xE4 MDI-activity watchdog to feed. Default 0.)
    uint64_t irqs_raised;       // delivered count
    uint64_t fiqs_raised;       // delivered FIQ count (MBUS TxD etc.)

    // Keypad matrix (UIF) — hw/keypad/keypad.h carries the scan/IRQ contract
    // (held by value; seeded from the profile by keypad_init).
    KeypadState keypad;

    // External I2C EEPROM. Firmware drives SDA and SCL through GENIO
    // at 0x20 and sets direction at 0x24. See ext_eeprom.c.
    uint8_t  i2c_eeprom[32768]; // storage for the largest chip, 24C256
    uint8_t  i2c_loaded;        // blob loaded yet?
    uint8_t  i2c_src_file;      // blob came from EE5110=<file> (saved-state rules)
    uint8_t  i2c_family_pending;// footer-seeded lowrec family deferred: flash unmapped at load
    uint32_t i2c_eeprom_writes; // bytes committed to the array (NVRAM auto-save)
    SerialEeprom i2c;         // GENIO slave, page latch and busy deadline

    // LCD framebuffer (DDRAM) + controller state — hw/display/display.h carries
    // the decode/render contract (held by value; geometry seeded by display_init).
    DisplayState display;
    RegisterPorts ports;

    // Backlight LEDs (GenIO outputs). LCD LEDs = McuGenIO 0x20020 bit3; keypad LEDs
    // = CTRL-I/O-3 0x20033 bit1. Observed (RAM still backs the registers for readback)
    // and surfaced to the web UI as the LCD glow + keypad button backlight.
    uint8_t led_lcd;
    uint8_t led_kbd;

    // Buzzer + vibra (PUP/PWM registers). Observed for the web Audio model; RAM
    // still backs the registers for firmware readback. PUP-control 0x15: bit5 =
    // buzzer enable, bit4 = vibra enable. Buzzer clock divider 0x1C (captured as
    // 16-bit via 0x1C low / 0x1D high — an 8-bit divider would be ultrasonic, so
    // the real width is logged/calibrated from an actual beep). 0x1E = volume.
    // Vibra control 0x1B = freq(bits0-4)+mode(bits5-6).
    uint8_t  buzz_on;          // 0x15 bit5 (current level)
    uint8_t  vibra_on;         // 0x15 bit4
    uint16_t buzz_div;         // 0x1C(/0x1D) tone clock divider; confirmed 16-bit, freq = 13e6/div
    uint8_t  buzz_vol;         // 0x1E
    uint8_t  vibra_ctrl;       // 0x1B
    uint64_t buzz_writes;      // count of divider writes
    // Rising-edge latch so the web Audio model never misses a sub-frame chirp (e.g.
    // Snake's eat-food blip): a beep that enables+disables between two ~16 ms browser
    // frames would be invisible to a level poll. buzz_edges counts off->on transitions
    // since the page last drained it; buzz_div_at_edge snapshots the divider at the edge.
    uint8_t  buzz_edges;
    uint16_t buzz_div_at_edge;

    // Host PCM output. COBBA supplies one held earpiece sample at 8 kHz.
    // The host routes channel 1 to the selected mixer or playback timeline.
    // PA20/PA21 control writes never enter this stream. Optional capture
    // records the routed sample before host buzzer mixing.
    void   (*pcm_sink)(struct Mad2* m, int ch, int16_t sample);
    double   pcm_rate;
    // Unified audio mixer (emu_audio.c): synthesizes the PWM buzzer into the SAME
    // pcm_sink PCM stream, so every harness plays ONE PCM channel regardless of the
    // source — the cosim DSP codec (DXR tap) and the buzzer both arrive as PCM, and
    // a harness never branches on DSP type. Clocked off rtc_mono; the HLE
    // mixer uses EMU_AUDIO_HZ while the real codec uses DCT3_CODEC_HZ.
    // No-op when pcm_sink is NULL (headless boots stay byte-identical). Once the codec
    // speaks (pcm_codec_seen) ch1 runs at codec cadence and the buzzer folds into each
    // codec frame; pre-takeover the mixer renders it at EMU_AUDIO_HZ. When the codec
    // frame clock is gated off (idle DSP standby: ring/composer with no TCH), no
    // frames arrive to carry the buzz, so the mixer drives the 8 kHz voice itself
    // (stale-carrier substitute) — ch1 stays codec-cadence throughout.
    uint64_t audio_last_cyc;    // absolute PCM sample index (on the EMU_AUDIO_HZ grid)
                                // rendered so far by emu_audio_render — the mixer cursor
    uint64_t audio_last_codec_cyc; // rtc_mono of the last codec-cadence ch1 sample, HW frame
                                // or stale-carrier substitute — drives the substitute when
                                // the codec frame clock is gated off (idle DSP standby)
    uint64_t audio_rf_last_cyc; // independent fixed-rate RF speaker sideband cursor
    uint32_t audio_buzz_phase;  // buzzer square-wave phase accumulator (Q16 of a cycle)
    uint32_t audio_tone_ph1;    // DSP HLE tone osc1 (DTMF high / beep) phase accumulator (Q16)
    uint32_t audio_tone_ph2;    // DSP HLE tone osc2 (DTMF low) phase accumulator (Q16)
    uint16_t audio_env;         // voice envelope (Q8, 0..256): short attack/release so a tone
                                // starting/ending mid-phase doesn't hard-step (click)
    uint32_t audio_c_buzz;      // cached voice params for the release ramp — the waveform
    uint32_t audio_c_t1;        //   keeps ringing down at its last pitch after the register
    uint32_t audio_c_t2;        //   gates it off (Q16 phase increments; 0 = voice not active)
    int32_t  audio_buzz_lp1;    // buzzer tone-shaping filter state: two cascaded one-pole
    int32_t  audio_buzz_lp2;    //   low-passes (the piezo disc + case grille roll off the
                                //   square's high harmonics; a raw square is harsher than
                                //   the physical buzzer ever sounded)
    uint8_t  pcm_codec_seen;    // set by the DSP DXR tap on its first ch1 sample: the cosim
                                // codec owns ch1 from here on, so the HLE tone stands down
                                // (the codec plays it) while the buzzer keeps mixing at
                                // codec frame cadence (emu_audio_buzz_codec_step)
    /* Optional host-speaker RF pickup.  The signal state and emission cursor
     * are per machine; the source intervals come only from accepted physical
     * handset uplink events and never feed back into the radio model. */
    RfInterference audio_rf_interference;
    CobbaRfTxEmission audio_rf_emission;
    uint64_t audio_rf_emission_sequence;
    // DCT3 COBBA PCM sample rate. The Nokia NSE-1 System Module service
    // manual (ref/nokia_5110_mobil_telefon_service_manual/03sys.pdf, p.3-31)
    // pins the physical clock chain: COBBA supplies PCMDClk at
    // 1.000 MHz and divides it by 125 to supply PCMSClk at 8.0 kHz. One
    // serial frame transfers one PCM sample and drives one resident vec20
    // interrupt. The former 18,642 Hz value inferred an absolute clock from
    // a presumed 900 Hz keypad tone; that premise contradicted the documented
    // hardware clock and over-consumed the resident DSP speech ring.
    #define DCT3_CODEC_HZ 8000

    // HLE mixer (emu_audio.c) output rate. NOT the codec rate: the codec rate only matters
    // for real codec PCM (cosim DXR). The HLE buzzer is a SQUARE wave — synthesized naively
    // at 18.6 kHz its folded harmonics alias into audible grit (Nyquist 9.3 kHz; ringtone
    // dividers can even be ultrasonic). 48 kHz matches what the legacy SDL synth used and
    // what audio devices natively run, so the resample is ~1:1. The mixer publishes this
    // via pcm_rate; the codec DXR tap overrides pcm_rate when a real codec takes the sink.
    #define EMU_AUDIO_HZ 48000

    // --- dbgcon: EMULATOR-ONLY developer console -----------
    // A fake MMIO port block for diagnostic patches (NokiX overlays, injected test
    // code): bytes written here render on the HOST console at run time. Lives inside
    // the hooked I/O window [0x10000,0x100000) at an address no DCT3 hardware decodes;
    // on a real phone these writes are inert. Reading DBGCON_CHAR returns 0xDEADBEEF
    // (truncated per access size, BE: byte=0xDE, half=0xDEAD) — the "am I running
    // under the emulator?" probe, so a patch can skip its logging on real hardware.
    //   CHAR : each written byte appends to a line buffer; '\n' (or 127 chars, or a
    //          FLUSH write) prints the line as "[dbgcon] <text>". 16/32-bit writes
    //          append their bytes MSB-first (big-endian store order).
    //   HEX  : any write prints immediately: "[dbgcon] pc=XXXXXX val=... (dec)".
    //   FLUSH: any write flushes a partial CHAR line.
    #define DCT3_DBGCON_CHAR  0x000DEAD0u
    #define DCT3_DBGCON_HEX   0x000DEAD4u
    #define DCT3_DBGCON_FLUSH 0x000DEAD8u
    char     dbgcon_buf[128];   // CHAR line assembly buffer
    uint8_t  dbgcon_len;
    uint32_t dbgcon_writes;     // total dbgcon port writes (test/diag observable)

    // --- SIM card interface (SIMI UART block, I/O 0x36-0x3F) -----------------
    // The DCT3 SIM reader is a dedicated UART (SIMI_*) the firmware drives over
    // I/O 0x20036-0x2003F, with FIQ6 = SIM-UART (RX/TX FIFO events) and FIQ7 =
    // card insert/remove detect. Confirmed against MADos hw/sim.c and the 3310
    // firmware's own SIM driver (init 0x2D49C8, reset 0x2D455E, FIQ6 ISR 0x2D490E,
    // sim_receive 0x2D4A06, sim_transmit 0x2D460E). We model a present card with a
    // canned ISO-7816 ATR + a T=0 byte engine + an in-memory GSM 11.11 EF tree, so
    // the firmware's SIM detect / ATR / EF reads succeed and disp49 (sim_func, the
    // SIM gate) clears faithfully — no anonymous-access poke. NO crypto (RUN GSM
    // ALGORITHM is the separate network-auth wall, out of scope).
    //
    // Register shadows (offsets within the 0x20000 window):
    //   0x36 SIMI_TXD      0x37 SIMI_RXD      0x38 SIMI_UART_INT  0x39 SIMI_CTRL
    //   0x3A SIMI_CLK_CTRL 0x3B SIMI_TXD_LWM  0x3C SIMI_RXD_QUE   0x3D SIMI_RXD_FL
    //   0x3E SIMI_TXD_FL   0x3F SIMI_TXD_QUE
    // SIMI UART + T=0 SIM (regs 0x36-0x3F, FIQ6 = UART, FIQ7 = card detect) —
    // hw/sim/sim.h carries the protocol/state contract (held by value; seeded by
    // sim_init). Models a present card with canned ATR + in-memory GSM EF tree so
    // SIM detect/ATR/EF reads succeed and the SIM gate clears with no pokes.
    SimState sim;

    // --- Host PCM source (HAL input channel) --------------------------------
    #define DCT3_PCM_SOURCE_ABSENT (-1)
    // The native COBBA frame clock calls this once per codec sample.
    // DCT3_PCM_SOURCE_ABSENT leaves the external ADC source disconnected. A nonzero
    // return supplies `sample`; zero is an explicit source underflow and the
    // bridge holds silence in the McBSP receive register. The result is
    // latched so one physical frame cannot consume multiple host samples.
    Dct3AudioInput pcm_source;
    int16_t pcm_source_latch[2];
    uint8_t pcm_source_valid_mask;

    // --- Legacy GSM-bridge cell state (slice 3.3: owned by Dct3Machine) ---
    // Per-machine bridge runtime (was process-global file statics in
    // mdi_gsm.c, then a Mad2 member). Plain data: snapshot-safe by
    // construction; see Dct3Machine.mdi_gsm in machine/machine.h.

    // --- COBBA RF/BTS runtime (slice 3.4: owned by Dct3Machine) --------------
    // Was the Mad2 member that replaced process-global g_rf; now lives at
    // Dct3Machine.cobba_rf in machine/machine.h. Mad2-only call sites reach
    // it through machine_from_mad2() (transitional, Phase 10.9 removes it).
};

// Initialise the device model for a given phone profile (geometry, ASIC config,
// battery/keypad defaults, firmware-address fallbacks). The shell then sets m->mem
// and calls model_resolve() to apply signatures over m->fw.
void mad2_init(Mad2* m, const ModelProfile* prof);
// Owned-backend lifecycle (dsp54 refactor): forward destroy to the active
// DspOps when it supplies the hook.  Reset is exposed through the typed
// Dct3Machine composition edge in machine/machine.h.
void mad2_dsp_backend_destroy(Mad2* m, const struct DspOps *dsp);

// The DSP ops actually driving this device: the runtime override when active,
// else the profile's engine (mad2_dsp_rom4 / mad2_dsp_rom6, or the native 5110's
// mad2_dsp_c54x cosim). Gate engine-dependent behaviour on THIS,
// never on m->model->dsp alone — the same selection mad2_read/write/tick dispatch on.
static inline const struct DspOps* mad2_active_dsp(const Mad2* m) {
    return m->dsp_override ? m->dsp_override : (m->model ? m->model->dsp : 0);
}

// Matches dct3_io_read_fn / dct3_io_write_fn (ctx = Dct3Machine*).
uint32_t mad2_read(void* ctx, uint32_t pc, uint32_t addr, int size, uint32_t ram_value);
void     mad2_write(void* ctx, uint32_t pc, uint32_t addr, int size, uint32_t value);

// Shared default DSP behaviour (the faithful 3310/legacy mailbox+FIQ0 model), exposed
// so the per-model C54x co-sim backend (src/dsp/c54x/mad2_dsp_c54x.c, native-only)
// can forward to it for the pass-through path while the real DSP runs alongside. These
// are the shared DCT3 mailbox bodies (src/mad2/dsp/dsp_rom4.c — the ROM-4 engine, the
// native 5110 c54x pass-through, and tests all call them).
int  dsp_mailbox_read (Mad2* m, uint32_t addr, int size, uint32_t ram_value, uint32_t* out, struct DspDriverState* drv);
int  dsp_mailbox_write(Mad2* m, uint32_t addr, int size, uint32_t value, struct DspDriverState* drv);
void dsp_mailbox_tick (Mad2* m, struct DspDriverState* drv);

// GSM bridge remainder (src/dsp/mdi/mdi_gsm.c): owned state/reset plus the
// DSP-radio responder, called from the live dsp_mailbox_tick path and
// self-gated by env GSMBRIDGE=1 (default OFF -> no effect). The broadcast
// tick path was deleted in Phase 8.9a (no production callers).
// Return the built-in test profile home PLMN. Kept for callers which do
// not own a Mad2 instance.
void mad2_sim_home_plmn(uint8_t out[3]);
// Decode the active home PLMN from the subscriber identity actually returned
// by EF_IMSI and the MNC length returned by EF_AD.
void mad2_sim_current_plmn(const Mad2* m, uint8_t out[3]);
// Parse a BTS PLMN override in "MCC-MNC" decimal form into 3-byte LAI
// packing. Returns 1 on success, 0 on malformed input.
int mad2_plmn_parse(const char *s, uint8_t out[3]);
// Return the active subscriber identity learned from EF_IMSI. The result is
// always NUL terminated; before the first card read it is the selected default.
void mad2_sim_current_imsi(const Mad2* m, char out[16]);
// --- Interrupt fabric (CTSI) -------------------------------------------------
// Peripherals raise/ack their interrupt LINE through these instead of poking
// fiq_pending/irq_pending directly (: peripherals signal via
// the shared fabric, never each other). `line` is the bit index 0..7; the
// per-line meaning is the CTSI wiring (e.g. FIQ0=DSP/MDIRCV, FIQ2=MBUS-RX,
// FIQ5=Timer1, FIQ6=SIM-UART, FIQ7=SIM-detect; IRQ0=keypad, IRQ2=CCONT cascade,
// IRQ4=Timer0/DSP-mailbox) — see the call sites' comments. (1 = pending; the
// firmware acks by writing 1 to IO_FIQ_ACT/IO_IRQ_ACT, a bulk mask clear that
// stays in mad2_bus.) These are the only sanctioned writers of the two bytes.
static inline void mad2_raise_fiq(Mad2* m, int line) { m->fiq_pending |= (uint8_t)(1u << line); }
static inline void mad2_raise_irq(Mad2* m, int line) { m->irq_pending |= (uint8_t)(1u << line); }
static inline void mad2_ack_fiq  (Mad2* m, int line) { m->fiq_pending &= (uint8_t)~(1u << line); }
static inline void mad2_ack_irq  (Mad2* m, int line) { m->irq_pending &= (uint8_t)~(1u << line); }

// Keypad edge/cover entry points live in hw/keypad/keypad.h (Phase 10);
// mad2.h re-exports the package header above, so no decls remain here.

// Persist the serial-bus external 24C16 EEPROM (5110/6110/3210) to a file — EE5110SAVE bake/persist.
void ext_eeprom_save(Mad2* m, const char* path);

static inline void mad2_advance_clock(Mad2 *m, uint32_t cycles)
{
    m->rtc_mono += dct3_elapsed_cycles(m->rtc_last_cyc, cycles);
    m->rtc_last_cyc = cycles;
}

// Advance the timers from the CPU cycle count and latch timer IRQs.
// `dsp` is the resolved backend (machine_active_dsp at the composition edge):
// the scheduler never reads the dsp_override mirror itself (10A-7).
void mad2_timers_tick(Mad2* m, const struct DspOps *dsp, uint32_t cycles);
// Earliest monotonic hardware-cycle deadline currently armed by any MAD2
// peripheral or asynchronous DSP backend. UINT64_MAX means no timed event.
// Same `dsp` ownership rule as mad2_timers_tick (10A-7).
uint64_t mad2_next_event_cycle(Mad2* m, const struct DspOps *dsp);
// Host-side power inputs are edges, not polled globals. These setters update
// the ADC surface and arm the corresponding CCONT/battery events immediately.
void mad2_set_battery_adc(Mad2* m, uint16_t adc);
void mad2_service_charger(Mad2* m);
enum { MAD2_ACCESSORY_HOOK_PRESSED = 0x80 };
bool mad2_accessory_is_handsfree(uint8_t state);
bool mad2_accessory_hookdet_high(uint8_t state);
void mad2_set_headset(Mad2* m, int connected);
void mad2_sim_set_present(Mad2* m, int present);
// Lowest unmasked pending IRQ/FIQ number (0..7), or -1 if none.
int  mad2_irq_poll(const Mad2* m);
int  mad2_fiq_poll(const Mad2* m);
/* One-pass per-step FIQ/IRQ front door (see src/hw/mad2/timer.c). */
void mad2_preempt_poll(const Mad2* m, int* fiq_out, int* irq_out);

// Display decode/render entry points live in hw/display/display.h (Phase 10)
// over the opaque DisplayState; mad2.h re-exports the package header above.

// Legacy ABI hook for the retired eager-recovery path. Always returns 0 and never mutates
// CPU or recovery state; callers should let firmware reach the MAD2 reset-request write.
int mad2_intercept_panic_early(Dct3Machine* mach, uint32_t reason, uint32_t resume_pc,
                               uint32_t resume_cpsr, uint32_t lr_diag,
                               uint32_t resume_sp, const char* source);

// Push an entry into the assertion-log ring. Host step loop calls this when PC hits
// m->fw.assert_log. Cheap: one ring slot write + one increment.
void mad2_record_assertion(Dct3Machine* mach, uint16_t code, uint16_t data, uint32_t lr);

// Push an entry into the staged-resets ring. Host step loop calls this when PC hits
// m->fw.reason_setter (the strb-r0-to-reason-byte helper). r0 is the reason being
// staged; LR is the caller's return addr.
void mad2_record_stage(Dct3Machine* mach, uint8_t reason, uint32_t lr);

// Capture banked LR/SPSR + current mode at fatal_handler entry, for the post-mortem.
void mad2_record_fatal(Dct3Machine* mach, uint8_t cpsr_mode, uint32_t lr_banked, uint32_t spsr);

// Record a heap allocation failure. Host step loop calls this when PC hits
// m->fw.malloc_fail (the blocking allocator's NULL-return / block-retry PC). LR is the
// caller left waiting for memory. Bumps heap_fail_count and stamps lr/cyc.
void mad2_record_heap_fail(Dct3Machine* mach, uint32_t lr);

// Render the post-mortem block into mach->diag.postmortem (snprintf). Called
// from the catch sites (both the early-intercept helper and the late
// `[0x20001]|=4` path). `source` is a short tag ("reboot-entry",
// "fatal-entry", "late-catch") that goes into the header line. Safe to call
// multiple times — the buffer is overwritten.
void mad2_render_postmortem(Dct3Machine* mach, uint32_t reason, uint32_t resume_pc,
                            uint32_t resume_cpsr, uint32_t lr_diag,
                            const char* source);

#endif // MAD2_H
