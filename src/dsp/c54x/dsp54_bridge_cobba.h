/* Private COBBA adapter state shared by the C54x bridge components. */
#ifndef DSP54_BRIDGE_COBBA_H
#define DSP54_BRIDGE_COBBA_H

#include <stdint.h>

/* ---- COBBA parallel port adapter (Unit 8 slice 2) ---- */
#define COBBA_PAR_NCTL 16
typedef struct {
    int      init;
    int      on;                       /* resolved enable (COBBAPAR / COBBA) */
    /* Snapshot-compatible observer slots. ctrl[0]/ctrl[1] mirror the latest
     * SPC0/SPC1 write; the remaining legacy slots stay zero.  No behavior
     * reads this duplicate of the authoritative C54x peripheral registers. */
    uint16_t ctrl[COBBA_PAR_NCTL];
    uint8_t  ctrl_seen[COBBA_PAR_NCTL];
    uint16_t latch[16];                /* last write per datapath port 0x30..0x3F */
    unsigned nwr_ctrl, nwr_port;       /* write counters (control frames / datapath ports) */
    uint16_t agc;                      /* port(0Dh) 14-bit AGC ADC nominal */
    uint16_t status;                   /* port(38h) hardware busy/result bits (7..5) */
    uint16_t meas_a, meas_b;           /* port(3Ah)/port(3Bh) measurement readback */
    uint16_t iq;                       /* port(39h) RX sample value (0 = silence) */
    /* Explicit DSP54_COBBA_{AGC,STATUS,MEASA,MEASB} overrides pin their
     * field: the lock-gated join below never overwrites a pinned value. */
    uint8_t  pin_agc, pin_status, pin_meas_a, pin_meas_b;
    /* Sticky register-hold latch: set by the first valid carrier
     * conversion. While set, off-channel tunes HOLD the last latched
     * meas_a/b + reg5/6 instead of restoring defaults (real COBBA result
     * registers never self-clear on retune). Zero until the first latch,
     * so a context that never converts keeps the static defaults. */
    uint8_t  meas_latched;
} Dsp54CobbaPar;

void cobba_parallel_latch_write(Dsp54CobbaPar *state, uint16_t port,
                                uint16_t value);

/* PA36 reports completion with the idle request bits clear. */
static inline uint16_t cobba_parallel_control_read(void)
{
    return 0x4000u;
}

/* ---- COBBA serial register-file adapter (Unit 11 item 3) ---- */
#define COBBA_NREG 16
typedef struct {
    int      init;
    uint16_t reg[COBBA_NREG];   /* 12-bit COBBA register file (analog measurements / control) */
    uint16_t identity_reg5;      /* firmware-selected identity bank, latched at init */
    uint16_t identity_reg6;
    uint16_t addr;              /* last addressed register (low nibble of port 0x2C) */
    int      rw;                /* last transfer direction (1 = read, 0 = write) */
    /* Explicit DSP54_COBBA_REG5/REG6 overrides pin their register. */
    uint8_t  pin_reg5, pin_reg6;
} Dsp54CobbaRegs;

uint16_t cobba_serial_read_value(const Dsp54CobbaRegs *state);
void cobba_serial_select(Dsp54CobbaRegs *state, uint16_t select,
                         uint16_t write_data);

/* Tuned-power carrier→measurement join, v2 + register hold (body in
 * dsp54_bridge_cobba.c). Called in/after synth_tune and at the
 * bridge-visible SCH-handoff lock edges with the tuned ARFCN. A dead-air
 * tune (tuned carrier unknown/below floor) presents floor/unknown instead
 * of a stale-strong hold; off-tune probes hold the last valid conversion
 * (par->meas_latched); the pa4 engine keeps sole 0x195D done-bit
 * authority (DONE for valid and dead-air dwells alike). */
struct Dsp54BridgeCtx;
void dsp54_bridge_cobba_select(struct Dsp54BridgeCtx *ctx, uint16_t select);
void cobba_meas_join_update(struct Dsp54BridgeCtx *ctx, uint16_t channel);

/* ---- pa4-strobed measurement-engine completion (device state) ----
 * Silicon: only the pa4-strobe sequence (setup words 0x31 -> 0x32, pa4
 * poke, dwell, redispatch via 0x36A9->0x35F7) completes a measurement:
 * the HW result pointer advances and the 0x195D done bits set, which the
 * AR3 result-buffer commit gate (uploaded op02 handler) requires. The
 * bridge pa4 latch alone never completes the engine, so the gate never
 * passes and the ROM posts op83 7F7F (nothing-heard).
 *
 * (Note on units: older notes write the setup words as "pa49/50" — that
 * is the disassembler's DECIMAL print of the same hex ports 0x31/0x32;
 * always verify a strobe claim against the raw PA words. Both the
 * resident-ROM paths and the 3210 uploaded split-handler poke drive hex
 * ports 0x31/0x32/0x04.)
 *
 * The engine arms on the bus-visible strobe signature 0x31 -> 0x32 ->
 * pa4 as CONSECUTIVE port writes within a small instruction gap (ROM
 * 0x36F6 and 0x3706 paths and 3210's direct split-handler poke all share
 * this shape; synth PLL programming ends in pa0C and recurrent RF pa4
 * churn never shows the 0x31/0x32 prefix, so neither arms it). Completion lands
 * after the ROM's own dwell — `repeat(#4); nop` at 0x3702 = 5 executed
 * instructions — evaluated against the live core instruction counter, and
 * only for a valid tuned carrier (same predicate as the meas join above).
 * Completion sets the 0x195D done bits (0x100 slot 0x21B8, 0x200 slot
 * 0x21BE) for a valid tuned carrier and for dead air alike (dead air
 * completes with DONE plus floor/unknown codes); the firmware's own AR3
 * equality selects the slot and its commit clears the consumed bit.
 *
 * *(0x13) is the LIVE AR3 register (C54x MMR), advanced by the ROM's own
 * execution (AR3 = base+B build, *AR3+ posts in the strobe path). The
 * bridge never writes it: a data[0x13] store is invisible to the core
 * (MMR reads return s->ar[3]) and an AR3-register write would corrupt
 * firmware pointer math — both are verdict overwrites, forbidden.
 * "Advance *(0x13)" is therefore satisfied by letting ROM 0x36F6 execute,
 * proven end-to-end by the commit gate passing (it requires both). */
#define COBBA_MEAS_ENGINE_DWELL_CLOCKS 5u   /* ROM 0x3702: repeat(#4h); nop */
#define COBBA_MEAS_ENGINE_SEQ_GAP 16u     /* max DSP clocks between strobe links */
#define COBBA_MEAS_ENGINE_DONE_BITS 0x0300u /* 0x195D bit8 (slot 0x21B8) + bit9 (slot 0x21BE) */

typedef struct {
    uint8_t  armed;            /* strobe seen, completion pending */
    uint8_t  stage;            /* strobe-prefix progress: 0 none, 1 seen 0x31,
                                   2 seen 0x31->0x32 */
    uint16_t seq_pa;           /* last tracked port-write address */
    uint32_t seq_clock;        /* low DSP clock bits at that write */
    uint32_t reserved_strobe;  /* formerly the v48 strobe retirement stamp */
    uint32_t deadline_clock;  /* low DSP clock bits at measurement completion */
} Dsp54MeasEngine;

/* Track one port write for the strobe signature; arms the engine on a
 * complete pa49 -> pa50 -> pa4 chain using elapsed DSP clocks. */
void cobba_meas_engine_on_write(struct Dsp54BridgeCtx *ctx, uint16_t pa,
                                uint32_t clock);
/* Complete a due engine (dwell elapsed) from the tuned carrier. Called on
 * every port read/write ahead of the access itself, so completion always
 * lands between the dwell and the firmware's next gate check. */
void cobba_meas_engine_drain(struct Dsp54BridgeCtx *ctx, uint32_t clock);

uint16_t c54x_codec_frame_rx_word(int have_pcm, int16_t pcm_input);
uint64_t c54x_cobba_arm_next(uint64_t rtc_now, uint64_t period);

/* Only a disabled, disarmed receiver has no sample edge. On either RRST
 * transition the ordinary tick must arm or clear the free-running grid. */
static inline uint64_t c54x_cobba_quiet_deadline(int enabled, uint64_t next)
{
    if (enabled)
        return next;
    return next ? 0 : UINT64_MAX;
}
uint8_t c54x_cobba_pdata(const void *ctx);
uint16_t c54x_cobba_audio_control(const void *ctx);

#endif
