// mdi_trace — ONE MDI ring tracer, shared by every DSP engine.
//
// Before this existed each engine logged the ring its own way: `[rom4 pkt] m2d type=..` under
// ROM4_PKT, `[rom6] SIML m2d {..}` under ROM6_LOG, `[siml]`/`[dspvis]` in the legacy mailbox
// body under DSPSIML_LOG/DSPVIS_LOG, and nothing at all for the C54x co-sim. Four formats, four
// knobs, and the one configuration that mattered most — the real DSP under co-sim — was the one
// with no trace. Worse, each logger sat at its own engine's *protocol* site, so it only ever saw
// traffic that engine itself produced.
//
// This traces the TRANSPORT instead: the two hardware rings and their four cursors. Both rings
// are MAD2 HPI shared RAM — identical silicon on every DCT3 — so whoever moves a cursor (HLE
// engine, real C54x, or the MCU) shows up the same way.
//
//   MDISND (m2d, MCU->DSP)   tail advances = MCU produced      head advances = DSP consumed
//   MDIRCV (d2m, DSP->MCU)   tail advances = DSP produced      head advances = MCU consumed
//
// Cursors are WORD indices into their ring; a record is {len,op} in word 0 followed by `len`
// payload bytes, and a record MAY straddle the ring wrap (measured on 3410 v5.46 — the MCU's
// drain reads halfword-by-halfword and wraps mid-record).
//
// The only per-engine difference is HOW to read a ring byte, which is why `peek` is a callback:
// the HLE engines' ring lives in MCU RAM (`m->mem`), while under co-sim it lives in the DSP's
// memory and is reached through the HPI window. Same decode, same format, either way.
//
// Env: MDILOG=1 records (produce side), MDILOG=2 also consume events and empty-window cursor
// moves. Default off -> zero behaviour change, which is why `make guard` is unaffected.
#ifndef MAD2_MDI_TRACE_H
#define MAD2_MDI_TRACE_H

#include <stdint.h>
#include <stddef.h>

struct Mad2;

// Reads ONE byte of ring memory at an MCU-space address. `ctx` is the caller's backend handle
// (unused for the plain m->mem reader; the co-sim passes its Dsp54*).
typedef uint8_t (*MdiPeekFn)(const struct Mad2* m, void* ctx, uint32_t mcu_addr);

/* One coherent read of the four hardware ring cursors.  The values are
 * absolute word indices (MDISND tail/head, then MDIRCV tail/head).  A bridge
 * may acquire this once at its host-tick boundary and let several observers
 * consume the same sample; this keeps diagnostic and production edge logic
 * from issuing duplicate HPI reads. */
typedef struct MdiCursorSnapshot {
    uint16_t snd_tail;
    uint16_t snd_head;
    uint16_t rcv_tail;
    uint16_t rcv_head;
    uint8_t valid;
} MdiCursorSnapshot;

/* Producer-side record policy.  Under co-sim the HPI view is canonical for
 * both producer directions because it carries the DSP-side execution clock;
 * the MCU-RAM observer masks only its mirrored M2D payload.  The mask applies
 * only to payload records; consumed cursor events retain each viewpoint's
 * provenance. */
typedef enum MdiTraceProducerMask {
    MDI_TRACE_PRODUCER_M2D = 1u << 0,
    MDI_TRACE_PRODUCER_D2M = 1u << 1,
    MDI_TRACE_PRODUCER_ALL = MDI_TRACE_PRODUCER_M2D | MDI_TRACE_PRODUCER_D2M,
} MdiTraceProducerMask;

// Per-observer cursor memory. One instance per viewpoint: the MCU-RAM view and the co-sim's
// HPI view are separate observers of (under co-sim) two different copies of the same rings.
typedef struct MdiTrace {
    uint16_t snd_tail, snd_head;     // MDISND: MCU produce / DSP consume
    uint16_t rcv_tail, rcv_head;     // MDIRCV: DSP produce / MCU consume
    uint8_t  primed;                 // first poll only latches, never reports a false burst
} MdiTrace;

// MDILOG level (0 = off). Parsed once; cheap enough to call per tick.
int mdi_trace_level(void);

// Run origin: backend ("hle"/"cosim"), model ("3310"), ROM ("05.79").
// Set once by the runner at startup; every [mdi] line carries all three so a
// line is never deniable by backend. Unset fields print "?".
void mdi_trace_set_origin(const char *backend, const char *model, const char *rom);
void mdi_trace_origin_fields(char *out, size_t n);

// Sample the four cursors and report whatever moved since the last call. `tag` names the
// viewpoint in the output ("mcu", "cosim") so two observers never look like one.
void mdi_trace_poll(const struct Mad2* m, MdiTrace* t, const char* tag,
                    MdiPeekFn peek, void* ctx);

/* Variant used by an observer with direction-specific producer ownership.
 * Masked records still advance the observer cursor; only formatter emission
 * is suppressed.  Consumed events remain visible for both viewpoints. */
void mdi_trace_poll_producer_mask(const struct Mad2* m, MdiTrace* t,
                                  const char* tag, MdiPeekFn peek, void* ctx,
                                  MdiTraceProducerMask producer_mask);

/* Acquire/consume a caller-owned coherent sample.  `mdi_trace_poll` remains
 * as the compatibility wrapper which samples internally. */
int mdi_trace_sample(const struct Mad2* m, MdiCursorSnapshot* out,
                     MdiPeekFn peek, void* ctx);
void mdi_trace_poll_snapshot(const struct Mad2* m, MdiTrace* t,
                             const char* tag, MdiPeekFn peek, void* ctx,
                             const MdiCursorSnapshot* sample);
void mdi_trace_poll_snapshot_producer_mask(
    const struct Mad2* m, MdiTrace* t, const char* tag, MdiPeekFn peek,
    void* ctx, const MdiCursorSnapshot* sample,
    MdiTraceProducerMask producer_mask);

// The plain reader: ring memory straight out of MCU RAM. Used by every HLE engine.
uint8_t mdi_trace_peek_mem(const struct Mad2* m, void* ctx, uint32_t mcu_addr);

#endif
