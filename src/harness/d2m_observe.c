#include "harness/d2m_observe.h"
#include "hw/mad2/mad2.h"
#include "machine/machine.h"
#include "mad2/cobba.h"

#include <string.h>
#include <stdio.h>
#include <stdlib.h>

#define NATIVE_D2M_FIRST 0x80u
#define NATIVE_D2M_SLOTS 100u
#define NATIVE_D2M_LAST (NATIVE_D2M_FIRST + NATIVE_D2M_SLOTS - 1u)

/* NATIVE_D2M_LOG is a process-level diagnostic knob.  Cache it once so the
 * observer's per-poll/per-record hot paths do not repeatedly enter libc. */
static int native_d2m_log_enabled(void)
{
    static int enabled = -1;
    if (enabled < 0) enabled = getenv("NATIVE_D2M_LOG") ? 1 : 0;
    return enabled;
}

static int cursor_valid(uint16_t cursor)
{
    return cursor >= NATIVE_D2M_FIRST && cursor <= NATIVE_D2M_LAST;
}

static uint16_t next_cursor(uint16_t cursor)
{
    unsigned rel = ((unsigned)cursor - NATIVE_D2M_FIRST + 1u) % NATIVE_D2M_SLOTS;
    return (uint16_t)(NATIVE_D2M_FIRST + rel);
}

static unsigned distance(uint16_t from, uint16_t to)
{
    return ((unsigned)to + NATIVE_D2M_SLOTS - (unsigned)from) %
           NATIVE_D2M_SLOTS;
}

/* The MCU's MDIRCV HPI window is not necessarily backed by the ARM RAM shadow:
 * under C54x co-sim the DSP owns the single api_ram store and the MCU-visible
 * bytes arrive through the normal MAD2 bus read path.  Keep the direct shadow
 * fallback for HLE/unit-test machines that have no model/bus installed. */
/* Per-poll read context (P69 pattern on the observer path).  The full
 * DspHostServices view is rebuilt ONCE per poll instead of once per cursor
 * word: the ring walk reads every byte through this context, and only a
 * backend that can actually own the ring pays for the dispatch.  The HLE
 * engines (rom4/rom6) never claim the D2M ring cells in their read hooks
 * (mailbox/boot-status addresses only — verified both hooks), so for them
 * the MCU RAM shadow IS the authoritative view and the per-word backend
 * dispatch would be pure overhead (a missed read + a full services copy per
 * byte).  The C54x co-sim backend and test fixtures keep the dispatch. */
typedef struct D2mView {
    const Mad2 *m;
    const DspOps *dsp;
    int use_backend;
    int svc_valid;
    DspHostServices svc;
} D2mView;

static void d2m_view_init(D2mView *v, const Mad2 *m, const DspOps *dsp)
{
    /* Explicit field init — NEVER a whole-struct memset here: D2mView embeds
     * the 248-byte DspHostServices member, and zeroing it on every poll (one
     * per ARM step) is pure per-step fat on the HLE idle path, where the
     * services view is never built at all (use_backend == 0). */
    v->m = m;
    v->dsp = dsp;
    v->use_backend = 0;
    v->svc_valid = 0;
    if (!m || !m->model || !dsp || !dsp->read) return;
    /* machine_dsp_ctx identifies the machine-embedded HLE engines by address;
     * any other backend (C54x co-sim, unit-test fixtures) stays on the
     * backend dispatch path, exactly as before. */
    void *ctx = machine_dsp_ctx((Mad2 *)m, dsp);
    if (ctx == (void *)&m->rom6 || ctx == (void *)&m->rom4) return;
    v->use_backend = 1;
}

/* Fetch one MCU-visible HPI word.  Keep this as the unit of the backend read:
 * the C54x HPI window is word-addressed and invoking DspOps.read once per byte
 * needlessly doubles the bridge traffic for every cursor poll. */
static uint16_t visible_word_view(D2mView *v, uint32_t addr)
{
    const Mad2 *m = v->m;
    uint32_t mask = m->mem_mask;
    uint32_t base = (addr & mask) & ~1u;
    uint16_t ram_word = (uint16_t)(((uint16_t)m->mem[base & mask] << 8) |
                                   m->mem[(base + 1u) & mask]);
    if (!v->use_backend) return ram_word;
    if (!v->svc_valid) {
        /* Const Mad2* in, machine-rooted dispatch out: the cast recovers the
         * owning machine; the projection itself is read-only, so const-ness
         * is preserved.  The observer must remain side-effect free, so it
         * bypasses the generic bus wrapper (which writes cur_io_pc). */
        Mad2 *mu = (Mad2 *)m;
        v->svc = machine_dsp_services(machine_from_mad2(mu));
        v->svc_valid = 1;
    }
    uint32_t out;
    if (v->dsp->read(machine_dsp_ctx((Mad2 *)m, v->dsp), &v->svc, base, 2,
                     ram_word, &out))
        ram_word = (uint16_t)out;
    return ram_word;
}

static uint8_t visible_byte_view(D2mView *v, uint32_t addr)
{
    const Mad2 *m = v->m;
    uint32_t a = addr & m->mem_mask;
    uint16_t live_word = visible_word_view(v, a);
    return (uint8_t)((a & 1u) ? live_word : (live_word >> 8));
}

static uint16_t read16_view(D2mView *v, uint32_t addr)
{
    uint32_t a = addr & v->m->mem_mask;
    if (!(a & 1u)) return visible_word_view(v, a);
    return (uint16_t)(((uint16_t)visible_byte_view(v, addr) << 8) |
                      visible_byte_view(v, addr + 1u));
}

static uint8_t ring_byte_view(D2mView *v, uint16_t cursor, unsigned byte)
{
    const Mad2 *m = v->m;
    uint16_t p = cursor;
    unsigned word = byte / 2u;
    for (unsigned i = 0; i < word; ++i) p = next_cursor(p);
    uint32_t addr = (m->fw.mdircv_q & m->mem_mask) +
                    (uint32_t)(p - NATIVE_D2M_FIRST) * 2u;
    addr &= m->mem_mask;
    return visible_byte_view(v, addr + (byte & 1u));
}

static int head_passed(uint16_t from, uint16_t to, uint16_t target)
{
    unsigned moved, wanted;
    if (from == to) return 0;
    moved = distance(from, to);
    wanted = distance(from, target);
    return wanted != 0u && wanted <= moved;
}

static void poison(NativeD2mObserver *o, uint16_t cursor)
{
    o->poisoned = 1;
    o->rejected++;
    o->scan_cursor = cursor;
    o->head = o->tail = o->count = o->published = 0;
    if (native_d2m_log_enabled())
        fprintf(stderr, "[native-d2m] POISON cursor=%04X rejected=%llu\n",
                cursor, (unsigned long long)o->rejected);
}

void native_d2m_observer_reset(NativeD2mObserver *o)
{
    if (!o) return;
    memset(o, 0, sizeof *o);
    /* Default poll: every existing composition keeps today's behavior; the
     * shell opts out explicitly when no NATIVE_JOIN subscriber exists. */
    o->poll_enabled = 1;
}

static void snapshot_metadata(Mad2 *m, NativeD2mReport *r)
{
    GsmBtsRxAssignment a;
    Dct3Machine *mach = machine_from_mad2(m);
    /* A TCH-tagged burst was decoded on the target receiver while serving
     * still holds pre-promote SDCCH.  Snapshot the pending target's own
     * plane (serving-era linkage plus target channel/epoch); anything
     * else falls through to the serving snapshot below. */
    if (r->body[0] == 0xB0u) {
        const GsmBtsTrafficAssignmentState *ledger =
            &mach->cobba_rf.bts.traffic_assignment;
        const GsmBtsRxAssignment *t = &ledger->target;
        if (ledger->pub.pending && t->valid && t->locked &&
            t->config_frozen && t->channel_type == 1u &&
            t->subslot == 0u) {
            r->assignment_generation =
                ledger->pub.serving_assignment_generation;
            r->config_epoch = ledger->pub.cfg_epoch;
            r->native_config_epoch = t->native_config_epoch;
            r->assignment_valid = 1u;
            r->config_valid = ledger->pub.cfg_epoch != 0u;
            r->native_config_valid = t->native_config_epoch != 0u;
            r->arfcn = t->arfcn;
            r->bsic = t->bsic;
            r->channel_type = t->channel_type;
            r->tn = t->tn;
            r->subslot = t->subslot;
            r->tsc = t->tsc;
            r->arfcn_valid = t->arfcn != 0u && t->arfcn <= 1023u;
            r->bsic_valid = t->bsic < 64u;
            r->channel_type_valid = 1u;
            r->tn_valid = t->tn < 8u;
            r->subslot_valid = t->subslot < 8u;
            r->tsc_valid = t->tsc < 8u;
            return;
        }
    }
    memset(&a, 0, sizeof a);
    CobbaRfOwner cobba_owner = cobba_rf_owner_from_state(&(mach->cobba_rf));
    if (!cobba_rf_bts_rx_assignment_state(&cobba_owner, &a)) return;
    r->assignment_generation = a.generation;
    r->config_epoch = a.config_epoch;
    r->native_config_epoch = a.native_config_epoch;
    r->assignment_valid = a.valid && a.locked && a.config_frozen;
    r->config_valid = a.config_epoch != 0u;
    r->native_config_valid = a.native_config_epoch != 0u;
    r->arfcn = a.arfcn;
    r->bsic = a.bsic;
    r->channel_type = a.channel_type;
    r->tn = a.tn;
    r->subslot = a.subslot;
    r->tsc = a.tsc;
    r->arfcn_valid = a.arfcn != 0u && a.arfcn <= 1023u;
    r->bsic_valid = a.bsic < 64u;
    r->channel_type_valid =
        (a.channel_type == 1u && a.subslot == 0u) ||
        (a.channel_type >= 4u && a.channel_type <= 15u);
    r->tn_valid = a.tn < 8u;
    r->subslot_valid = a.subslot < 8u;
    r->tsc_valid = a.tsc < 8u;
    (void)m;
}

static int enqueue(NativeD2mObserver *o, const NativeD2mReport *r)
{
    NativeD2mPending *p;
    if (o->count >= NATIVE_D2M_PENDING_N) return 0;
    p = &o->queue[o->tail];
    memset(p, 0, sizeof *p);
    p->report = *r;
    o->tail = (uint8_t)((o->tail + 1u) % NATIVE_D2M_PENDING_N);
    o->count++;
    return 1;
}

static void publish_drained(NativeD2mObserver *o, uint16_t old_head,
                            uint16_t new_head)
{
    unsigned left = o->count;
    unsigned i = o->head;
    unsigned moved = distance(old_head, new_head);
    if (!moved) return;
    while (left--) {
        NativeD2mPending *p = &o->queue[i];
        if (!p->published && head_passed(old_head, new_head, p->end)) {
            p->published = 1;
            p->report.head_before = old_head;
            p->report.head_after = new_head;
            p->report.head_advanced = 1;
            o->published++;
            if (native_d2m_log_enabled())
                fprintf(stderr, "[native-d2m] PUBLISH seq=%llu head=%04X->%04X end=%04X\n",
                        (unsigned long long)p->report.sequence,
                        old_head, new_head, p->end);
        } else if (!p->published) {
            /* FIFO order means a later descriptor cannot be drained while an
             * earlier one remains pending.  Stop at the first not-yet-drained
             * descriptor; this also avoids treating a wrapped cursor as proof
             * of an overwrite. */
            break;
        }
        i = (uint8_t)((i + 1u) % NATIVE_D2M_PENDING_N);
    }
}

static void native_d2m_observer_poll_impl(NativeD2mObserver *o,
                                          struct Mad2 *m,
                                          const DspOps *dsp,
                                          const MdiCursorSnapshot *sample)
{
    uint16_t producer, consumer;
    if (!o || !m || !m->mem || !m->fw.mdircv_q || !m->fw.mdircv_head ||
        !m->fw.mdircv_tail) return;
    if (o->poisoned) return;
    D2mView view;
    int have_view = 0;
    if (sample && sample->valid) {
        /* Supplied snapshots (co-sim bridge, MDILOG) need no view at all. */
        producer = sample->rcv_tail;
        consumer = sample->rcv_head;
    } else {
        d2m_view_init(&view, m, dsp);
        have_view = 1;
        if (view.use_backend) {
            producer = read16_view(&view, m->fw.mdircv_tail & m->mem_mask);
            consumer = read16_view(&view, m->fw.mdircv_head & m->mem_mask);
        } else {
            /* HLE path: the D2M cursors are machine-RAM words (the HLE read
             * hooks never claim them), so load them straight from the shadow
             * instead of paying the helper call layers. */
            uint32_t mask = m->mem_mask;
            uint32_t tp = m->fw.mdircv_tail & mask;
            uint32_t hp = m->fw.mdircv_head & mask;
            producer = (uint16_t)(((uint16_t)m->mem[tp] << 8) |
                                  m->mem[(tp + 1u) & mask]);
            consumer = (uint16_t)(((uint16_t)m->mem[hp] << 8) |
                                  m->mem[(hp + 1u) & mask]);
        }
    }
    if (!cursor_valid(producer) || !cursor_valid(consumer)) {
        /* Firmware initializes the HPI cursors after the DSP handshake.
         * Before then these cells may contain either cleared RAM or ROM6
         * PROM data. No ring has been observed yet, so wait for the first
         * valid pair; invalid cursors after priming still poison below. */
        if (!o->initialized) return;
        poison(o, cursor_valid(producer) ? producer : NATIVE_D2M_FIRST);
        return;
    }
    if (!o->initialized) {
        o->initialized = 1;
        o->scan_cursor = producer;
        o->last_head = consumer;
        if (native_d2m_log_enabled())
            fprintf(stderr, "[native-d2m] PRIME head=%04X tail=%04X\n",
                    consumer, producer);
        return;
    }
    if (consumer != o->last_head) {
        unsigned moved = distance(o->last_head, consumer);
        if (!moved || moved >= NATIVE_D2M_SLOTS) {
            poison(o, producer);
            return;
        }
        publish_drained(o, o->last_head, consumer);
        o->last_head = consumer;
    }

    /* If the MCU passed an un-snapshotted record, the observer has no causal
     * proof that its bytes are still intact.  Drop the observation state and
     * stop until the next cold/warm reset rather than guessing. */
    if (o->scan_cursor != producer && o->count == 0 &&
        consumer != o->scan_cursor) {
        poison(o, producer);
        return;
    }

    /* The ring walk reads payload bytes through the view (backend-owned
     * bytes under co-sim; RAM shadow under HLE).  Build it lazily: a
     * supplied snapshot alone must not pay the view/ctx setup. */
    if (!have_view && o->scan_cursor != producer) {
        d2m_view_init(&view, m, dsp);
        have_view = 1;
    }

    while (o->scan_cursor != producer) {
        NativeD2mReport r;
        uint16_t start = o->scan_cursor;
        uint16_t pos = start;
        uint16_t end;
        uint16_t word;
        unsigned len, words;
        unsigned available = distance(pos, producer);
        if (!available) break;
        word = (uint16_t)(((uint16_t)ring_byte_view(&view, pos, 0u) << 8) |
                          ring_byte_view(&view, pos, 1u));
        len = (unsigned)(word >> 8);
        words = 1u + (len + 1u) / 2u;
        if (!len || len > NATIVE_D2M_MAX_BODY || words > available ||
            words > NATIVE_D2M_SLOTS - 1u) {
            poison(o, producer);
            return;
        }
        if (o->count >= NATIVE_D2M_PENDING_N) {
            poison(o, producer);
            return;
        }
        memset(&r, 0, sizeof r);
        r.sequence = ++o->next_sequence;
        r.producer_start = start;
        r.op = (uint8_t)word;
        r.len = (uint8_t)len;
        for (unsigned i = 0; i < len; ++i)
            r.body[i] = ring_byte_view(&view, pos, 2u + i);
        end = pos;
        for (unsigned i = 0; i < words; ++i) end = next_cursor(end);
        r.producer_end = end;
        r.fn = ((uint32_t)r.body[3] << 16) |
               ((uint32_t)r.body[4] << 8) | r.body[5];
        r.fn_valid = r.fn < 2715648u;
        snapshot_metadata(m, &r);
        if (!enqueue(o, &r)) {
            poison(o, producer);
            return;
        }
        o->queue[(o->tail + NATIVE_D2M_PENDING_N - 1u) %
                 NATIVE_D2M_PENDING_N].end = end;
        if (native_d2m_log_enabled()) {
            fprintf(stderr, "[native-d2m] SNAP seq=%llu op=%02X len=%u %04X->%04X head=%04X\n",
                    (unsigned long long)r.sequence, r.op, r.len,
                    start, end, consumer);
            fprintf(stderr, "[native-d2m] BODY seq=%llu",
                    (unsigned long long)r.sequence);
            for (unsigned i = 0; i < len; ++i)
                fprintf(stderr, " %02X", r.body[i]);
            fputc('\n', stderr);
        }
        o->scan_cursor = end;
    }
}

int native_d2m_observer_poll_enabled(const struct Dct3Machine *mach)
{
    return mach && mach->native_d2m.poll_enabled;
}

void native_d2m_observer_supply_snapshot(struct Dct3Machine *mach,
                                          const MdiCursorSnapshot *snapshot)
{
    NativeD2mObserver* o;
    if (!mach || !snapshot || !snapshot->valid) return;
    o = &mach->native_d2m;
    if (o->supplied_owner != mach) {
        o->supplied_owner = mach;
        o->supplied_valid = 0;
    }
    o->supplied_snapshot = *snapshot;
    o->supplied_valid = 1;
}

void native_d2m_observer_invalidate_snapshot(const struct Dct3Machine *mach)
{
    NativeD2mObserver* o;
    if (!mach) return;
    o = &((struct Dct3Machine*)mach)->native_d2m;
    if (o->supplied_owner == mach)
        o->supplied_valid = 0;
}

void native_d2m_observer_poll_snapshot(struct Dct3Machine *mach,
                                       const MdiCursorSnapshot *snapshot)
{
    MdiCursorSnapshot supplied;
    NativeD2mObserver* o;
    if (!mach) {
        native_d2m_observer_poll_impl(NULL, NULL, NULL, snapshot);
        return;
    }
    o = &mach->native_d2m;
    if (o->supplied_owner == mach && o->supplied_valid) {
        supplied = o->supplied_snapshot;
        o->supplied_valid = 0;
        native_d2m_observer_poll_impl(o, &mach->mad2, machine_active_dsp(mach), &supplied);
        return;
    }
    /* The optional scheduler sample belongs to the MCU RAM shadow. A
     * backend-owned ring may have no new supplied sample on this tick, but
     * its shadow still is not authoritative: read the backend in that case.
     * Otherwise an old shadow cursor can look like newly published data. */
    if (snapshot && snapshot->valid) {
        D2mView view;
        d2m_view_init(&view, &mach->mad2, machine_active_dsp(mach));
        if (view.use_backend) snapshot = NULL;
    }
    native_d2m_observer_poll_impl(o, &mach->mad2, machine_active_dsp(mach), snapshot);
}

void native_d2m_observer_poll(struct Dct3Machine *mach)
{
    native_d2m_observer_poll_snapshot(mach, NULL);
}

int native_d2m_observer_pop(struct Dct3Machine *mach, NativeD2mReport *out)
{
    NativeD2mObserver *o;
    NativeD2mPending *p;
    if (!mach || !out) return -1;
    o = &mach->native_d2m;
    if (!o->published || !o->count) return 0;
    p = &o->queue[o->head];
    *out = p->report;
    o->head = (uint8_t)((o->head + 1u) % NATIVE_D2M_PENDING_N);
    o->count--;
    o->published--;
    return 1;
}

unsigned native_d2m_observer_pending(const struct Dct3Machine *mach)
{
    return mach ? mach->native_d2m.count : 0u;
}
