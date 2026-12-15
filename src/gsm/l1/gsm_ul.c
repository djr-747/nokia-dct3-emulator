// GSM xCCH/SDCCH uplink bit decoder — pure lane collector and LAPDm seam.

#include "gsm/l1/gsm_ul.h"
#include "gsm/l1/gsm_dl.h"

#include <limits.h>
#include <string.h>

#define GSM_FN_MODULUS 2715648u

static uint32_t gsm_ul_expected_burst_fn(uint32_t block_fn,
                                         unsigned lane)
{
    return (block_fn + lane) % GSM_FN_MODULUS;
}

static unsigned branch_cost(int8_t sample, unsigned expected)
{
    int value = sample;

    /* Positive soft values favour zero; negative values favour one. */
    if (expected == 0u)
        return value < 0 ? (unsigned)-value : 0u;
    return value > 0 ? (unsigned)value : 0u;
}

/* FIRE parity: 40-bit LFSR as a masked uint64 (bit i = old reg[i]);
 * verified bit-exact against the former 40-byte shift-register form. */
#define FIRE_POLY40 ((1ull << 26) | (1ull << 23) | (1ull << 17) | \
                     (1ull << 3) | 1ull)
static void fire_parity(const uint8_t data[184], uint8_t parity[40])
{
    uint64_t r = 0;
    for (unsigned k = 0; k < 184u; k++) {
        uint64_t feedback = ((r >> 39) & 1u) ^ (uint64_t)(data[k] & 1u);
        r = (r << 1) & 0xFFFFFFFFFFull;
        if (feedback) r ^= FIRE_POLY40;
    }
    for (unsigned k = 0; k < 40u; k++)
        parity[k] = (uint8_t)(((r >> (39u - k)) & 1u) ^ 1u);
}

static int meta_identity_equal(const GsmUlBlockMeta *a,
                               const GsmUlBlockMeta *b)
{
    return a->block_fn == b->block_fn &&
           a->cfg_epoch == b->cfg_epoch &&
           a->source_seq == b->source_seq && a->source == b->source;
}

static int meta_equal(const GsmUlBlockMeta *a, const GsmUlBlockMeta *b)
{
    return meta_identity_equal(a, b) &&
           a->arfcn == b->arfcn && a->bsic == b->bsic &&
           a->tn == b->tn && a->subslot == b->subslot && a->tsc == b->tsc;
}

static void lapdm_info_clear(GsmUlLapdmInfo *info)
{
    if (!info)
        return;
    info->kind = GSM_UL_LAPDM_UNKNOWN;
    info->sapi = 0;
    info->info_len = 0;
}

int gsm_ul_classify_l2(const uint8_t l2[GSM_UL_L2_BYTES],
                       GsmUlLapdmInfo *out)
{
    uint8_t address, control, length;
    unsigned info_len;

    if (!l2 || !out)
        return -1;
    lapdm_info_clear(out);

    address = l2[0];
    control = l2[1];
    length = l2[2];
    if (!(address & 1u) || !(length & 1u))
        return -1;
    info_len = length >> 2;
    if (info_len > 20u || 3u + info_len > GSM_UL_L2_BYTES)
        return -1;

    out->sapi = (uint8_t)((address >> 2) & 7u);
    out->info_len = (uint8_t)info_len;

    /* Broadcast RR blocks (for example SI3's 49 06 1B...) use the same
     * 23-byte transport size but do not carry a LAPDm SAP.  The uplink
     * decoder only classifies the RR SAPIs carried by dedicated channels. */
    if (out->sapi != 0u && out->sapi != 3u)
        return 0;

    if (address == 0x03u && control == 0x03u && length == 0x01u) {
        int fill = 1;
        for (unsigned i = 3u; i < GSM_UL_L2_BYTES; i++) {
            if (l2[i] != 0x2Bu) {
                fill = 0;
                break;
            }
        }
        if (fill)
            out->kind = GSM_UL_LAPDM_FILL;
    }
    if (out->kind == GSM_UL_LAPDM_UNKNOWN &&
        (control & 0xEFu) == 0x2Fu && !(length & 2u))
        out->kind = GSM_UL_LAPDM_SABM;
    else if (out->kind == GSM_UL_LAPDM_UNKNOWN &&
             (control & 0xEFu) == 0x43u && length == 0x01u)
        out->kind = GSM_UL_LAPDM_DISC;
    else if (out->kind == GSM_UL_LAPDM_UNKNOWN &&
             (control & 0xEFu) == 0x63u)
        out->kind = GSM_UL_LAPDM_UA;
    else if (out->kind == GSM_UL_LAPDM_UNKNOWN &&
             (control & 0xEFu) == 0x03u)
        out->kind = GSM_UL_LAPDM_UI;
    else if (out->kind == GSM_UL_LAPDM_UNKNOWN && !(control & 1u))
        out->kind = GSM_UL_LAPDM_I;
    else if (out->kind == GSM_UL_LAPDM_UNKNOWN &&
             (control & 0x0Fu) == 0x01u && length == 0x01u)
        out->kind = GSM_UL_LAPDM_RR;

    return 0;
}

int gsm_ul_lapdm_measurement_report(const uint8_t l2[GSM_UL_L2_BYTES])
{
    GsmUlLapdmInfo info;

    if (!l2 || gsm_ul_classify_l2(l2, &info) < 0 ||
        info.kind != GSM_UL_LAPDM_UI || info.sapi != 0u)
        return 0;
    return (l2[3] & 0x0Fu) == 0x06u && (l2[4] & 0x3Fu) == 0x15u;
}

int gsm_ul_decode_measurement_report(const uint8_t l2[GSM_UL_L2_BYTES],
                                     GsmUlMeasurementReport *out)
{
    if (!out || !l2 || !gsm_ul_lapdm_measurement_report(l2) ||
        (l2[2] >> 2) < 18u)
        return 0;

    const uint8_t *mr = l2 + 5u;
    out->ba_used = (uint8_t)((mr[0] >> 7) & 1u);
    out->dtx_used = (uint8_t)((mr[0] >> 6) & 1u);
    out->rxlev_full = mr[0] & 0x3Fu;
    out->valid = (uint8_t)!((mr[1] >> 6) & 1u);
    out->rxlev_sub = mr[1] & 0x3Fu;
    out->rxqual_full = (mr[2] >> 4) & 0x07u;
    out->rxqual_sub = (mr[2] >> 1) & 0x07u;
    return 1;
}

typedef enum ViterbiTie {
    VITERBI_FIRST_SURVIVOR,
    VITERBI_LAST_SURVIVOR,
} ViterbiTie;

static void viterbi_decode(const int8_t *coded, unsigned steps, uint8_t *uncoded,
                           unsigned *bit_errors, int *valid, ViterbiTie tie)
{
    enum { STATES = 16 };
    const unsigned inf = UINT_MAX / 4u;
    unsigned metric[STATES], next[STATES];
    uint8_t previous_state[GSM_TCH_F96_TRELLIS_BITS][STATES];
    /* A5: the 32 encoder transitions are fixed. Precompute next state
     * and output-pair index once per decode; per step, the four
     * possible received-pair costs are computed once and reused by
     * all branches. Iteration order is state, then input.
     * The survivor input bit is the destination state's low bit, so
     * no previous-bit matrix is stored. */
    uint8_t trans_next[STATES][2];
    uint8_t trans_pair[STATES][2];

    for (unsigned state = 0; state < STATES; state++) {
        for (unsigned input = 0; input < 2u; input++) {
            unsigned reg = (state << 1) | input;
            unsigned out0 = ((reg >> 4) ^ (reg >> 3) ^ reg) & 1u;
            unsigned out1 =
                ((reg >> 4) ^ (reg >> 3) ^ (reg >> 1) ^ reg) & 1u;
            trans_next[state][input] = (uint8_t)(reg & 0x0Fu);
            trans_pair[state][input] = (uint8_t)((out0 << 1) | out1);
        }
    }

    for (unsigned state = 0; state < STATES; state++)
        metric[state] = inf;
    metric[0] = 0;

    for (unsigned step = 0; step < steps; step++) {
        unsigned pair_cost[4];
        for (unsigned pair = 0; pair < 4u; pair++)
            pair_cost[pair] = branch_cost(coded[2u * step], pair >> 1) +
                              branch_cost(coded[2u * step + 1u], pair & 1u);
        for (unsigned state = 0; state < STATES; state++)
            next[state] = inf;

        for (unsigned state = 0; state < STATES; state++) {
            if (metric[state] == inf)
                continue;
            for (unsigned input = 0; input < 2u; input++) {
                unsigned next_state = trans_next[state][input];
                unsigned candidate = metric[state] +
                                     pair_cost[trans_pair[state][input]];

                if (candidate < next[next_state] ||
                    (candidate == next[next_state] && tie == VITERBI_LAST_SURVIVOR)) {
                    next[next_state] = candidate;
                    previous_state[step][next_state] = (uint8_t)state;
                }
            }
        }
        for (unsigned state = 0; state < STATES; state++)
            metric[state] = next[state];
    }

    if (metric[0] == inf) {
        memset(uncoded, 0, steps);
        if (bit_errors)
            *bit_errors = UINT_MAX;
        if (valid)
            *valid = 0;
        return;
    }

    unsigned state = 0; /* Four zero tail bits terminate in state zero. */
    for (unsigned step = steps; step-- > 0;) {
        uncoded[step] = (uint8_t)(state & 1u);   /* A5: input = low bit */
        state = previous_state[step][state];
    }

    if (bit_errors) {
        unsigned errors = 0;
        unsigned reg = 0;
        for (unsigned step = 0; step < steps; step++) {
            reg = ((reg << 1) | uncoded[step]) & 0x1Fu;
            unsigned out0 = ((reg >> 4) ^ (reg >> 3) ^ reg) & 1u;
            unsigned out1 =
                ((reg >> 4) ^ (reg >> 3) ^ (reg >> 1) ^ reg) & 1u;
            if ((coded[2u * step] < 0) != (int)out0)
                errors++;
            if ((coded[2u * step + 1u] < 0) != (int)out1)
                errors++;
        }
        *bit_errors = errors;
    }
    if (valid)
        *valid = 1;
}

static int decode_sch(const int8_t coded[GSM_SCH_CODED_BITS], uint32_t *fn, uint8_t *bsic,
                      uint8_t decoded[35], ViterbiTie tie)
{
    uint8_t uncoded[39];
    viterbi_decode(coded, 39u, uncoded, NULL, NULL, tie);
    const int valid = gsm_sch_decode_info(uncoded, fn, bsic);
    if (decoded && (valid || tie == VITERBI_LAST_SURVIVOR))
        memcpy(decoded, uncoded, 35u);
    return valid;
}

int gsm_sch_decode_soft(const int8_t coded[GSM_SCH_CODED_BITS], uint32_t *fn, uint8_t *bsic,
                        uint8_t decoded[35])
{
    return coded ? decode_sch(coded, fn, bsic, decoded, VITERBI_LAST_SURVIVOR) : 0;
}

int gsm_sch_decode_burst(const uint8_t burst[148], uint32_t *fn, uint8_t *bsic,
                         uint8_t decoded[35])
{
    if (!burst)
        return 0;
    int8_t coded[GSM_SCH_CODED_BITS];
    for (unsigned i = 0; i < 39u; ++i) {
        coded[i] = burst[3u + i] ? -127 : 127;
        coded[39u + i] = burst[106u + i] ? -127 : 127;
    }
    return decode_sch(coded, fn, bsic, decoded, VITERBI_FIRST_SURVIVOR);
}

void gsm_tch_f96_decode(
    const int8_t bursts[GSM_TCH_F96_BURSTS][GSM_TCH_F96_BURST_BITS],
    uint8_t bits[GSM_TCH_F96_INFO_BITS])
{
    int8_t coded[2u * GSM_TCH_F96_TRELLIS_BITS] = {0};
    uint8_t decoded[GSM_TCH_F96_TRELLIS_BITS];
    unsigned k = 0u;

    for (unsigned i = 0; i < sizeof coded; ++i) {
        if (gsm_tch_f96_punctured(i))
            continue;
        coded[i] = bursts[gsm_tch_f96_burst_index(k)][gsm_tch_f96_symbol_index(k)];
        ++k;
    }
    viterbi_decode(coded, GSM_TCH_F96_TRELLIS_BITS, decoded, NULL, NULL, VITERBI_FIRST_SURVIVOR);
    memcpy(bits, decoded, GSM_TCH_F96_INFO_BITS);
}

int gsm_tch_f96_rx_soft_burst(GsmTchF96Rx *rx, uint64_t air_frame,
                        const int8_t soft[GSM_TCH_F96_BURST_BITS],
                        unsigned steal_mask, uint8_t frame[GSM_TCH_F96_INFO_BITS])
{
    const uint64_t ordinal = gsm_tch_f96_traffic_ordinal(air_frame);
    if (ordinal <= rx->newest)
        return 0;
    rx->newest = ordinal;

    unsigned slot = (unsigned)(ordinal % GSM_TCH_F96_BURSTS);
    rx->stamp[slot] = ordinal;
    for (unsigned bit = 0; bit < GSM_TCH_F96_BURST_BITS; ++bit) {
        unsigned stolen = steal_mask & (2u >> (bit & 1u));
        rx->soft[slot][bit] = stolen || !soft ? 0 : soft[bit];
    }

    /* A diagonal starts every four traffic bursts and ends 21 later. */
    if (ordinal < GSM_TCH_F96_BURSTS || ordinal % 4u != 2u)
        return 0;

    uint64_t first = ordinal - (GSM_TCH_F96_BURSTS - 1u);
    int8_t block[GSM_TCH_F96_BURSTS][GSM_TCH_F96_BURST_BITS] = {{0}};
    for (unsigned row = 0; row < GSM_TCH_F96_BURSTS; ++row) {
        uint64_t stamp = first + row;
        slot = (unsigned)(stamp % GSM_TCH_F96_BURSTS);
        if (rx->stamp[slot] == stamp)
            memcpy(block[row], rx->soft[slot], sizeof block[row]);
    }
    gsm_tch_f96_decode(block, frame);
    return 1;
}

int gsm_tch_f96_rx_burst(GsmTchF96Rx *rx, uint64_t air_frame,
                        const uint8_t bits[GSM_TCH_F96_BURST_BITS],
                        unsigned steal_mask, uint8_t frame[GSM_TCH_F96_INFO_BITS])
{
    int8_t soft[GSM_TCH_F96_BURST_BITS];
    for (unsigned bit = 0; bit < GSM_TCH_F96_BURST_BITS; ++bit)
        soft[bit] = bits[bit] ? -127 : 127;
    return gsm_tch_f96_rx_soft_burst(rx, air_frame, soft, steal_mask, frame);
}

/* Decode the common 456-bit block after a channel-specific interleaver has
 * been inverted.  Keeping FIRE/tail/LAPDm handling here makes the four-burst
 * xCCH and eight-burst FACCH entry points share exactly the same acceptance
 * semantics. */
static int decode_coded_block(const int8_t coded[GSM_UL_CODED_BITS],
                              uint8_t l2[GSM_UL_L2_BYTES],
                              unsigned *bit_errors, unsigned *tail_errors,
                              unsigned *fire_errors, GsmUlLapdmInfo *lapdm)
{
    uint8_t uncoded[GSM_UL_UNCODED_BITS];
    uint8_t parity[40];
    unsigned local_tail_errors = 0, local_fire_errors = 0;
    unsigned local_bit_errors = 0;
    int valid = 0;

    viterbi_decode(coded, GSM_UL_UNCODED_BITS, uncoded, &local_bit_errors, &valid,
                   VITERBI_FIRST_SURVIVOR);
    if (bit_errors)
        *bit_errors = local_bit_errors;
    if (!valid) {
        if (l2)
            memset(l2, 0, GSM_UL_L2_BYTES);
        if (tail_errors)
            *tail_errors = 0;
        if (fire_errors)
            *fire_errors = 0;
        if (lapdm)
            lapdm_info_clear(lapdm);
        return GSM_UL_DECODE_BAD_VITERBI;
    }

    for (unsigned i = 0; i < 4u; i++)
        local_tail_errors += uncoded[224u + i] != 0u;

    fire_parity(uncoded, parity);
    for (unsigned i = 0; i < 40u; i++)
        local_fire_errors += parity[i] != uncoded[184u + i];

    if (l2) {
        for (unsigned byte = 0; byte < GSM_UL_L2_BYTES; byte++) {
            uint8_t value = 0;
            for (unsigned bit = 0; bit < 8u; bit++)
                value |= (uint8_t)((uncoded[byte * 8u + bit] & 1u) << bit);
            l2[byte] = value;
        }
        if (lapdm)
            (void)gsm_ul_classify_l2(l2, lapdm);
    }
    if (tail_errors)
        *tail_errors = local_tail_errors;
    if (fire_errors)
        *fire_errors = local_fire_errors;
    if (local_tail_errors)
        return GSM_UL_DECODE_BAD_TAIL;
    if (local_fire_errors)
        return GSM_UL_DECODE_BAD_FIRE;
    return GSM_UL_DECODE_OK;
}

int gsm_ul_decode_lanes(const int8_t soft[GSM_UL_LANES][GSM_UL_LANE_BITS],
                        GsmUlBlock *out)
{
    int8_t coded[GSM_UL_CODED_BITS];
    int result;

    if (!soft || !out)
        return GSM_UL_DECODE_BAD_ARGUMENT;
    memset(out, 0, sizeof *out);
    out->lane_mask = (uint8_t)((1u << GSM_UL_LANES) - 1u);

    /* Exact inverse of gsm_bcch_encode_stages(). */
    for (unsigned k = 0; k < GSM_UL_CODED_BITS; k++) {
        unsigned lane = k & 3u;
        unsigned index = 2u * ((49u * k) % 57u) + ((k % 8u) / 4u);
        coded[k] = soft[lane][index];
    }

    result = decode_coded_block(coded, out->l2, &out->bit_errors,
                                &out->tail_errors, &out->fire_errors,
                                &out->lapdm);
    out->decode_result = (enum gsm_ul_decode_result)result;
    return result;
}

int gsm_ul_decode_facch(
    const int8_t soft[GSM_UL_FACCH_BURSTS][GSM_UL_LANE_BITS],
    GsmUlFacchBlock *out)
{
    int8_t coded[GSM_UL_CODED_BITS];
    int result;

    if (!soft || !out)
        return GSM_UL_DECODE_BAD_ARGUMENT;
    memset(out, 0, sizeof *out);
    out->burst_mask = (uint8_t)((1u << GSM_UL_FACCH_BURSTS) - 1u);
    /* The diagonal maps bursts 0..3 to even-numbered symbols and 4..7 to
     * odd-numbered symbols.  Preserve both halves explicitly for callers
     * which will combine a decoded FACCH with the untouched TCH symbols. */
    out->facch_half_mask = 0x03u;

    for (unsigned k = 0; k < GSM_UL_CODED_BITS; k++) {
        unsigned burst = k % GSM_UL_FACCH_BURSTS;
        unsigned index = 2u * ((49u * k) % 57u) + (burst / 4u);
        coded[k] = soft[burst][index];
    }
    result = decode_coded_block(coded, out->l2, &out->bit_errors,
                                &out->tail_errors, &out->fire_errors,
                                &out->lapdm);
    out->decode_result = (enum gsm_ul_decode_result)result;
    return result;
}

int gsm_ul_decode_facch_bits(
    const uint8_t bits[GSM_UL_FACCH_BURSTS][GSM_UL_LANE_BITS],
    GsmUlFacchBlock *out)
{
    int8_t soft[GSM_UL_FACCH_BURSTS][GSM_UL_LANE_BITS];

    if (!bits)
        return GSM_UL_DECODE_BAD_ARGUMENT;
    for (unsigned burst = 0; burst < GSM_UL_FACCH_BURSTS; burst++)
        for (unsigned i = 0; i < GSM_UL_LANE_BITS; i++)
            soft[burst][i] = (bits[burst][i] & 1u) ? -127 : 127;
    return gsm_ul_decode_facch(soft, out);
}

static GsmUlPendingBlock *find_pending(GsmUlCollector *collector,
                                       const GsmUlBlockMeta *meta,
                                       unsigned *mismatch)
{
    for (unsigned i = 0; i < GSM_UL_PENDING_BLOCKS; i++) {
        GsmUlPendingBlock *slot = &collector->pending[i];
        if (!slot->valid || !meta_identity_equal(&slot->meta, meta))
            continue;
        if (!meta_equal(&slot->meta, meta)) {
            if (mismatch)
                *mismatch = 1;
            return slot;
        }
        return slot;
    }
    return NULL;
}

static const GsmUlRecentBlock *find_recent(const GsmUlCollector *collector,
                                           const GsmUlLaneMeta *lane_meta,
                                           unsigned *mismatch)
{
    for (unsigned i = 0; i < GSM_UL_RECENT_BLOCKS; i++) {
        const GsmUlRecentBlock *recent = &collector->recent[i];
        if (!recent->valid ||
            !meta_identity_equal(&recent->meta, &lane_meta->block))
            continue;
        if (!meta_equal(&recent->meta, &lane_meta->block) ||
            recent->burst_fn[lane_meta->lane] != lane_meta->burst_fn) {
            if (mismatch)
                *mismatch = 1;
            return recent;
        }
        return recent;
    }
    return NULL;
}

static GsmUlPendingBlock *new_pending(GsmUlCollector *collector,
                                      const GsmUlBlockMeta *meta)
{
    GsmUlPendingBlock *victim = NULL;

    for (unsigned i = 0; i < GSM_UL_PENDING_BLOCKS; i++) {
        GsmUlPendingBlock *slot = &collector->pending[i];
        if (slot->valid)
            continue;
        memset(slot, 0, sizeof *slot);
        slot->valid = 1;
        slot->meta = *meta;
        return slot;
    }
    /* No free slot.  A healthy block completes within four consecutive
     * bursts, so the oldest incomplete partial is always stale (a lane that
     * will never arrive, e.g. TCH-SACCH heard on the pre-AC SDCCH listener).
     * Reclaim it rather than wedging the pool FULL; a decoded-but-unpublished
     * slot is live backpressure and is never a victim. */
    for (unsigned i = 0; i < GSM_UL_PENDING_BLOCKS; i++) {
        GsmUlPendingBlock *slot = &collector->pending[i];
        if (!slot->valid || slot->decoded)
            continue;
        if (!victim || slot->meta.source_seq < victim->meta.source_seq)
            victim = slot;
    }
    if (!victim)
        return NULL;
    memset(victim, 0, sizeof *victim);
    victim->valid = 1;
    victim->meta = *meta;
    return victim;
}

static void recent_add(GsmUlCollector *collector, const GsmUlBlock *block)
{
    GsmUlRecentBlock *recent =
        &collector->recent[collector->recent_next % GSM_UL_RECENT_BLOCKS];
    recent->valid = 1;
    recent->meta = block->meta;
    memcpy(recent->burst_fn, block->burst_fn, sizeof recent->burst_fn);
    collector->recent_next =
        (collector->recent_next + 1u) % GSM_UL_RECENT_BLOCKS;
}

static int completed_push(GsmUlCollector *collector, const GsmUlBlock *block)
{
    if (collector->completed_count >= GSM_UL_COMPLETED_BLOCKS)
        return 0;
    collector->completed[collector->completed_tail] = *block;
    collector->completed_tail =
        (collector->completed_tail + 1u) % GSM_UL_COMPLETED_BLOCKS;
    collector->completed_count++;
    return 1;
}

static int completed_publish(GsmUlCollector *collector,
                             const GsmUlBlock *block)
{
    if (!completed_push(collector, block))
        return 0;
    collector->last_completed = *block;
    collector->last_completed_valid = 1u;
    return 1;
}

void gsm_ul_collector_init(GsmUlCollector *collector)
{
    if (collector)
        memset(collector, 0, sizeof *collector);
}

void gsm_ul_collector_reset(GsmUlCollector *collector)
{
    gsm_ul_collector_init(collector);
}

int gsm_ul_submit_soft(GsmUlCollector *collector, const GsmUlLaneMeta *meta,
                       const int8_t soft[GSM_UL_LANE_BITS])
{
    GsmUlPendingBlock *slot;
    GsmUlBlock block;
    unsigned mismatch = 0;
    unsigned lane;
    int result;

    if (!collector || !meta || !soft || meta->lane >= GSM_UL_LANES)
        return GSM_UL_SUBMIT_BAD_ARGUMENT;
    /* A four-burst xCCH block is consecutive in the immutable GSM frame
     * domain.  Reject a lane which is merely labelled 0..3 but belongs to a
     * different burst; otherwise an out-of-order physical queue could form a
     * plausible-looking decoded block. */
    if (meta->block.block_fn >= GSM_FN_MODULUS ||
        meta->burst_fn != gsm_ul_expected_burst_fn(meta->block.block_fn,
                                                   meta->lane))
        return GSM_UL_SUBMIT_METADATA_MISMATCH;

    if (find_recent(collector, meta, &mismatch))
        return mismatch ? GSM_UL_SUBMIT_METADATA_MISMATCH
                         : GSM_UL_SUBMIT_DUPLICATE;
    if (mismatch)
        return GSM_UL_SUBMIT_METADATA_MISMATCH;

    slot = find_pending(collector, &meta->block, &mismatch);
    if (mismatch)
        return GSM_UL_SUBMIT_METADATA_MISMATCH;
    if (!slot) {
        slot = new_pending(collector, &meta->block);
        if (!slot)
            return GSM_UL_SUBMIT_FULL;
    }

    lane = meta->lane;
    if (slot->decoded) {
        /* A decoded block can remain staged when the completion FIFO was
         * full.  Retrying the same lane is the idempotent way to finish the
         * handoff after the consumer drains one entry. */
        if (!(slot->lane_mask & (uint8_t)(1u << lane)) ||
            slot->burst_fn[lane] != meta->burst_fn ||
            memcmp(slot->soft[lane], soft, GSM_UL_LANE_BITS) != 0)
            return GSM_UL_SUBMIT_CONFLICT;
        if (!completed_publish(collector, &slot->decoded_block))
            return GSM_UL_SUBMIT_QUEUE_FULL;
        recent_add(collector, &slot->decoded_block);
        slot->valid = 0;
        return GSM_UL_SUBMIT_COMPLETE;
    }
    if (slot->lane_mask & (uint8_t)(1u << lane)) {
        if (slot->burst_fn[lane] == meta->burst_fn &&
            !memcmp(slot->soft[lane], soft, GSM_UL_LANE_BITS))
            return GSM_UL_SUBMIT_DUPLICATE;
        return GSM_UL_SUBMIT_CONFLICT;
    }

    slot->burst_fn[lane] = meta->burst_fn;
    memcpy(slot->soft[lane], soft, GSM_UL_LANE_BITS);
    slot->lane_mask |= (uint8_t)(1u << lane);
    if (slot->lane_mask != (uint8_t)((1u << GSM_UL_LANES) - 1u))
        return GSM_UL_SUBMIT_ACCEPTED;

    for (unsigned i = 0; i < GSM_UL_LANES; ++i) {
        if (slot->burst_fn[i] !=
            gsm_ul_expected_burst_fn(slot->meta.block_fn, i)) {
            slot->valid = 0;
            return GSM_UL_SUBMIT_METADATA_MISMATCH;
        }
    }

    memset(&block, 0, sizeof block);
    block.meta = slot->meta;
    block.lane_mask = slot->lane_mask;
    memcpy(block.burst_fn, slot->burst_fn, sizeof block.burst_fn);
    result = gsm_ul_decode_lanes((const int8_t (*)[GSM_UL_LANE_BITS])slot->soft,
                                 &block);
    /* The standalone decoder initializes its output, so restore the
     * collector-owned immutable identity after decoding. */
    block.meta = slot->meta;
    block.lane_mask = slot->lane_mask;
    memcpy(block.burst_fn, slot->burst_fn, sizeof block.burst_fn);
    if (result != GSM_UL_DECODE_OK) {
        slot->valid = 0;
        return GSM_UL_SUBMIT_DECODE_REJECT;
    }
    slot->decoded_block = block;
    slot->decoded = 1;
    if (!completed_publish(collector, &slot->decoded_block))
        return GSM_UL_SUBMIT_QUEUE_FULL;
    recent_add(collector, &slot->decoded_block);
    slot->valid = 0;
    return GSM_UL_SUBMIT_COMPLETE;
}

int gsm_ul_submit_bits(GsmUlCollector *collector, const GsmUlLaneMeta *meta,
                       const uint8_t bits[GSM_UL_LANE_BITS])
{
    int8_t soft[GSM_UL_LANE_BITS];

    if (!bits)
        return GSM_UL_SUBMIT_BAD_ARGUMENT;
    for (unsigned i = 0; i < GSM_UL_LANE_BITS; i++)
        soft[i] = (bits[i] & 1u) ? -127 : 127;
    return gsm_ul_submit_soft(collector, meta, soft);
}

int gsm_ul_take_block(GsmUlCollector *collector, GsmUlBlock *out)
{
    if (!collector || !out)
        return -1;
    if (!collector->completed_count)
        return 0;
    *out = collector->completed[collector->completed_head];
    collector->completed_head =
        (collector->completed_head + 1u) % GSM_UL_COMPLETED_BLOCKS;
    collector->completed_count--;
    return 1;
}

int gsm_ul_last_completed(const GsmUlCollector *collector, GsmUlBlock *out)
{
    if (!collector || !out)
        return -1;
    if (!collector->last_completed_valid)
        return 0;
    *out = collector->last_completed;
    return 1;
}
