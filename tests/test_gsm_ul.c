#include "gsm/l1/gsm_dl.h"
#include "gsm/l1/gsm_ul.h"
#include "fixtures/xcch_si3.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static void lanes_to_soft(const uint8_t bits[4][114], int8_t soft[4][114])
{
    for (unsigned lane = 0; lane < 4u; lane++)
        for (unsigned i = 0; i < 114u; i++)
            soft[lane][i] = bits[lane][i] ? -127 : 127;
}

static GsmUlLaneMeta lane_meta(unsigned lane, uint64_t source_seq,
                               uint32_t epoch)
{
    GsmUlLaneMeta meta;
    memset(&meta, 0, sizeof meta);
    meta.block.block_fn = 0x1DF8u;
    meta.block.cfg_epoch = epoch;
    meta.block.source_seq = source_seq;
    meta.block.arfcn = 1u;
    meta.block.bsic = 5u;
    meta.block.tn = 1u;
    meta.block.subslot = 0u;
    meta.block.tsc = 5u;
    meta.burst_fn = meta.block.block_fn + lane;
    meta.lane = (uint8_t)lane;
    return meta;
}

static void encode_soft(const uint8_t l2[23], int8_t soft[4][114])
{
    uint8_t lanes[4][114];

    gsm_bcch_encode(l2, lanes);
    lanes_to_soft(lanes, soft);
}

static void submit_all(GsmUlCollector *collector, const int8_t soft[4][114],
                       const unsigned order[4], uint64_t source_seq,
                       uint32_t epoch)
{
    for (unsigned i = 0; i < 4u; i++) {
        unsigned lane = order[i];
        GsmUlLaneMeta meta = lane_meta(lane, source_seq, epoch);
        int result = gsm_ul_submit_soft(collector, &meta, soft[lane]);
        assert(result == (i == 3u ? GSM_UL_SUBMIT_COMPLETE
                                  : GSM_UL_SUBMIT_ACCEPTED));
    }
}

static void assert_sabm(const GsmUlBlock *block, const uint8_t expected[23])
{
    static const uint8_t sabm[23] = {
        0x01, 0x3F, 0x49, 0x05, 0x08, 0x00, 0x00, 0xF0,
        0x00, 0xFF, 0xFE, 0x23, 0x08, 0x29, 0x80, 0x10,
        0x00, 0x00, 0x00, 0x00, 0x10, 0x2B, 0x2B,
    };

    assert(block->decode_result == GSM_UL_DECODE_OK);
    assert(block->lane_mask == 0x0Fu);
    assert(block->tail_errors == 0u);
    assert(block->fire_errors == 0u);
    assert(block->lapdm.kind == GSM_UL_LAPDM_SABM);
    assert(block->lapdm.sapi == 0u);
    assert(block->lapdm.info_len == 18u);
    assert(!memcmp(block->l2, expected ? expected : sabm, 23u));
}

static void test_sabm_roundtrip(void)
{
    static const uint8_t sabm[23] = {
        0x01, 0x3F, 0x49, 0x05, 0x08, 0x00, 0x00, 0xF0,
        0x00, 0xFF, 0xFE, 0x23, 0x08, 0x29, 0x80, 0x10,
        0x00, 0x00, 0x00, 0x00, 0x10, 0x2B, 0x2B,
    };
    int8_t soft[4][114];
    GsmUlCollector collector;
    GsmUlBlock block;
    const unsigned order[4] = { 3u, 1u, 0u, 2u };

    encode_soft(sabm, soft);
    gsm_ul_collector_init(&collector);
    submit_all(&collector, soft, order, 11u, 7u);
    /* The observational completion seam exposes the same exact block without
     * consuming the delivery FIFO; RF tracing uses this to print L2 bytes. */
    assert(gsm_ul_last_completed(&collector, &block) == 1);
    assert_sabm(&block, sabm);
    assert(gsm_ul_take_block(&collector, &block) == 1);
    assert_sabm(&block, sabm);
    assert(block.meta.block_fn == 0x1DF8u);
    assert(block.meta.source_seq == 11u);
    assert(block.meta.cfg_epoch == 7u);
    assert(block.meta.tn == 1u && block.meta.subslot == 0u &&
           block.meta.tsc == 5u && block.meta.arfcn == 1u);
    for (unsigned lane = 0; lane < 4u; lane++)
        assert(block.burst_fn[lane] == 0x1DF8u + lane);
    assert(gsm_ul_take_block(&collector, &block) == 0);
}

static void test_si3_roundtrip(void)
{
    int8_t soft[4][114];
    GsmUlCollector collector;
    GsmUlBlock block;
    const unsigned order[4] = { 0u, 1u, 2u, 3u };

    encode_soft(xcch_si3_l2, soft);
    gsm_ul_collector_init(&collector);
    submit_all(&collector, soft, order, 12u, 8u);
    assert(gsm_ul_take_block(&collector, &block) == 1);
    assert(block.decode_result == GSM_UL_DECODE_OK);
    assert(block.lapdm.kind == GSM_UL_LAPDM_UNKNOWN);
    assert(!memcmp(block.l2, xcch_si3_l2, sizeof xcch_si3_l2));
}

static void test_measurement_report_classifier(void)
{
    /* Live NSE-1 TCH/F SACCH uses an unnumbered-information LAPDm frame.
     * The two-octet SACCH L1 header is removed by the caller before this
     * pure LAPDm classifier boundary. */
    uint8_t report[23] = { 0x01, 0x03, 0x49, 0x06, 0x15 };
    uint8_t other[23] = { 0x01, 0x03, 0x49, 0x06, 0x16 };
    GsmUlMeasurementReport measurement;
    GsmUlLapdmInfo info;

    memset(report + 5u, 0x2B, sizeof report - 5u);
    memset(other + 5u, 0x2B, sizeof other - 5u);
    report[5] = 0xC5u; /* BA-used, DTX-used, RXLEV-FULL=5 */
    report[6] = 0x05u; /* valid, RXLEV-SUB=5 */
    report[7] = 0x12u; /* RXQUAL-FULL=1, RXQUAL-SUB=1 */
    assert(gsm_ul_classify_l2(report, &info) == 0);
    assert(info.kind == GSM_UL_LAPDM_UI && info.sapi == 0u &&
           info.info_len == 18u);
    assert(gsm_ul_lapdm_measurement_report(report) == 1);
    assert(gsm_ul_lapdm_measurement_report(other) == 0);
    assert(gsm_ul_decode_measurement_report(report, &measurement) == 1);
    assert(measurement.rxlev_full == 5u && measurement.rxlev_sub == 5u);
    assert(measurement.rxqual_full == 1u && measurement.rxqual_sub == 1u);
    assert(measurement.valid == 1u && measurement.ba_used == 1u &&
           measurement.dtx_used == 1u);
}

static void test_duplicate_conflict_missing_and_reset(void)
{
    static const uint8_t sabm[23] = {
        0x01, 0x3F, 0x49, 0x05, 0x08, 0x00, 0x00, 0xF0,
        0x00, 0xFF, 0xFE, 0x23, 0x08, 0x29, 0x80, 0x10,
        0x00, 0x00, 0x00, 0x00, 0x10, 0x2B, 0x2B,
    };
    int8_t soft[4][114], altered[114];
    GsmUlCollector collector;
    GsmUlLaneMeta meta;
    GsmUlBlock block;

    encode_soft(sabm, soft);
    gsm_ul_collector_init(&collector);
    meta = lane_meta(0u, 21u, 9u);
    assert(gsm_ul_submit_soft(&collector, &meta, soft[0]) ==
           GSM_UL_SUBMIT_ACCEPTED);
    assert(gsm_ul_submit_soft(&collector, &meta, soft[0]) ==
           GSM_UL_SUBMIT_DUPLICATE);
    memcpy(altered, soft[0], sizeof altered);
    altered[0] = (int8_t)-altered[0];
    assert(gsm_ul_submit_soft(&collector, &meta, altered) ==
           GSM_UL_SUBMIT_CONFLICT);

    /* A lane with the same identity but different frozen channel metadata
     * must never be joined to the existing block. */
    meta = lane_meta(1u, 21u, 9u);
    meta.block.tsc = 4u;
    assert(gsm_ul_submit_soft(&collector, &meta, soft[1]) ==
           GSM_UL_SUBMIT_METADATA_MISMATCH);
    assert(gsm_ul_take_block(&collector, &block) == 0);

    gsm_ul_collector_reset(&collector);
    assert(gsm_ul_submit_soft(&collector, &meta, soft[1]) ==
           GSM_UL_SUBMIT_ACCEPTED);
    /* Reset means no pre-reset lane can complete the new transaction. */
    gsm_ul_collector_reset(&collector);
    for (unsigned lane = 0; lane < 4u; lane++) {
        GsmUlLaneMeta current = lane_meta(lane, 22u, 10u);
        int result = gsm_ul_submit_soft(&collector, &current, soft[lane]);
        assert(result == (lane == 3u ? GSM_UL_SUBMIT_COMPLETE
                                     : GSM_UL_SUBMIT_ACCEPTED));
    }
    assert(gsm_ul_take_block(&collector, &block) == 1);
}

static void test_stale_partial_eviction_recovers_pool(void)
{
    /* Live 6150 MT provenance: TCH-SACCH bursts arrive one lane per P39
     * generation while the serving receiver is still SDCCH.  Each opens a
     * partial that can never complete (26-FN lane spread), so without
     * eviction the 4-slot pool wedges FULL and all later UL dies. */
    static const uint8_t sabm[23] = {
        0x01, 0x3F, 0x49, 0x05, 0x08, 0x00, 0x00, 0xF0,
        0x00, 0xFF, 0xFE, 0x23, 0x08, 0x29, 0x80, 0x10,
        0x00, 0x00, 0x00, 0x00, 0x10, 0x2B, 0x2B,
    };
    int8_t soft[4][114];
    GsmUlCollector collector;
    GsmUlBlock block;
    const unsigned order[4] = { 0u, 1u, 2u, 3u };

    encode_soft(sabm, soft);
    gsm_ul_collector_init(&collector);
    for (unsigned seq = 0u; seq < GSM_UL_PENDING_BLOCKS; seq++) {
        GsmUlLaneMeta meta = lane_meta(0u, 300u + seq, 30u);
        assert(gsm_ul_submit_soft(&collector, &meta, soft[0]) ==
               GSM_UL_SUBMIT_ACCEPTED);
    }
    /* A fifth concurrent partial evicts the oldest stale slot instead of
     * wedging the pool. */
    {
        GsmUlLaneMeta meta = lane_meta(0u, 304u, 30u);
        assert(gsm_ul_submit_soft(&collector, &meta, soft[0]) ==
               GSM_UL_SUBMIT_ACCEPTED);
    }
    /* A fresh complete block still decodes after eviction churn. */
    submit_all(&collector, soft, order, 310u, 30u);
    assert(gsm_ul_take_block(&collector, &block) == 1);
    assert_sabm(&block, sabm);
}

static void test_queue_backpressure_and_burst_identity(void)
{
    static const uint8_t sabm[23] = {
        0x01, 0x3F, 0x49, 0x05, 0x08, 0x00, 0x00, 0xF0,
        0x00, 0xFF, 0xFE, 0x23, 0x08, 0x29, 0x80, 0x10,
        0x00, 0x00, 0x00, 0x00, 0x10, 0x2B, 0x2B,
    };
    int8_t soft[4][114];
    GsmUlCollector collector;
    GsmUlBlock block;
    const unsigned order[4] = { 0u, 1u, 2u, 3u };

    encode_soft(sabm, soft);
    gsm_ul_collector_init(&collector);
    for (unsigned seq = 0; seq < GSM_UL_COMPLETED_BLOCKS; seq++)
        submit_all(&collector, soft, order, 100u + seq, 20u);

    /* The ninth block is decoded but remains staged while the completion
     * FIFO is full.  A changed burst identity must be a conflict rather than
     * a second completion attempt. */
    for (unsigned i = 0; i < 3u; i++) {
        GsmUlLaneMeta meta = lane_meta(i, 200u, 21u);
        assert(gsm_ul_submit_soft(&collector, &meta, soft[i]) ==
               GSM_UL_SUBMIT_ACCEPTED);
    }
    GsmUlLaneMeta last = lane_meta(3u, 200u, 21u);
    assert(gsm_ul_submit_soft(&collector, &last, soft[3]) ==
           GSM_UL_SUBMIT_QUEUE_FULL);
    last.burst_fn++;
    assert(gsm_ul_submit_soft(&collector, &last, soft[3]) ==
           GSM_UL_SUBMIT_METADATA_MISMATCH);

    assert(gsm_ul_take_block(&collector, &block) == 1);
    last.burst_fn--;
    assert(gsm_ul_submit_soft(&collector, &last, soft[3]) ==
           GSM_UL_SUBMIT_COMPLETE);
    for (unsigned i = 0; i < GSM_UL_COMPLETED_BLOCKS - 1u; i++)
        assert(gsm_ul_take_block(&collector, &block) == 1);
    assert(gsm_ul_take_block(&collector, &block) == 1);
    assert(block.meta.source_seq == 200u);
    assert(block.burst_fn[3] == 0x1DFBu);
}

static void test_corruption_and_lapdm_classification(void)
{
    static const uint8_t sabm[23] = {
        0x01, 0x3F, 0x49, 0x05, 0x08, 0x00, 0x00, 0xF0,
        0x00, 0xFF, 0xFE, 0x23, 0x08, 0x29, 0x80, 0x10,
        0x00, 0x00, 0x00, 0x00, 0x10, 0x2B, 0x2B,
    };
    static const uint8_t fill[23] = {
        0x03, 0x03, 0x01,
        0x2B,0x2B,0x2B,0x2B,0x2B,0x2B,0x2B,0x2B,0x2B,0x2B,
        0x2B,0x2B,0x2B,0x2B,0x2B,0x2B,0x2B,0x2B,0x2B,0x2B,
    };
    int8_t soft[4][114];
    GsmUlCollector collector;
    GsmUlBlock block;
    GsmUlLapdmInfo info;
    const unsigned order[4] = { 0u, 1u, 2u, 3u };

    encode_soft(sabm, soft);
    for (unsigned lane = 0; lane < 4u; lane++)
        for (unsigned i = 0; i < 114u; i += 2u)
            soft[lane][i] = (int8_t)-soft[lane][i];
    gsm_ul_collector_init(&collector);
    for (unsigned i = 0; i < 4u; i++) {
        GsmUlLaneMeta meta = lane_meta(order[i], 31u, 11u);
        int result = gsm_ul_submit_soft(&collector, &meta,
                                        soft[order[i]]);
        assert(result == (i == 3u ? GSM_UL_SUBMIT_DECODE_REJECT
                                   : GSM_UL_SUBMIT_ACCEPTED));
    }
    assert(gsm_ul_take_block(&collector, &block) == 0);

    assert(gsm_ul_classify_l2(fill, &info) == 0);
    assert(info.kind == GSM_UL_LAPDM_FILL && info.sapi == 0u &&
           info.info_len == 0u);
    assert(gsm_ul_classify_l2(sabm, &info) == 0);
    assert(info.kind == GSM_UL_LAPDM_SABM && info.info_len == 18u);
}

static void test_hard_bit_adapter(void)
{
    static const uint8_t sabm[23] = {
        0x01, 0x3F, 0x49, 0x05, 0x08, 0x00, 0x00, 0xF0,
        0x00, 0xFF, 0xFE, 0x23, 0x08, 0x29, 0x80, 0x10,
        0x00, 0x00, 0x00, 0x00, 0x10, 0x2B, 0x2B,
    };
    uint8_t lanes[4][114];
    GsmUlCollector collector;
    GsmUlBlock block;
    const unsigned order[4] = { 2u, 0u, 3u, 1u };

    gsm_bcch_encode(sabm, lanes);
    gsm_ul_collector_init(&collector);
    for (unsigned i = 0; i < 4u; i++) {
        unsigned lane = order[i];
        GsmUlLaneMeta meta = lane_meta(lane, 44u, 12u);
        int result = gsm_ul_submit_bits(&collector, &meta, lanes[lane]);
        assert(result == (i == 3u ? GSM_UL_SUBMIT_COMPLETE
                                  : GSM_UL_SUBMIT_ACCEPTED));
    }
    assert(gsm_ul_take_block(&collector, &block) == 1);
    assert_sabm(&block, sabm);
}

static void test_facch_live_c1_fixture(void)
{
    static const uint16_t fixture[GSM_UL_FACCH_BURSTS][8] = {
        { 0x4001, 0x5000, 0x1100, 0x0500, 0x0140, 0x0050, 0x0010, 0x0001 },
        { 0x5155, 0x5500, 0x0455, 0x5440, 0x0055, 0x5554, 0x4005, 0x0001 },
        { 0x0000, 0x0500, 0x0140, 0x0050, 0x0004, 0x4000, 0x5001, 0x0001 },
        { 0x5000, 0x0055, 0x5500, 0x0005, 0x1555, 0x0001, 0x1154, 0x0000 },
        { 0xA801, 0x008A, 0xAB80, 0x8000, 0x8AAA, 0x0000, 0x0AFA, 0x0001 },
        { 0xAA00, 0x0102, 0x2AA2, 0x8002, 0x2AAA, 0x8800, 0x18AE, 0x0000 },
        { 0xAB88, 0x0048, 0x8AB8, 0x0000, 0x2AEA, 0xA210, 0x00AA, 0x0001 },
        { 0x0048, 0x0AB8, 0x0000, 0x22EA, 0xA015, 0x022A, 0xAE01, 0x0002 },
    };
    static const uint8_t expected_l2[23] = {
        0x01, 0x3F, 0x01,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B, 0x2B,
        0x2B, 0x2B, 0x2B, 0x2B,
    };
    uint8_t bits[GSM_UL_FACCH_BURSTS][GSM_UL_LANE_BITS];
    uint8_t encoded[GSM_FACCH_BURSTS][GSM_FACCH_BURST_BITS];
    GsmUlFacchBlock block;

    for (unsigned burst = 0; burst < GSM_UL_FACCH_BURSTS; burst++)
        for (unsigned bit = 0; bit < GSM_UL_LANE_BITS; bit++)
            bits[burst][bit] = (uint8_t)(
                (fixture[burst][bit / 16u] >> (bit % 16u)) & 1u);

    assert(gsm_ul_decode_facch_bits(bits, &block) == GSM_UL_DECODE_OK);
    assert(block.decode_result == GSM_UL_DECODE_OK);
    assert(block.burst_mask == 0xFFu);
    assert(block.facch_half_mask == 0x03u);
    assert(block.bit_errors == 0u && block.tail_errors == 0u &&
           block.fire_errors == 0u);
    assert(block.lapdm.kind == GSM_UL_LAPDM_SABM);
    assert(!memcmp(block.l2, expected_l2, sizeof expected_l2));

    /* Pure encoder -> hard-bit decoder round trip exercises the same
     * diagonal without relying on the captured RF words. */
    gsm_facch_encode(expected_l2, encoded);
    assert(gsm_ul_decode_facch_bits(encoded, &block) == GSM_UL_DECODE_OK);
    assert(!memcmp(block.l2, expected_l2, sizeof expected_l2));

    /* The fixture is the physical 8-word lane snapshot.  Its first four
     * bursts carry the even FACCH symbols and its last four carry the odd
     * symbols; compare those exact diagonal positions with the pure encoder.
     * The opposite symbols are traffic-owned and intentionally not inspected. */
    for (unsigned burst = 0; burst < GSM_UL_FACCH_BURSTS; burst++) {
        unsigned half = burst / 4u;
        for (unsigned j = 0; j < 57u; j++) {
            unsigned index = 2u * j + half;
            assert(bits[burst][index] == encoded[burst][index]);
        }
    }
}

int main(void)
{
    test_sabm_roundtrip();
    test_si3_roundtrip();
    test_measurement_report_classifier();
    test_duplicate_conflict_missing_and_reset();
    test_stale_partial_eviction_recovers_pool();
    test_queue_backpressure_and_burst_identity();
    test_corruption_and_lapdm_classification();
    test_hard_bit_adapter();
    test_facch_live_c1_fixture();
    puts("gsm_ul: xCCH lane collector/Viterbi/FIRE/LAPDm PASS");
    return 0;
}
