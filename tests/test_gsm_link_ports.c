/* Focused contract test for the Internet handset-link production endpoint
 * (, milestones "Production ports",
 * "Speech transport" and the service-event foundations).
 *
 * Exercises the bounded SPSC queues through the public endpoint API with
 * this TU standing in for both the emulator and network-agent sides:
 * disabled-by-default inertness, UL publish/take ordering and drop-newest
 * overflow, DL deliver/consume selection with sender-timeline mapping,
 * staleness and bearer-generation fencing, control backpressure without
 * drops, media-sync gating, transient reset preserving the opt-in flag,
 * per-BTS port binding outside serialized state, live-peer service
 * decisions, alerting/origination predicates, disconnect attribution, and
 * emit helpers.
 *
 * No sockets, workers, allocation, or I/O anywhere in this closure except
 * the pthreads used by the SPSC hammer, which models the two threads.
 */

#include <assert.h>
#include <stdint.h>
#include <string.h>

#include <pthread.h>

#include "gsm/bts/gsm_link_endpoint.h"
#include "gsm/bts/gsm_bts.h"
#include "harness/scenarios/gsm_live_peer.h"

static GsmLinkVoiceFrame make_voice(uint64_t seq, uint64_t ts, uint8_t kind,
                                    uint32_t epoch, uint32_t generation,
                                    uint8_t seed)
{
    GsmLinkVoiceFrame f;
    unsigned i;

    memset(&f, 0, sizeof f);
    f.seq = seq;
    f.media_ts = ts;
    f.kind = kind;
    for (i = 0u; i < GSM_TCH_FS_CODEC_BYTES; ++i)
        f.codec[i] = (uint8_t)(seed + i);
    (void)epoch;
    (void)generation;
    return f;
}

static GsmBtsTchFsUlFrame make_ul_frame(uint64_t seq, uint32_t fn,
                                        uint32_t epoch,
                                        uint32_t generation, uint8_t seed)
{
    GsmBtsTchFsUlFrame f;
    unsigned i;

    memset(&f, 0, sizeof f);
    f.seq = seq;
    for (i = 0u; i < GSM_TCH_FS_BURSTS; ++i)
        f.burst_fn[i] = fn;
    f.config_epoch = epoch;
    f.assignment_generation = generation;
    for (i = 0u; i < GSM_TCH_FS_CODEC_BYTES; ++i)
        f.codec[i] = (uint8_t)(seed + i);
    return f;
}

static GsmLinkCtrlRecord make_ctrl(uint8_t kind, uint8_t id_seed)
{
    GsmLinkCtrlRecord r;
    unsigned i;

    memset(&r, 0, sizeof r);
    r.kind = kind;
    for (i = 0u; i < GSM_LINK_OP_ID_BYTES; ++i)
        r.op_id[i] = (uint8_t)(id_seed + i);
    r.session_generation = 7u;
    r.machine_epoch = 9u;
    r.payload_len = 4u;
    r.payload[0] = id_seed;
    return r;
}

static void test_disabled_by_default(void)
{
    GsmLinkEndpoint ep;
    GsmBtsTchFsUlFrame ul = make_ul_frame(1u, 13u, 11u, 7u, 0x21u);
    GsmLinkVoiceFrame vf = make_voice(2u, 480u, GSM_LINK_FRAME_SPEECH,
                                      11u, 7u, 0x31u);
    uint8_t codec[GSM_TCH_FS_CODEC_BYTES];
    uint8_t kind = 0xffu;
    GsmLinkCtrlRecord rec = make_ctrl(GSM_LINK_CTRL_SMS_SUBMIT, 1u);
    GsmLinkCtrlRecord out;

    memset(codec, 0xa5, sizeof codec);
    gsm_link_endpoint_init(&ep);
    /* Zero-initialized means inert: every direction refuses work. */
    assert(!gsm_link_endpoint_enabled(&ep));
    gsm_link_ul_publish(&ep, &ul);
    assert(gsm_link_ul_depth(&ep) == 0u);
    assert(gsm_link_ul_dropped(&ep) == 0u);
    assert(!gsm_link_ul_take(&ep, &vf));
    assert(!gsm_link_dl_consume(&ep, 3u, 11u, 7u, codec, &kind));
    assert(gsm_link_dl_depth(&ep) == 0u);
    assert(!gsm_link_dl_deliver(&ep, &vf));
    assert(!gsm_link_ctrl_send(&ep, &rec));
    assert(!gsm_link_ctrl_recv(&ep, &out));
    assert(!gsm_link_ctrl_take(&ep, &out));
    assert(!gsm_link_ctrl_deliver(&ep, &rec));
    gsm_link_endpoint_set_enabled(NULL, 1);
    assert(!gsm_link_endpoint_enabled(NULL));
}

static void test_live_playout_jitter_and_recovery(void)
{
    GsmLinkEndpoint ep;
    GsmLinkVoiceFrame f, out;
    const unsigned jitter[] = { 0u, 7u, 3u, 11u, 4u };
    unsigned next = 0u, played = 0u, ms;

    gsm_link_endpoint_init(&ep);
    gsm_link_endpoint_set_enabled(&ep, 1);
    assert(gsm_link_endpoint_set_playout_delay(
        &ep, GSM_LINK_DL_PLAYOUT_DELAY_GROUPS));
    assert(!gsm_link_endpoint_set_playout_delay(&ep, GSM_LINK_VOICE_QUEUE));
    /* Three minutes at 50 frames/s: varying worker/network latency must
     * neither accumulate clock debt nor remove/repeat speech frames. */
    for (ms = 0u; ms <= 180060u; ++ms) {
        if (next < 9000u && ms >= next * 20u + jitter[next % 5u]) {
            f = make_voice(next + 1u, (uint64_t)next * 160u,
                           GSM_LINK_FRAME_SPEECH, 11u, 7u, 0x21u);
            assert(gsm_link_dl_deliver(&ep, &f));
            ++next;
        }
        if (ms % 20u == 0u &&
            gsm_link_dl_consume_frame(&ep, ms / 20u, 11u, 7u, &out)) {
            assert(out.seq == ++played);
            assert(out.media_ts == (uint64_t)(played - 1u) * 160u);
        }
    }
    assert(next == 9000u && played == next);
    assert(gsm_link_dl_stale(&ep) == 0u && gsm_link_dl_dropped(&ep) == 0u);

    /* The largest supported delay must not trigger backlog recovery
     * while its legitimate initial buffer is still filling. */
    gsm_link_endpoint_reset(&ep);
    assert(gsm_link_endpoint_set_playout_delay(&ep, GSM_LINK_VOICE_QUEUE / 2u));
    for (unsigned group = 0u; group <= GSM_LINK_VOICE_QUEUE / 2u; ++group) {
        f = make_voice(group + 1u, (uint64_t)group * 160u,
                       GSM_LINK_FRAME_SPEECH, 11u, 7u, 0x21u);
        assert(gsm_link_dl_deliver(&ep, &f));
        int got = gsm_link_dl_consume_frame(&ep, group, 11u, 7u, &out);
        assert(got == (group == GSM_LINK_VOICE_QUEUE / 2u));
    }
    assert(out.seq == 1u && gsm_link_dl_stale(&ep) == 0u);
    assert(gsm_link_endpoint_set_playout_delay(
        &ep, GSM_LINK_DL_PLAYOUT_DELAY_GROUPS));
    gsm_link_endpoint_reset(&ep);
    assert(ep.playout_delay_groups == GSM_LINK_DL_PLAYOUT_DELAY_GROUPS);
    f = make_voice(1u, 0u, GSM_LINK_FRAME_SPEECH, 11u, 7u, 0x21u);
    assert(gsm_link_dl_deliver(&ep, &f));
    assert(!gsm_link_dl_consume_frame(&ep, 0u, 11u, 7u, &out));
    assert(gsm_link_dl_consume_frame(&ep, 3u, 11u, 7u, &out));
    /* After a consumer pause / overflow gap, a full queue of future
     * timestamps must resume instead of starving for those old deadlines. */
    for (next = 0u; next < GSM_LINK_VOICE_QUEUE; ++next) {
        f = make_voice(next + 2u, (uint64_t)(100u + next) * 160u,
                       GSM_LINK_FRAME_SPEECH, 11u, 7u, 0x21u);
        assert(gsm_link_dl_deliver(&ep, &f));
    }
    assert(gsm_link_dl_consume_frame(&ep, 4u, 11u, 7u, &out));
    assert(out.seq == 15u && gsm_link_dl_stale(&ep) == 13u);
    assert(gsm_link_dl_depth(&ep) == 2u);
    assert(gsm_link_dl_consume_frame(&ep, 5u, 11u, 7u, &out));
    assert(out.seq == 16u);
    assert(gsm_link_dl_consume_frame(&ep, 6u, 11u, 7u, &out));
    assert(out.seq == 17u);

    /* An exhausted late queue loses its obsolete anchor and re-buffers. */
    f = make_voice(18u, 116u * 160u, GSM_LINK_FRAME_SPEECH, 11u, 7u, 0x21u);
    assert(gsm_link_dl_deliver(&ep, &f));
    assert(!gsm_link_dl_consume_frame(&ep, 100u, 11u, 7u, &out));
    assert(!ep.sync.valid);
    f = make_voice(19u, 117u * 160u, GSM_LINK_FRAME_SPEECH, 11u, 7u, 0x21u);
    assert(gsm_link_dl_deliver(&ep, &f));
    assert(!gsm_link_dl_consume_frame(&ep, 101u, 11u, 7u, &out));
    assert(gsm_link_dl_consume_frame(&ep, 104u, 11u, 7u, &out));
    assert(out.seq == 19u);

    /* A raw protocol recorder has no playout clock and preserves gaps. */
    f = make_voice(25u, 1000u * 160u, GSM_LINK_FRAME_SPEECH, 11u, 7u, 0x21u);
    assert(gsm_link_dl_deliver(&ep, &f));
    assert(gsm_link_dl_take(&ep, &out));
    assert(out.seq == 25u && out.media_ts == 1000u * 160u);
    assert(!gsm_link_dl_take(&ep, &out));

    /* A receiver running behind wall time must shed latency rather than
     * collapse into silence. It cannot recover lost source frames, but
     * nearly every local radio opportunity must still carry fresh speech. */
    gsm_link_endpoint_reset(&ep);
    next = played = 0u;
    uint64_t last = 0u;
    for (unsigned group = 0u; group < 5000u; ++group) {
        while (next * 20u <= group * 28u) {
            f = make_voice(next + 1u, (uint64_t)next * 160u,
                           GSM_LINK_FRAME_SPEECH, 11u, 7u, 0x21u);
            (void)gsm_link_dl_deliver(&ep, &f);
            ++next;
        }
        if (gsm_link_dl_consume_frame(&ep, group, 11u, 7u, &out)) {
            assert(out.seq > last);
            last = out.seq;
            ++played;
        }
    }
    assert(played >= 4900u);
    assert(gsm_link_dl_stale(&ep) > 0u);
    assert(gsm_link_dl_depth(&ep) <= GSM_LINK_VOICE_QUEUE);
}

static void test_ul_sid_classification(void)
{
    GsmLinkEndpoint ep;
    GsmBtsTchFsUlFrame source;
    GsmLinkVoiceFrame out;
    /* Independent SID-field vector from TS 101 318 section 5.1.2,
     * including the RTP signature nibble in these bit positions. */
    const unsigned sid_bits[] = {57u, 58u, 60u, 61u, 63u, 64u, 66u, 67u,
        69u, 70u, 72u, 73u, 75u, 76u, 78u, 79u};

    gsm_link_endpoint_init(&ep);
    gsm_link_endpoint_set_enabled(&ep, 1);
    memset(&source, 0, sizeof source);
    source.codec[0] = 0xD0u;
    for (unsigned errors = 0u; errors <= 16u; ++errors) {
        source.seq = errors + 1u;
        gsm_link_ul_publish(&ep, &source);
        assert(gsm_link_ul_take(&ep, &out));
        assert(out.kind == (errors <= 1u ? GSM_LINK_FRAME_SID :
                            errors < 16u ? GSM_LINK_FRAME_ERASURE : GSM_LINK_FRAME_SPEECH));
        assert(!memcmp(out.codec, source.codec, sizeof out.codec));
        if (errors < 16u) {
            unsigned bit = sid_bits[errors];
            source.codec[bit / 8u] |= (uint8_t)(1u << (7u - bit % 8u));
        }
    }
    /* Non-SID parameter bits must not affect classification. */
    memset(source.codec, 0, sizeof source.codec);
    source.codec[0] = 0xDFu;
    source.codec[1] = 0xFFu;
    source.codec[5] = 0xFFu;
    source.codec[6] = 0xFFu;
    gsm_link_ul_publish(&ep, &source);
    assert(gsm_link_ul_take(&ep, &out));
    assert(out.kind == GSM_LINK_FRAME_SID);
}

static void test_enable_lifecycle(void)
{
    GsmLinkEndpoint ep;

    gsm_link_endpoint_init(&ep);
    gsm_link_endpoint_set_enabled(&ep, 1);
    assert(gsm_link_endpoint_enabled(&ep));
    gsm_link_endpoint_set_enabled(&ep, 0);
    assert(!gsm_link_endpoint_enabled(&ep));
}

/* Count usable bursts rather than deriving groups from the frame label.
 * Only the fifth label supplies the link timestamp. */
static void test_ul_speech_groups(void)
{
    GsmLinkEndpoint ep;
    GsmLinkVoiceFrame out;
    unsigned bursts = 0;
    gsm_link_endpoint_init(&ep);
    gsm_link_endpoint_set_enabled(&ep, 1);
    for (unsigned fn = 0; fn < 3u * 26u; ++fn) {
        if (fn % 26u == 12u || fn % 26u == 25u) continue;
        GsmBtsTchFsUlFrame frame = make_ul_frame(fn + 1u, 0u, 11u, 7u, 0x21u);
        frame.burst_fn[4] = fn;
        gsm_link_ul_publish(&ep, &frame);
        assert(gsm_link_ul_take(&ep, &out));
        assert(out.media_ts == (bursts / 4u) * 160u);
        ++bursts;
    }
    assert(bursts == 72u);
}

static void test_ul_publish_take_order(void)
{
    GsmLinkEndpoint ep;
    GsmBtsTchFsUlFrame f0 = make_ul_frame(10u, 13u, 11u, 7u, 0x21u);
    GsmBtsTchFsUlFrame f1 = make_ul_frame(11u, 39u, 11u, 7u, 0x31u);
    GsmLinkVoiceFrame got;

    gsm_link_endpoint_init(&ep);
    gsm_link_endpoint_set_enabled(&ep, 1);
    gsm_link_ul_publish(&ep, &f0);
    gsm_link_ul_publish(&ep, &f1);
    assert(gsm_link_ul_depth(&ep) == 2u);
    /* Sender timeline: FN 13 decodes to traffic group 3, FN 39 to group 9;
     * media timestamps follow at one 160-sample frame per group. */
    assert(gsm_link_ul_take(&ep, &got));
    assert(got.seq == 10u && got.media_ts == 3u * GSM_LINK_FRAME_SAMPLES);
    assert(got.kind == GSM_LINK_FRAME_SPEECH);
    assert(memcmp(got.codec, f0.codec, sizeof got.codec) == 0);
    assert(gsm_link_ul_take(&ep, &got));
    assert(got.seq == 11u && got.media_ts == 9u * GSM_LINK_FRAME_SAMPLES);
    assert(!gsm_link_ul_take(&ep, &got));
    assert(gsm_link_ul_depth(&ep) == 0u);
}

static void test_ul_drop_newest_on_full(void)
{
    GsmLinkEndpoint ep;
    unsigned i;
    GsmLinkVoiceFrame got;

    gsm_link_endpoint_init(&ep);
    gsm_link_endpoint_set_enabled(&ep, 1);
    for (i = 0u; i < GSM_LINK_VOICE_QUEUE; ++i) {
        GsmBtsTchFsUlFrame f = make_ul_frame(100u + i, 13u, 11u, 7u,
                                             (uint8_t)i);
        gsm_link_ul_publish(&ep, &f);
    }
    assert(gsm_link_ul_depth(&ep) == GSM_LINK_VOICE_QUEUE);
    {
        GsmBtsTchFsUlFrame extra = make_ul_frame(999u, 13u, 11u, 7u, 0xffu);
        gsm_link_ul_publish(&ep, &extra);
    }
    assert(gsm_link_ul_depth(&ep) == GSM_LINK_VOICE_QUEUE);
    assert(gsm_link_ul_dropped(&ep) == 1u);
    /* Oldest history stands: the dropped frame never displaces it. */
    for (i = 0u; i < GSM_LINK_VOICE_QUEUE; ++i) {
        assert(gsm_link_ul_take(&ep, &got));
        assert(got.seq == 100u + i);
    }
    assert(!gsm_link_ul_take(&ep, &got));
}

static void test_publish_inert_when_disabled(void)
{
    GsmLinkEndpoint ep;
    GsmBtsTchFsUlFrame f = make_ul_frame(1u, 13u, 11u, 7u, 0x21u);

    gsm_link_endpoint_init(&ep);
    gsm_link_ul_publish(&ep, &f);
    assert(gsm_link_ul_depth(&ep) == 0u);
}

static void sync_for_test(GsmLinkEndpoint *ep, uint64_t sender_ts0,
                          uint32_t local_group0, uint32_t epoch,
                          uint32_t generation)
{
    gsm_link_endpoint_set_enabled(ep, 1);
    gsm_link_media_sync(ep, sender_ts0, local_group0, epoch, generation);
}

/* Identity mapping used across the DL tests: sender group g plays out at
 * local group g (sender_ts0 = 0, local_group0 = 0). */
static void test_dl_consume_selects_and_holds_future(void)
{
    GsmLinkEndpoint ep;
    GsmLinkVoiceFrame cur = make_voice(20u, 9u * GSM_LINK_FRAME_SAMPLES,
                                       GSM_LINK_FRAME_SPEECH, 11u, 7u, 0x51u);
    GsmLinkVoiceFrame future = make_voice(21u, 14u * GSM_LINK_FRAME_SAMPLES,
                                          GSM_LINK_FRAME_SPEECH, 11u, 7u,
                                          0x61u);
    uint8_t codec[GSM_TCH_FS_CODEC_BYTES];
    uint8_t kind = 0xffu;

    gsm_link_endpoint_init(&ep);
    sync_for_test(&ep, 0u, 0u, 11u, 7u);
    assert(gsm_link_dl_deliver(&ep, &cur));
    assert(gsm_link_dl_deliver(&ep, &future));
    memset(codec, 0xa5, sizeof codec);
    assert(gsm_link_dl_consume(&ep, 9u, 11u, 7u, codec, &kind));
    assert(kind == GSM_LINK_FRAME_SPEECH);
    assert(memcmp(codec, cur.codec, sizeof codec) == 0);
    assert(gsm_link_dl_depth(&ep) == 1u);
    /* The future frame is kept for its own group. */
    kind = 0xffu;
    assert(!gsm_link_dl_consume(&ep, 9u, 11u, 7u, codec, &kind));
    assert(gsm_link_dl_depth(&ep) == 1u);
    assert(gsm_link_dl_consume(&ep, 14u, 11u, 7u, codec, &kind));
    assert(kind == GSM_LINK_FRAME_SPEECH);
    assert(memcmp(codec, future.codec, sizeof codec) == 0);
    assert(gsm_link_dl_depth(&ep) == 0u);
}

static void test_dl_offset_mapping(void)
{
    GsmLinkEndpoint ep;
    /* Sender restarts its timeline (ts0 = 100 frames) while the local
     * bearer is at group 500: the mapping, not the raw values, drives
     * playout. */
    GsmLinkVoiceFrame f = make_voice(30u, 102u * GSM_LINK_FRAME_SAMPLES,
                                     GSM_LINK_FRAME_SID, 11u, 7u, 0x71u);
    uint8_t codec[GSM_TCH_FS_CODEC_BYTES];
    uint8_t kind = 0xffu;

    gsm_link_endpoint_init(&ep);
    sync_for_test(&ep, 100u * GSM_LINK_FRAME_SAMPLES, 500u, 11u, 7u);
    assert(gsm_link_dl_deliver(&ep, &f));
    /* Sender ts 102 -> local group 502; a request for 501 holds it. */
    assert(!gsm_link_dl_consume(&ep, 501u, 11u, 7u, codec, &kind));
    assert(gsm_link_dl_consume(&ep, 502u, 11u, 7u, codec, &kind));
    assert(kind == GSM_LINK_FRAME_SID);
    assert(memcmp(codec, f.codec, sizeof codec) == 0);
}

static void test_dl_drops_stale_and_wrong_generation(void)
{
    GsmLinkEndpoint ep;
    GsmLinkVoiceFrame old = make_voice(30u, 2u * GSM_LINK_FRAME_SAMPLES,
                                       GSM_LINK_FRAME_SPEECH, 11u, 7u, 0x71u);
    uint8_t codec[GSM_TCH_FS_CODEC_BYTES];
    uint8_t kind = 0xffu;

    gsm_link_endpoint_init(&ep);
    /* No sync: nothing is usable, everything counts stale. */
    assert(gsm_link_dl_deliver(&ep, &old) == 0);
    sync_for_test(&ep, 0u, 0u, 11u, 7u);
    assert(gsm_link_dl_deliver(&ep, &old));
    memset(codec, 0xa5, sizeof codec);
    /* Group 2 mapped more than 2 groups behind group 9: too old. */
    assert(!gsm_link_dl_consume(&ep, 9u, 11u, 7u, codec, &kind));
    assert(gsm_link_dl_depth(&ep) == 0u);
    assert(gsm_link_dl_stale(&ep) == 1u);
    /* Bearer generation moved: the whole queue belongs to the old call. */
    {
        GsmLinkVoiceFrame g = make_voice(40u, 10u * GSM_LINK_FRAME_SAMPLES,
                                         GSM_LINK_FRAME_SPEECH, 11u, 7u,
                                         0x91u);
        assert(gsm_link_dl_deliver(&ep, &g));
        assert(!gsm_link_dl_consume(&ep, 10u, 11u, 99u, codec, &kind));
        assert(gsm_link_dl_depth(&ep) == 0u);
        assert(gsm_link_dl_stale(&ep) == 2u);
    }
}

/* First consume anchors the media sync on the oldest frame. */
static void test_dl_adopts_sync_on_first_frame(void)
{
    GsmLinkEndpoint ep;
    GsmLinkVoiceFrame f = make_voice(20u, 9u * GSM_LINK_FRAME_SAMPLES,
                                     GSM_LINK_FRAME_SPEECH, 11u, 7u,
                                     0x51u);
    uint8_t codec[GSM_TCH_FS_CODEC_BYTES];
    uint8_t kind = 0xffu;

    gsm_link_endpoint_init(&ep);
    gsm_link_endpoint_set_enabled(&ep, 1);
    assert(gsm_link_dl_deliver(&ep, &f));
    memset(codec, 0xa5, sizeof codec);
    /* No manual sync: the consume anchors sender ts 9 onto group 9
     * and delivers immediately. */
    assert(gsm_link_dl_consume(&ep, 9u, 11u, 7u, codec, &kind));
    assert(kind == GSM_LINK_FRAME_SPEECH);
    assert(memcmp(codec, f.codec, sizeof codec) == 0);
    assert(gsm_link_dl_depth(&ep) == 0u);
    /* The anchor sticks for the rest of the bearer. */
    {
        GsmLinkVoiceFrame g = make_voice(21u, 10u * GSM_LINK_FRAME_SAMPLES,
                                         GSM_LINK_FRAME_SPEECH, 11u, 7u,
                                         0x61u);
        assert(gsm_link_dl_deliver(&ep, &g));
        assert(gsm_link_dl_consume(&ep, 10u, 11u, 7u, codec, &kind));
        assert(memcmp(codec, g.codec, sizeof codec) == 0);
    }
}

/* Bearer move purges, then the next bearer re-anchors on arrival. */
static void test_dl_bearer_move_purges_then_readopts(void)
{
    GsmLinkEndpoint ep;
    GsmLinkVoiceFrame g = make_voice(40u, 10u * GSM_LINK_FRAME_SAMPLES,
                                     GSM_LINK_FRAME_SPEECH, 11u, 7u,
                                     0x91u);
    GsmLinkVoiceFrame h = make_voice(41u, 30u * GSM_LINK_FRAME_SAMPLES,
                                     GSM_LINK_FRAME_SPEECH, 11u, 7u,
                                     0x31u);
    uint8_t codec[GSM_TCH_FS_CODEC_BYTES];
    uint8_t kind = 0xffu;
    uint64_t stale_before;

    gsm_link_endpoint_init(&ep);
    gsm_link_endpoint_set_enabled(&ep, 1);
    assert(gsm_link_dl_deliver(&ep, &g));
    assert(gsm_link_dl_consume(&ep, 10u, 11u, 7u, codec, &kind));
    assert(gsm_link_dl_depth(&ep) == 0u);
    stale_before = gsm_link_dl_stale(&ep);
    /* New bearer: the stale generation purges without anchoring. */
    assert(gsm_link_dl_deliver(&ep, &h));
    assert(!gsm_link_dl_consume(&ep, 30u, 11u, 99u, codec, &kind));
    assert(gsm_link_dl_depth(&ep) == 0u);
    assert(gsm_link_dl_stale(&ep) == stale_before + 1u);
    /* Fresh arrival on the new bearer anchors and plays. */
    assert(gsm_link_dl_deliver(&ep, &h));
    assert(gsm_link_dl_consume(&ep, 30u, 11u, 99u, codec, &kind));
    assert(kind == GSM_LINK_FRAME_SPEECH);
    assert(memcmp(codec, h.codec, sizeof codec) == 0);
}

/* Voice reset drops queued speech but keeps control + opt-in.  The
 * DL half deliberately leaves the media sync armed so the
 * bearer-move purge keeps fencing stragglers (see
 * gsm_link_voice_reset_dl). */
static void test_voice_reset_keeps_control(void)
{
    GsmLinkEndpoint ep;
    GsmLinkVoiceFrame f = make_voice(20u, 9u * GSM_LINK_FRAME_SAMPLES,
                                     GSM_LINK_FRAME_SPEECH, 11u, 7u,
                                     0x51u);
    GsmLinkCtrlRecord rec;
    GsmLinkCtrlRecord back;

    gsm_link_endpoint_init(&ep);
    gsm_link_endpoint_set_enabled(&ep, 1);
    sync_for_test(&ep, 0u, 0u, 11u, 7u);
    assert(gsm_link_dl_deliver(&ep, &f));
    memset(&rec, 0, sizeof rec);
    rec.kind = GSM_LINK_CTRL_CALL_ORIGINATE;
    memcpy(rec.payload, "700002", 7u);
    rec.payload_len = 7u;
    assert(gsm_link_ctrl_send(&ep, &rec));
    /* Agent side (UL consumer) then peer side (DL consumer), as the
     * two threads would at call end. */
    gsm_link_voice_reset_ul(&ep);
    gsm_link_voice_reset_dl(&ep);
    assert(gsm_link_dl_depth(&ep) == 0u);
    assert(ep.sync.valid == 1u);
    assert(gsm_link_endpoint_enabled(&ep));
    /* The control record survives the voice reset. */
    memset(&back, 0, sizeof back);
    assert(gsm_link_ctrl_take(&ep, &back));
    assert(back.kind == GSM_LINK_CTRL_CALL_ORIGINATE);
    assert(gsm_link_ctrl_take(&ep, &back) == 0);
    /* The next call re-anchors on its own first frame. */
    assert(gsm_link_dl_deliver(&ep, &f));
    {
        uint8_t codec[GSM_TCH_FS_CODEC_BYTES];
        uint8_t kind = 0xffu;
        assert(gsm_link_dl_consume(&ep, 9u, 11u, 7u, codec, &kind));
        assert(kind == GSM_LINK_FRAME_SPEECH);
    }
}

static void test_dl_drop_newest_when_agent_overruns(void)
{
    GsmLinkEndpoint ep;
    unsigned i;
    GsmLinkVoiceFrame f;

    gsm_link_endpoint_init(&ep);
    sync_for_test(&ep, 0u, 0u, 11u, 7u);
    for (i = 0u; i < GSM_LINK_VOICE_QUEUE; ++i) {
        GsmLinkVoiceFrame d = make_voice(50u + i,
                                         (30u + i) * GSM_LINK_FRAME_SAMPLES,
                                         GSM_LINK_FRAME_SPEECH, 11u, 7u,
                                         (uint8_t)i);
        assert(gsm_link_dl_deliver(&ep, &d));
    }
    f = make_voice(999u, 99u * GSM_LINK_FRAME_SAMPLES, GSM_LINK_FRAME_SPEECH,
                   11u, 7u, 0xffu);
    assert(!gsm_link_dl_deliver(&ep, &f));
    assert(gsm_link_dl_dropped(&ep) == 1u);
    /* Drain in mapped-group order. */
    {
        uint8_t codec[GSM_TCH_FS_CODEC_BYTES];
        uint8_t kind = 0xffu;
        for (i = 0u; i < GSM_LINK_VOICE_QUEUE; ++i)
            assert(gsm_link_dl_consume(&ep, 30u + i, 11u, 7u, codec,
                                       &kind));
    }
}

static void test_control_backpressure_never_drops(void)
{
    GsmLinkEndpoint ep;
    unsigned i;
    GsmLinkCtrlRecord got;

    gsm_link_endpoint_init(&ep);
    gsm_link_endpoint_set_enabled(&ep, 1);
    for (i = 0u; i < GSM_LINK_CTRL_QUEUE; ++i) {
        GsmLinkCtrlRecord r = make_ctrl(GSM_LINK_CTRL_CALL_ORIGINATE,
                                        (uint8_t)i);
        assert(gsm_link_ctrl_send(&ep, &r));
    }
    {
        GsmLinkCtrlRecord extra = make_ctrl(GSM_LINK_CTRL_CALL_CLEAR,
                                            0xffu);
        /* Full: backpressure, never a silent drop. */
        assert(!gsm_link_ctrl_send(&ep, &extra));
    }
    for (i = 0u; i < GSM_LINK_CTRL_QUEUE; ++i) {
        assert(gsm_link_ctrl_take(&ep, &got));
        assert(got.kind == GSM_LINK_CTRL_CALL_ORIGINATE);
        assert(got.op_id[0] == (uint8_t)i);
        assert(got.session_generation == 7u && got.machine_epoch == 9u);
    }
    assert(!gsm_link_ctrl_take(&ep, &got));
    /* Agent-to-emulator direction round-trips. */
    {
        GsmLinkCtrlRecord r = make_ctrl(GSM_LINK_CTRL_SMS_SUBMIT, 0x42u);
        assert(gsm_link_ctrl_deliver(&ep, &r));
        assert(gsm_link_ctrl_recv(&ep, &got));
        assert(got.kind == GSM_LINK_CTRL_SMS_SUBMIT);
        assert(got.op_id[0] == 0x42u);
        assert(!gsm_link_ctrl_recv(&ep, &got));
    }
    /* A full-size SMS TPDU fits a DELIVER payload; one byte more
     * never enters the queue. */
    {
        GsmLinkCtrlRecord big = make_ctrl(GSM_LINK_CTRL_SMS_DELIVER, 7u);
        GsmLinkCtrlRecord bad;
        unsigned i;
        for (i = 0u; i < GSM_LINK_CTRL_PAYLOAD_MAX; ++i)
            big.payload[i] = (uint8_t)i;
        big.payload_len = GSM_LINK_CTRL_PAYLOAD_MAX;
        assert(gsm_link_ctrl_deliver(&ep, &big));
        assert(gsm_link_ctrl_recv(&ep, &got));
        assert(got.kind == GSM_LINK_CTRL_SMS_DELIVER);
        assert(got.payload_len == GSM_LINK_CTRL_PAYLOAD_MAX);
        assert(got.payload[GSM_LINK_CTRL_PAYLOAD_MAX - 1u] ==
               (uint8_t)(GSM_LINK_CTRL_PAYLOAD_MAX - 1u));
        assert(!gsm_link_ctrl_recv(&ep, &got));
        memset(&bad, 0, sizeof bad);
        bad.kind = GSM_LINK_CTRL_SMS_DELIVER;
        bad.payload_len = GSM_LINK_CTRL_PAYLOAD_MAX + 1u;
        assert(!gsm_link_ctrl_deliver(&ep, &bad));
    }
    /* Rejected shapes never enter the queue. */
    {
        GsmLinkCtrlRecord bad;
        memset(&bad, 0, sizeof bad);
        assert(!gsm_link_ctrl_send(&ep, &bad));
        bad = make_ctrl(GSM_LINK_CTRL_PAGE, 1u);
        bad.payload_len = GSM_LINK_CTRL_PAYLOAD_MAX + 1u;
        assert(!gsm_link_ctrl_send(&ep, &bad));
    }
}

static void test_reset_drops_queues_keeps_opt_in(void)
{
    GsmLinkEndpoint ep;
    GsmBtsTchFsUlFrame f = make_ul_frame(1u, 13u, 11u, 7u, 0x21u);
    GsmLinkVoiceFrame d = make_voice(2u, 9u * GSM_LINK_FRAME_SAMPLES,
                                     GSM_LINK_FRAME_SPEECH, 11u, 7u, 0x31u);
    GsmLinkCtrlRecord r = make_ctrl(GSM_LINK_CTRL_PAGE, 3u);
    GsmLinkVoiceFrame stale_probe;

    gsm_link_endpoint_init(&ep);
    gsm_link_endpoint_set_enabled(&ep, 1);
    gsm_link_media_sync(&ep, 0u, 0u, 11u, 7u);
    gsm_link_ul_publish(&ep, &f);
    assert(gsm_link_dl_deliver(&ep, &d));
    assert(gsm_link_ctrl_send(&ep, &r));
    /* Quiescent reset (bind/snapshot-restore path): queued transport is
     * dropped, the opt-in and the drop accounting stay. */
    gsm_link_endpoint_reset(&ep);
    assert(gsm_link_endpoint_enabled(&ep));
    assert(gsm_link_ul_depth(&ep) == 0u);
    assert(gsm_link_dl_depth(&ep) == 0u);
    assert(!gsm_link_ul_take(&ep, &stale_probe));
}

static void test_port_bind_lives_outside_serialized_state(void)
{
    GsmLivePeer peer;
    GsmBtsState bts;
    GsmBtsTchFsUlFrame f = make_ul_frame(500u, 13u, 11u, 7u, 0xa1u);
    GsmLinkVoiceFrame got;

    memset(&peer, 0, sizeof peer);
    memset(&bts, 0, sizeof bts);
    /* Zero-initialized BTS carries no port: publication is inert. */
    assert(bts.link_port == NULL);
    gsm_link_ul_publish(bts.link_port, &f);
    peer.ports.bts = &bts;
    assert(gsm_live_peer_link_bind(&peer, 1));
    assert(bts.link_port == &peer.link_endpoint);
    assert(gsm_link_endpoint_enabled(&peer.link_endpoint));
    gsm_link_ul_publish(bts.link_port, &f);
    assert(gsm_link_ul_depth(&peer.link_endpoint) == 1u);
    assert(gsm_link_ul_take(&peer.link_endpoint, &got));
    assert(got.seq == 500u);
    /* Snapshot restore detaches the port (queue contents never entered
     * the snapshot); the owner rebinds explicitly. */
    bts.link_port = NULL;
    gsm_link_ul_publish(bts.link_port, &f);
    assert(gsm_link_ul_depth(&peer.link_endpoint) == 0u);
    assert(gsm_live_peer_link_bind(&peer, 1));
    assert(bts.link_port == &peer.link_endpoint);
    gsm_link_ul_publish(bts.link_port, &f);
    assert(gsm_link_ul_depth(&peer.link_endpoint) == 1u);
    assert(gsm_live_peer_link_unbind(&peer));
    assert(bts.link_port == NULL);
    assert(!gsm_live_peer_link_bind(NULL, 1));
    assert(!gsm_live_peer_link_unbind(NULL));
}

static GsmLinkDecision stub_reject_call(void *ctx, const char *caller_number)
{
    (void)ctx;
    (void)caller_number;
    return GSM_LINK_DECISION_REJECT;
}

static GsmLinkDecision stub_defer_sms(void *ctx, const char *sender,
                                      unsigned septet_count)
{
    (void)ctx;
    (void)sender;
    (void)septet_count;
    return GSM_LINK_DECISION_DEFER;
}

static unsigned notify_originate_calls;
static unsigned notify_alerting_calls;
static unsigned notify_connected_calls;
static unsigned notify_disconnected_calls;
static int last_disconnect_leg = -1;
static int last_disconnect_origin = -1;
static int last_disconnect_cause = -1;
static char last_originate_digits[22];

static void stub_notify_originate(void *ctx, const char *destination)
{
    (void)ctx;
    ++notify_originate_calls;
    if (destination) {
        unsigned i = 0u;
        while (i < sizeof last_originate_digits - 1u && destination[i])
            last_originate_digits[i] = destination[i], ++i;
        last_originate_digits[i] = '\0';
    }
}

static void stub_notify_alerting(void *ctx)
{
    (void)ctx;
    ++notify_alerting_calls;
}

static void stub_notify_connected(void *ctx)
{
    (void)ctx;
    ++notify_connected_calls;
}

static void stub_notify_disconnected(void *ctx, int leg_is_mo, int origin,
                                       int gsm_cause)
{
    (void)ctx;
    ++notify_disconnected_calls;
    last_disconnect_leg = leg_is_mo;
    last_disconnect_origin = origin;
    last_disconnect_cause = gsm_cause;
}

static void test_service_ops_defaults_and_mapping(void)
{
    GsmLivePeer peer;
    GsmLinkServiceOps ops;

    memset(&peer, 0, sizeof peer);
    /* No interface installed: legacy admit-by-default, no service. */
    assert(!gsm_live_peer_service_present(&peer));
    assert(gsm_live_peer_service_decide_mt_call(&peer, "700002") ==
           GSM_LINK_DECISION_ADMIT);
    assert(gsm_live_peer_service_decide_mt_sms(&peer, "+700001", 7u) ==
           GSM_LINK_DECISION_ADMIT);
    assert(!gsm_live_peer_set_service_ops(NULL, NULL));

    memset(&ops, 0, sizeof ops);
    ops.decide_mt_call = stub_reject_call;
    ops.decide_mt_sms = stub_defer_sms;
    ops.notify_mo_originate = stub_notify_originate;
    ops.notify_mt_alerting = stub_notify_alerting;
    ops.notify_connected = stub_notify_connected;
    ops.notify_disconnected = stub_notify_disconnected;
    assert(gsm_live_peer_set_service_ops(&peer, &ops));
    assert(gsm_live_peer_service_present(&peer));
    assert(gsm_live_peer_service_decide_mt_call(&peer, "700002") ==
           GSM_LINK_DECISION_REJECT);
    /* NULL caller number admits: the request path validates first. */
    assert(gsm_live_peer_service_decide_mt_call(&peer, NULL) ==
           GSM_LINK_DECISION_ADMIT);
    assert(gsm_live_peer_service_decide_mt_sms(&peer, "+700001", 7u) ==
           GSM_LINK_DECISION_DEFER);
    /* Clearing restores the legacy default. */
    assert(gsm_live_peer_set_service_ops(&peer, NULL));
    assert(!gsm_live_peer_service_present(&peer));
    assert(gsm_live_peer_service_decide_mt_call(&peer, "700002") ==
           GSM_LINK_DECISION_ADMIT);
    assert(gsm_live_peer_service_decide_mt_sms(&peer, "+700001", 7u) ==
           GSM_LINK_DECISION_ADMIT);
}

static void test_milestone_predicates(void)
{
    GsmLivePeer peer;

    memset(&peer, 0, sizeof peer);
    /* MT alerting: only the adapter's decoded-ALERTING observation, never
     * a downstream L3 state on its own. */
    peer.mt_call.mt_call.state = GSM_MT_CALL_WAIT_CIPHER_COMPLETE;
    assert(!gsm_live_peer_mt_alerting_observed(&peer));
    peer.mt_call.link_alerting_observed = 1u;
    assert(gsm_live_peer_mt_alerting_observed(&peer));
    peer.mt_call.link_alerting_observed = 0u;
    assert(!gsm_live_peer_mt_alerting_observed(&peer));
    assert(!gsm_live_peer_mt_alerting_observed(NULL));
    /* MO originate: only with observed SETUP digits. */
    {
        const char *digits = NULL;
        assert(!gsm_live_peer_mo_originated(&peer, &digits));
        memcpy(peer.mo_call.call.called_number, "700002",
               sizeof "700002");
        assert(gsm_live_peer_mo_originated(&peer, &digits));
        assert(digits && !strcmp(digits, "700002"));
    }
    assert(!gsm_live_peer_mo_originated(NULL, NULL));
}

static void test_disconnect_attribution(void)
{
    GsmLivePeer peer;
    int leg = -1, origin = -1, cause = -1;

    memset(&peer, 0, sizeof peer);
    gsm_live_peer_link_disconnect_parts(NULL, &leg, &origin, &cause);
    assert(leg == 0 && origin == GSM_LINK_CLEAR_ORIGIN_UNKNOWN &&
           cause == 0);
    gsm_live_peer_link_disconnect_parts(&peer, &leg, &origin, &cause);
    assert(leg == 0 && origin == GSM_LINK_CLEAR_ORIGIN_UNKNOWN &&
           cause == 0);
    /* MT no-answer timer with the recorded cause 19. */
    peer.mt_call.link_clear_local = 1u;
    peer.mt_call.mt_call.clear_cause = 19u;
    peer.mt_call.mt_call.clear_cause_valid = 1u;
    gsm_live_peer_link_disconnect_parts(&peer, &leg, &origin, &cause);
    assert(leg == 0 && origin == GSM_LINK_CLEAR_ORIGIN_TIMEOUT &&
           cause == 19);
    /* MT handset hangup carries its own recorded cause. */
    peer.mt_call.link_clear_local = 0u;
    peer.mt_call.link_clear_remote = 1u;
    peer.mt_call.mt_call.clear_cause = 16u;
    gsm_live_peer_link_disconnect_parts(&peer, &leg, &origin, &cause);
    assert(leg == 0 && origin == GSM_LINK_CLEAR_ORIGIN_HANDSET &&
           cause == 16);
    /* MO network clear vs handset clearing (cause 16 observed). */
    memset(&peer, 0, sizeof peer);
    peer.link_was_mo = 1u;
    peer.mo_call.link_clear_local = 1u;
    gsm_live_peer_link_disconnect_parts(&peer, &leg, &origin, &cause);
    assert(leg == 1 && origin == GSM_LINK_CLEAR_ORIGIN_NETWORK &&
           cause == 0);
    peer.mo_call.link_clear_local = 0u;
    peer.mo_call.link_clear_remote = 1u;
    gsm_live_peer_link_disconnect_parts(&peer, &leg, &origin, &cause);
    assert(leg == 1 && origin == GSM_LINK_CLEAR_ORIGIN_HANDSET &&
           cause == 16);
}

static void test_emit_helpers_null_safe(void)
{
    GsmLivePeer peer;
    GsmLinkServiceOps ops;

    memset(&peer, 0, sizeof peer);
    notify_originate_calls = notify_alerting_calls = 0u;
    notify_connected_calls = notify_disconnected_calls = 0u;
    last_disconnect_leg = last_disconnect_origin = last_disconnect_cause = -1;
    /* No ops: silent no-ops. */
    gsm_live_peer_notify_mo_originate(&peer, "700002");
    gsm_live_peer_notify_mt_alerting(&peer);
    gsm_live_peer_notify_connected(&peer);
    gsm_live_peer_notify_disconnected(&peer, 0,
                                      GSM_LINK_CLEAR_ORIGIN_TIMEOUT, 19);
    gsm_live_peer_notify_mo_originate(NULL, "700002");
    assert(notify_originate_calls == 0u && notify_alerting_calls == 0u);
    assert(notify_connected_calls == 0u && notify_disconnected_calls == 0u);

    memset(&ops, 0, sizeof ops);
    ops.notify_mo_originate = stub_notify_originate;
    ops.notify_mt_alerting = stub_notify_alerting;
    ops.notify_connected = stub_notify_connected;
    ops.notify_disconnected = stub_notify_disconnected;
    assert(gsm_live_peer_set_service_ops(&peer, &ops));
    gsm_live_peer_notify_mo_originate(&peer, "700002");
    gsm_live_peer_notify_mt_alerting(&peer);
    gsm_live_peer_notify_connected(&peer);
    gsm_live_peer_notify_disconnected(&peer, 0,
                                      GSM_LINK_CLEAR_ORIGIN_TIMEOUT, 19);
    assert(notify_originate_calls == 1u && notify_alerting_calls == 1u);
    assert(notify_connected_calls == 1u && notify_disconnected_calls == 1u);
    assert(last_disconnect_leg == 0);
    assert(last_disconnect_origin == GSM_LINK_CLEAR_ORIGIN_TIMEOUT);
    assert(last_disconnect_cause == 19);
    assert(!strcmp(last_originate_digits, "700002"));
}

#define HAMMER_FRAMES 200000u

typedef struct HammerCtx {
    GsmLinkEndpoint *ep;
    unsigned done;
    unsigned long long taken;
} HammerCtx;

static void *hammer_producer(void *opaque)
{
    HammerCtx *ctx = (HammerCtx *)opaque;
    unsigned i;

    for (i = 0u; i < HAMMER_FRAMES; ++i) {
        GsmBtsTchFsUlFrame f = make_ul_frame(1000u + i, 13u, 11u, 7u,
                                             (uint8_t)i);
        gsm_link_ul_publish(ctx->ep, &f);
    }
    __atomic_store_n(&ctx->done, 1u, __ATOMIC_RELEASE);
    return NULL;
}

static void *hammer_consumer(void *opaque)
{
    HammerCtx *ctx = (HammerCtx *)opaque;
    uint64_t expect = 1000u;
    GsmLinkVoiceFrame got;

    for (;;) {
        if (!gsm_link_ul_take(ctx->ep, &got)) {
            if (!__atomic_load_n(&ctx->done, __ATOMIC_ACQUIRE))
                continue;
            /* Done was acquired: a final frame may have published after
             * the failed take above, so drain before exiting. */
            while (gsm_link_ul_take(ctx->ep, &got)) {
                ++ctx->taken;
                assert(got.seq >= expect);
                expect = got.seq + 1u;
            }
            break;
        }
        ++ctx->taken;
        /* FIFO order is preserved across the release/acquire handoff;
         * drops only ever discard the newest frame, so taken sequences
         * advance monotonically. */
        assert(got.seq >= expect);
        expect = got.seq + 1u;
    }
    return NULL;
}

static void test_concurrent_spsc_hammer(void)
{
    static GsmLinkEndpoint ep;
    pthread_t prod;
    pthread_t cons;
    HammerCtx ctx;

    gsm_link_endpoint_init(&ep);
    gsm_link_endpoint_set_enabled(&ep, 1);
    ctx.ep = &ep;
    ctx.done = 0u;
    ctx.taken = 0u;
    assert(!pthread_create(&prod, NULL, hammer_producer, &ctx));
    assert(!pthread_create(&cons, NULL, hammer_consumer, &ctx));
    assert(!pthread_join(prod, NULL));
    assert(!pthread_join(cons, NULL));
    /* Takes plus producer-side drops reconcile exactly to the published
     * total: no frame duplicated, none lost except by the drop-newest
     * policy under contention (200k frames through 16 slots). */
    assert(ctx.taken + gsm_link_ul_dropped(&ep) == HAMMER_FRAMES);
    assert(gsm_link_ul_depth(&ep) == 0u);
}

static void *hammer_ctrl_producer(void *opaque)
{
    GsmLinkEndpoint *ep = (GsmLinkEndpoint *)opaque;
    unsigned i;

    for (i = 0u; i < 5000u; ++i) {
        GsmLinkCtrlRecord r = make_ctrl(GSM_LINK_CTRL_CALL_STATUS,
                                        (uint8_t)i);
        while (!gsm_link_ctrl_send(ep, &r)) {
        }
    }
    return NULL;
}

static void test_concurrent_ctrl_hammer(void)
{
    static GsmLinkEndpoint ep;
    pthread_t prod;
    unsigned i;
    GsmLinkCtrlRecord got;
    unsigned long long received = 0u;
    uint64_t expect = 0u;

    gsm_link_endpoint_init(&ep);
    gsm_link_endpoint_set_enabled(&ep, 1);
    assert(!pthread_create(&prod, NULL, hammer_ctrl_producer, &ep));
    /* Control never drops: every sent record arrives exactly once, in
     * order, with backpressure absorbing the speed mismatch. */
    for (i = 0u; i < 5000u; ++i) {
        while (!gsm_link_ctrl_take(&ep, &got))
            ;
        assert(got.kind == GSM_LINK_CTRL_CALL_STATUS);
        assert(got.op_id[0] == (uint8_t)expect);
        ++expect;
        ++received;
    }
    assert(!pthread_join(prod, NULL));
    assert(received == 5000u);
    assert(gsm_link_ctrl_take(&ep, &got) == 0);
}

int main(void)
{
    test_ul_sid_classification();
    test_live_playout_jitter_and_recovery();
    test_disabled_by_default();
    test_enable_lifecycle();
    test_ul_speech_groups();
    test_ul_publish_take_order();
    test_ul_drop_newest_on_full();
    test_publish_inert_when_disabled();
    test_dl_consume_selects_and_holds_future();
    test_dl_offset_mapping();
    test_dl_drops_stale_and_wrong_generation();
    test_dl_adopts_sync_on_first_frame();
    test_dl_bearer_move_purges_then_readopts();
    test_voice_reset_keeps_control();
    test_dl_drop_newest_when_agent_overruns();
    test_control_backpressure_never_drops();
    test_reset_drops_queues_keeps_opt_in();
    test_port_bind_lives_outside_serialized_state();
    test_service_ops_defaults_and_mapping();
    test_milestone_predicates();
    test_disconnect_attribution();
    test_emit_helpers_null_safe();
    test_concurrent_spsc_hammer();
    test_concurrent_ctrl_hammer();
    return 0;
}
