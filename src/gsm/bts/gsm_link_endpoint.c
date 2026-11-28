/* Internet handset-link endpoint: bounded SPSC port logic on an explicit
 * instance.  Split monotonic producer/consumer cursors with release/acquire
 * publication (the __atomic builtins, so this compiles under both gnu99
 * test and gnu11 native flags): the payload copy completes before the
 * publish store.  No file-scope mutable state, no mutex, no allocation, no
 * OS call, no logging.  Reset and enable changes require quiescence; the
 * data path itself is race-free between one producer and one consumer.
 */

#include "gsm/bts/gsm_link_endpoint.h"

#include <string.h>

enum { LINK_PLAYOUT_GROW_COOLDOWN = 10u, LINK_PLAYOUT_SHRINK_COOLDOWN = 100u };

/* Same traffic-group numbering as the TCH audio edge: four-burst speech
 * groups count traffic frames only (the FN12/FN25 SACCH frames do not
 * advance the diagonal interleave).  Cited from the audio source
 * selection. */
static uint32_t link_group_for_fn(uint32_t fn)
{
    uint32_t mf = fn / 26u;
    uint32_t mod = fn % 26u;
    uint32_t traffic_index = mf * 24u + (mod < 12u ? mod : mod - 1u);

    return traffic_index / 4u;
}

/* GSM 06.31 / TS 46.031 section 6.1.1: 0..1 mismatching SID bits
 * identify valid SID, 2..15 invalid SID, and >=16 speech. In the packed
 * FR format the RPE pulses start at bit 57 of each 56-bit subframe.
 * The SID field uses both high pulse bits except pulses 4..12 of the
 * last subframe, where only the high bit participates (95 bits total).
 * Classification uses the BTS-decoded codec payload, never DSP state. */
static uint8_t link_fr_kind(const uint8_t *codec)
{
    unsigned errors = 0u;

    if ((codec[0] >> 4) != 0xDu)
        return GSM_LINK_FRAME_SPEECH;
    for (unsigned sub = 0u; sub < 4u; ++sub) {
        for (unsigned pulse = 0u; pulse < 13u; ++pulse) {
            unsigned bit = 57u + sub * 56u + pulse * 3u;
            errors += (codec[bit / 8u] >> (7u - bit % 8u)) & 1u;
            if (sub < 3u || pulse < 4u) {
                ++bit;
                errors += (codec[bit / 8u] >> (7u - bit % 8u)) & 1u;
            }
            if (errors >= 16u)
                return GSM_LINK_FRAME_SPEECH;
        }
    }
    return errors <= 1u ? GSM_LINK_FRAME_SID : GSM_LINK_FRAME_ERASURE;
}

static int link_voice_push(GsmLinkVoiceQueue *q, const GsmLinkVoiceFrame *f)
{
    uint64_t write;
    uint64_t read;

    if (!q || !f || f->kind > GSM_LINK_FRAME_NO_DATA)
        return 0;
    write = __atomic_load_n(&q->write, __ATOMIC_RELAXED);
    read = __atomic_load_n(&q->read, __ATOMIC_ACQUIRE);
    if (write - read >= GSM_LINK_VOICE_QUEUE) {
        /* Lossy media: the new frame is dropped, the queued history stands. */
        __atomic_add_fetch(&q->dropped, 1u, __ATOMIC_RELAXED);
        return 0;
    }
    memcpy(&q->frames[write & GSM_LINK_VOICE_MASK], f, sizeof *f);
    /* Publish only after the payload copy is complete. */
    __atomic_store_n(&q->write, write + 1u, __ATOMIC_RELEASE);
    return 1;
}

static int link_voice_peek(const GsmLinkVoiceQueue *q, uint64_t read,
                           const GsmLinkVoiceFrame **out)
{
    uint64_t write;

    if (!q || !out)
        return 0;
    write = __atomic_load_n(
        (const uint64_t *)&q->write, __ATOMIC_ACQUIRE);
    if (write == read)
        return 0;
    /* The head slot is producer-committed (write acquire) and is not reused
     * until read advances past it, so it is stable to inspect. */
    *out = &q->frames[read & GSM_LINK_VOICE_MASK];
    return 1;
}

static void link_voice_release(GsmLinkVoiceQueue *q, uint64_t read)
{
    /* Release the slot only after the payload copy is complete. */
    __atomic_store_n(&q->read, read + 1u, __ATOMIC_RELEASE);
}

static int link_ctrl_push(GsmLinkCtrlQueue *q, const GsmLinkCtrlRecord *r)
{
    uint64_t write;
    uint64_t read;

    if (!q || !r || r->kind == 0u ||
        r->payload_len > GSM_LINK_CTRL_PAYLOAD_MAX)
        return 0;
    write = __atomic_load_n(&q->write, __ATOMIC_RELAXED);
    read = __atomic_load_n(&q->read, __ATOMIC_ACQUIRE);
    if (write - read >= GSM_LINK_CTRL_QUEUE)
        return 0;
    memcpy(&q->records[write & GSM_LINK_CTRL_MASK], r, sizeof *r);
    __atomic_store_n(&q->write, write + 1u, __ATOMIC_RELEASE);
    return 1;
}

static int link_ctrl_pop(GsmLinkCtrlQueue *q, GsmLinkCtrlRecord *r)
{
    uint64_t read;
    uint64_t write;

    if (!q || !r)
        return 0;
    read = __atomic_load_n(&q->read, __ATOMIC_RELAXED);
    write = __atomic_load_n(&q->write, __ATOMIC_ACQUIRE);
    if (write == read)
        return 0;
    memcpy(r, &q->records[read & GSM_LINK_CTRL_MASK], sizeof *r);
    __atomic_store_n(&q->read, read + 1u, __ATOMIC_RELEASE);
    return 1;
}

static unsigned link_queue_depth(const uint64_t *write, const uint64_t *read)
{
    uint64_t w;
    uint64_t r;

    if (!write || !read)
        return 0u;
    w = __atomic_load_n(write, __ATOMIC_ACQUIRE);
    r = __atomic_load_n(read, __ATOMIC_ACQUIRE);
    return (unsigned)(w - r);
}

static int link_enabled(const GsmLinkEndpoint *ep)
{
    if (!ep)
        return 0;
    return __atomic_load_n(&ep->enabled, __ATOMIC_ACQUIRE) ? 1 : 0;
}

void gsm_link_endpoint_init(GsmLinkEndpoint *ep)
{
    if (!ep)
        return;
    memset(ep, 0, sizeof *ep);
}

void gsm_link_endpoint_reset(GsmLinkEndpoint *ep)
{
    uint8_t enabled;
    uint8_t playout_delay;
    uint64_t ul_dropped;
    uint64_t dl_dropped;

    if (!ep)
        return;
    /* Quiescence is the caller's contract: no concurrent queue access. */
    enabled = (uint8_t)__atomic_load_n(&ep->enabled, __ATOMIC_RELAXED);
    playout_delay = ep->playout_base_delay_groups;
    ul_dropped = __atomic_load_n(&ep->ul.dropped, __ATOMIC_RELAXED);
    dl_dropped = __atomic_load_n(&ep->dl.dropped, __ATOMIC_RELAXED);
    memset(ep, 0, sizeof *ep);
    ep->enabled = enabled;
    ep->playout_delay_groups = playout_delay;
    ep->playout_base_delay_groups = playout_delay;
    __atomic_store_n(&ep->ul.dropped, ul_dropped, __ATOMIC_RELAXED);
    __atomic_store_n(&ep->dl.dropped, dl_dropped, __ATOMIC_RELAXED);
}

void gsm_link_voice_reset_ul(GsmLinkEndpoint *ep)
{
    uint64_t write;

    if (!ep)
        return;
    /* Agent thread only: discard unforwarded uplink speech. */
    write = __atomic_load_n(&ep->ul.write, __ATOMIC_RELAXED);
    __atomic_store_n(&ep->ul.read, write, __ATOMIC_RELAXED);
}

void gsm_link_voice_reset_dl(GsmLinkEndpoint *ep)
{
    uint64_t write;

    if (!ep)
        return;
    /* Peer/emulator thread only: drop unplayed downlink speech.  The
     * media sync stays armed so the bearer-move purge in
     * gsm_link_dl_consume keeps fencing stragglers. */
    write = __atomic_load_n(&ep->dl.write, __ATOMIC_RELAXED);
    __atomic_store_n(&ep->dl.read, write, __ATOMIC_RELAXED);
}

void gsm_link_endpoint_set_enabled(GsmLinkEndpoint *ep, int enabled)
{
    if (!ep)
        return;
    /* Quiescence is the caller's contract; release pairs with the
     * acquire loads on the data path. */
    __atomic_store_n(&ep->enabled, enabled ? (uint8_t)1u : (uint8_t)0u,
                     __ATOMIC_RELEASE);
}

int gsm_link_endpoint_enabled(const GsmLinkEndpoint *ep)
{
    return link_enabled(ep);
}

int gsm_link_endpoint_set_playout_delay(GsmLinkEndpoint *ep, unsigned groups)
{
    if (!ep || groups > GSM_LINK_VOICE_QUEUE / 2u)
        return 0;
    ep->playout_delay_groups = (uint8_t)groups;
    ep->playout_base_delay_groups = (uint8_t)groups;
    ep->playout_next_adjust_group = 0u;
    return 1;
}

void gsm_link_dl_recommend_rtt(GsmLinkEndpoint *ep, uint32_t rtt_ms)
{
    if (!ep) return;
    uint64_t groups = ((uint64_t)rtt_ms * 2u + 19u) / 20u;
    if (groups > GSM_LINK_VOICE_QUEUE / 2u)
        groups = GSM_LINK_VOICE_QUEUE / 2u;
    if (__atomic_load_n(&ep->recommended_delay_groups, __ATOMIC_RELAXED) != groups)
        __atomic_store_n(&ep->recommended_delay_groups, (uint8_t)groups,
                         __ATOMIC_RELEASE);
}

static unsigned link_playout_target(const GsmLinkEndpoint *ep)
{
    if (!ep->playout_base_delay_groups) return 0u;
    unsigned hint = __atomic_load_n(&ep->recommended_delay_groups,
                                    __ATOMIC_ACQUIRE);
    return hint ? hint : ep->playout_base_delay_groups;
}

static int link_playout_buffered_speech(const GsmLinkEndpoint *ep, uint64_t timestamp)
{
    unsigned count = ep->playout_delay_groups + 1u;
    uint64_t read = __atomic_load_n(&ep->dl.read, __ATOMIC_RELAXED);
    uint64_t write = __atomic_load_n(&ep->dl.write, __ATOMIC_ACQUIRE);
    if (write - read < count ||
        timestamp > UINT64_MAX - (uint64_t)(count - 1u) * GSM_LINK_FRAME_SAMPLES)
        return 0;
    /* These producer-committed slots cannot be reused until this consumer
     * releases them. Sparse SID/future records do not prove a full speech
     * cushion and must retain their original timestamp gaps. */
    for (unsigned i = 0; i < count; ++i) {
        const GsmLinkVoiceFrame *frame = &ep->dl.frames[(read + i) & GSM_LINK_VOICE_MASK];
        if (frame->kind != GSM_LINK_FRAME_SPEECH ||
            frame->media_ts != timestamp + (uint64_t)i * GSM_LINK_FRAME_SAMPLES)
            return 0;
    }
    return 1;
}

/* Growth adds one concealment opportunity per200ms at most; reductions
 * remove one future/DTX wait per2s without dropping continuous speech.
 * Both operations change only the radio consumer's clock mapping. */
static void link_playout_adjust(GsmLinkEndpoint *ep, uint32_t group,
                                 uint64_t timestamp, uint64_t mapped)
{
    if (!ep->playout_base_delay_groups || !ep->sync.played)
        return;
    unsigned target = link_playout_target(ep);
    int due = (int32_t)(group - ep->playout_next_adjust_group) >= 0;
    if (due && target > ep->playout_delay_groups &&
        ep->sync.local_group0 < UINT32_MAX) {
        ++ep->playout_delay_groups;
        ++ep->sync.local_group0;
        ++mapped;
        ep->playout_next_adjust_group = group + LINK_PLAYOUT_GROW_COOLDOWN;
    } else if (due && target < ep->playout_delay_groups && mapped > group &&
               timestamp >= ep->sync.sender_ts0 &&
               timestamp - ep->sync.sender_ts0 >= GSM_LINK_FRAME_SAMPLES) {
        --ep->playout_delay_groups;
        ep->sync.sender_ts0 += GSM_LINK_FRAME_SAMPLES;
        --mapped;
        ep->playout_next_adjust_group = group + LINK_PLAYOUT_SHRINK_COOLDOWN;
    }
    /* A shorter network path can leave clock debt even when the requested
     * target is unchanged. During a future/DTX wait, already holding the
     * target plus the frame to play means further waiting is unnecessary.
     * Retire only that quiet interval; retain every queued speech frame.
     * A true local-clock rewind is handled by bounded backlog recovery. */
    if (mapped > group && group >= ep->sync.local_group0 &&
        link_playout_buffered_speech(ep, timestamp) &&
        timestamp >= ep->sync.sender_ts0) {
        uint64_t shift = mapped - group;
        uint64_t span = (timestamp - ep->sync.sender_ts0) / GSM_LINK_FRAME_SAMPLES;
        if (shift > span) shift = span;
        ep->sync.sender_ts0 += shift * GSM_LINK_FRAME_SAMPLES;
    }
}

void gsm_link_media_sync(GsmLinkEndpoint *ep, uint64_t sender_ts0,
                         uint32_t local_group0, uint32_t config_epoch,
                         uint32_t assignment_generation)
{
    if (!ep)
        return;
    /* Established at media enable under the same quiescence contract. */
    ep->sync.sender_ts0 = sender_ts0;
    ep->sync.local_group0 = local_group0;
    ep->sync.config_epoch = config_epoch;
    ep->sync.assignment_generation = assignment_generation;
    ep->sync.valid = 1u;
    ep->sync.played = 0u;
    ep->playout_next_adjust_group = local_group0 + LINK_PLAYOUT_GROW_COOLDOWN;
}

void gsm_link_ul_publish(GsmLinkEndpoint *ep,
                         const GsmBtsTchFsUlFrame *frame)
{
    GsmLinkVoiceFrame vf;
    uint32_t group;

    if (!link_enabled(ep) || !frame)
        return;
    group = link_group_for_fn(frame->burst_fn[4u]);
    memset(&vf, 0, sizeof vf);
    vf.seq = frame->seq;
    /* Sender timeline: one traffic group per 160-sample frame. */
    vf.media_ts = (uint64_t)group * GSM_LINK_FRAME_SAMPLES;
    vf.kind = link_fr_kind(frame->codec);
    memcpy(vf.codec, frame->codec, GSM_TCH_FS_CODEC_BYTES);
    link_voice_push(&ep->ul, &vf);
}

int gsm_link_ul_take(GsmLinkEndpoint *ep, GsmLinkVoiceFrame *frame)
{
    uint64_t read;
    uint64_t write;

    if (!ep || !frame)
        return 0;
    read = __atomic_load_n(&ep->ul.read, __ATOMIC_RELAXED);
    write = __atomic_load_n(&ep->ul.write, __ATOMIC_ACQUIRE);
    if (write == read)
        return 0;
    memcpy(frame, &ep->ul.frames[read & GSM_LINK_VOICE_MASK],
           sizeof *frame);
    link_voice_release(&ep->ul, read);
    return 1;
}

int gsm_link_dl_deliver(GsmLinkEndpoint *ep, const GsmLinkVoiceFrame *frame)
{
    if (!link_enabled(ep) || !frame)
        return 0;
    return link_voice_push(&ep->dl, frame);
}

int gsm_link_dl_take(GsmLinkEndpoint *ep, GsmLinkVoiceFrame *frame)
{
    uint64_t read;
    const GsmLinkVoiceFrame *head;

    if (!link_enabled(ep) || !frame)
        return 0;
    read = __atomic_load_n(&ep->dl.read, __ATOMIC_RELAXED);
    if (!link_voice_peek(&ep->dl, read, &head))
        return 0;
    *frame = *head;
    link_voice_release(&ep->dl, read);
    __atomic_add_fetch(&ep->dl_consumed, 1u, __ATOMIC_RELAXED);
    return 1;
}

int gsm_link_dl_consume_frame(GsmLinkEndpoint *ep, uint32_t group,
                               uint32_t config_epoch,
                               uint32_t assignment_generation,
                               GsmLinkVoiceFrame *frame_out)
{
    uint64_t read;
    const GsmLinkVoiceFrame *head;
    unsigned discarded = 0u;

    if (!link_enabled(ep) || !frame_out)
        return 0;
    __atomic_add_fetch(&ep->dl_requests, 1u, __ATOMIC_RELAXED);
    /* No sync: anchor the oldest queued frame to this group (that is
     * the media-enable moment).  A bearer move first purges the whole
     * queue — queued frames cannot be told apart from the new
     * bearer's, so adoption waits for the next arrival rather than
     * anchoring mixed content. */
    if (!ep->sync.valid ||
        ep->sync.config_epoch != config_epoch ||
        ep->sync.assignment_generation != assignment_generation) {
        read = __atomic_load_n(&ep->dl.read, __ATOMIC_RELAXED);
        if (ep->sync.valid) {
            for (;;) {
                if (!link_voice_peek(&ep->dl, read, &head)) {
                    ep->sync.valid = 0u;
                    return 0;
                }
                link_voice_release(&ep->dl, read);
                __atomic_add_fetch(&ep->dl_stale, 1u,
                                   __ATOMIC_RELAXED);
                ++read;
            }
        }
        if (!link_voice_peek(&ep->dl, read, &head))
            return 0;
        ep->playout_delay_groups = (uint8_t)link_playout_target(ep);
        ep->sync.sender_ts0 = head->media_ts;
        ep->sync.local_group0 = group + ep->playout_delay_groups;
        ep->sync.config_epoch = config_epoch;
        ep->sync.assignment_generation = assignment_generation;
        ep->sync.valid = 1u;
        ep->sync.played = 0u;
        ep->playout_next_adjust_group = group + ep->playout_delay_groups + LINK_PLAYOUT_GROW_COOLDOWN;
    }
    read = __atomic_load_n(&ep->dl.read, __ATOMIC_RELAXED);
    for (;;) {
        uint64_t mapped;

        if (!link_voice_peek(&ep->dl, read, &head)) {
            /* A delayed/stalled sender must not remain permanently late
             * against an obsolete clock anchor. Rebuffer its next arrival. */
            if (discarded && ep->playout_delay_groups)
                ep->sync.valid = 0u;
            return 0;
        }
        /* Sender timestamps at or before the sync point predate this
         * bearer; timestamps map forward at one group per frame. */
        if (head->media_ts < ep->sync.sender_ts0) {
            link_voice_release(&ep->dl, read);
            __atomic_add_fetch(&ep->dl_stale, 1u, __ATOMIC_RELAXED);
            ++read;
            ++discarded;
            continue;
        }
        mapped = (uint64_t)ep->sync.local_group0 +
                 (head->media_ts - ep->sync.sender_ts0) /
                     GSM_LINK_FRAME_SAMPLES;
        if (mapped + GSM_LINK_DL_MAX_LAG_GROUPS < group) {
            link_voice_release(&ep->dl, read);
            __atomic_add_fetch(&ep->dl_stale, 1u, __ATOMIC_RELAXED);
            ++read;
            ++discarded;
            continue;
        }
        break;
    }
    if (!link_voice_peek(&ep->dl, read, &head))
        return 0;
    {
        unsigned high_water = ep->playout_delay_groups * 2u;
        uint64_t mapped = (uint64_t)ep->sync.local_group0 +
                          (head->media_ts - ep->sync.sender_ts0) /
                              GSM_LINK_FRAME_SAMPLES;
        if (high_water < GSM_LINK_VOICE_QUEUE / 2u)
            high_water = GSM_LINK_VOICE_QUEUE / 2u;
        /* Frames for a later group are kept: this group legitimately has
         * no network frame yet (DTX gap or jitter). */
        if (ep->playout_delay_groups &&
            gsm_link_dl_depth(ep) >= high_water) {
            /* The local clock paused or fell behind a live sender. A
             * bounded queue alone is insufficient: drop-newest leaves a
             * succession of increasingly distant future frames at its head.
             * The consumer retires that backlog before overflow and
             * resumes at bounded latency. Sparse DTX/future packets
             * never trigger this path. */
            unsigned trim = gsm_link_dl_depth(ep) - ep->playout_delay_groups;
            while (trim--) {
                link_voice_release(&ep->dl, read++);
                __atomic_add_fetch(&ep->dl_stale, 1u, __ATOMIC_RELAXED);
            }
            if (!link_voice_peek(&ep->dl, read, &head))
                return 0;
            ep->sync.sender_ts0 = head->media_ts;
            ep->sync.local_group0 = group;
            ep->sync.played = 0u;
            ep->playout_next_adjust_group = group + LINK_PLAYOUT_GROW_COOLDOWN;
            mapped = group;
        }
        link_playout_adjust(ep, group, head->media_ts, mapped);
        mapped = (uint64_t)ep->sync.local_group0 +
                 (head->media_ts - ep->sync.sender_ts0) /
                     GSM_LINK_FRAME_SAMPLES;
        if (mapped > group)
            return 0;
        *frame_out = *head;
        link_voice_release(&ep->dl, read);
        __atomic_add_fetch(&ep->dl_consumed, 1u, __ATOMIC_RELAXED);
        ep->sync.played = 1u;
        return 1;
    }
}

int gsm_link_dl_consume(GsmLinkEndpoint *ep, uint32_t group,
                         uint32_t config_epoch,
                         uint32_t assignment_generation,
                         uint8_t codec[GSM_TCH_FS_CODEC_BYTES],
                         uint8_t *kind_out)
{
    GsmLinkVoiceFrame frame;

    if (!codec || !kind_out)
        return 0;
    if (!gsm_link_dl_consume_frame(ep, group, config_epoch,
                                   assignment_generation, &frame))
        return 0;
    memcpy(codec, frame.codec, GSM_TCH_FS_CODEC_BYTES);
    *kind_out = frame.kind;
    return 1;
}

int gsm_link_ctrl_send(GsmLinkEndpoint *ep, const GsmLinkCtrlRecord *record)
{
    if (!link_enabled(ep) || !record)
        return 0;
    return link_ctrl_push(&ep->to_net, record);
}

int gsm_link_ctrl_recv(GsmLinkEndpoint *ep, GsmLinkCtrlRecord *record)
{
    if (!link_enabled(ep) || !record)
        return 0;
    return link_ctrl_pop(&ep->from_net, record);
}

int gsm_link_ctrl_take(GsmLinkEndpoint *ep, GsmLinkCtrlRecord *record)
{
    if (!link_enabled(ep) || !record)
        return 0;
    return link_ctrl_pop(&ep->to_net, record);
}

int gsm_link_ctrl_deliver(GsmLinkEndpoint *ep,
                          const GsmLinkCtrlRecord *record)
{
    if (!link_enabled(ep) || !record)
        return 0;
    return link_ctrl_push(&ep->from_net, record);
}

unsigned gsm_link_ul_depth(const GsmLinkEndpoint *ep)
{
    if (!ep)
        return 0u;
    return link_queue_depth(&ep->ul.write, &ep->ul.read);
}

unsigned gsm_link_ul_dropped(const GsmLinkEndpoint *ep)
{
    if (!ep)
        return 0u;
    return (unsigned)__atomic_load_n(&ep->ul.dropped, __ATOMIC_ACQUIRE);
}

unsigned gsm_link_dl_depth(const GsmLinkEndpoint *ep)
{
    if (!ep)
        return 0u;
    return link_queue_depth(&ep->dl.write, &ep->dl.read);
}

unsigned gsm_link_dl_dropped(const GsmLinkEndpoint *ep)
{
    if (!ep)
        return 0u;
    return (unsigned)__atomic_load_n(&ep->dl.dropped, __ATOMIC_ACQUIRE);
}

unsigned gsm_link_dl_stale(const GsmLinkEndpoint *ep)
{
    if (!ep)
        return 0u;
    return (unsigned)__atomic_load_n(&ep->dl_stale, __ATOMIC_ACQUIRE);
}

unsigned gsm_link_dl_consumed(const GsmLinkEndpoint *ep)
{
    if (!ep)
        return 0u;
    return (unsigned)__atomic_load_n(&ep->dl_consumed, __ATOMIC_ACQUIRE);
}

unsigned gsm_link_dl_requests(const GsmLinkEndpoint *ep)
{
    if (!ep)
        return 0u;
    return (unsigned)__atomic_load_n(&ep->dl_requests, __ATOMIC_ACQUIRE);
}
