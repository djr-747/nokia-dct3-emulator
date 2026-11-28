#ifndef GSM_LINK_ENDPOINT_H
#define GSM_LINK_ENDPOINT_H

/* Internet handset-link production endpoint (,
 * milestones "Production ports" and "Speech transport").
 *
 * One endpoint instance per handset, owned OUTSIDE the serialized machine
 * state (e.g. by the harness live peer) and attached to its BTS through an
 * explicit port pointer that snapshot restore clears.  Queue contents never
 * enter a snapshot; stale post-restore media is fenced by the media sync
 * generation.  Binding is explicit: the composition owner binds (which
 * resets the queues), enables, and unbinds.
 *
 * Bounded, typed, single-writer queues carry GSM FR codec frames (33 bytes)
 * and small control records between the emulator threads and the network
 * agent.  Each queue has split monotonic producer/consumer cursors with
 * release/acquire publication (the __atomic builtins, so this compiles
 * under both gnu99 test and gnu11 native flags): the payload copy
 * completes before the publish store, and no mutex, allocation, OS call, or
 * logging occurs on the data path.  A full voice queue drops the NEW frame
 * (lossy media); a full control queue reports backpressure and never
 * silently drops a semantic event.
 *
 * Reset and enable changes require quiescence: no concurrent publish,
 * consume, take, or deliver on that endpoint.  In practice reset runs at
 * bind time and at snapshot restore with the machine stopped.  The data
 * path itself (publish/consume/take/deliver) is race-free between one
 * producer and one consumer thread.
 *
 * Media clock: queued voice frames carry the SENDER's speech timeline (a
 * media timestamp in 8 kHz units plus a frame kind).  The consumer maps
 * that timeline onto local playout through an explicit sync established at
 * media enable, and validates the LOCAL bearer tokens it passes in;
 * independently running phones never share group or generation values.
 * SID/DTX semantics ride the frame kind, and timestamp gaps preserve
 * elapsed-time information across DTX suppression.
 *
 * Publish/consume run only at existing speech-frame and control
 * boundaries.  Nothing here runs per MCU instruction or DSP tick.
 *
 * Pure protocol types: stdint-only, no hardware, DSP, environment, host-I/O,
 * or global dependencies (see tools/check_gsm_purity.py).
 */

#include <stddef.h>
#include <stdint.h>

#include "gsm/l1/gsm_dl.h"
#include "gsm/bts/gsm_link_sms_port.h"
#include "gsm/bts/gsm_bts_tch_fs_ul.h"

/* Proposed initial capacities (spec): 16 voice records and 32 control
 * records per direction.  Both are powers of two for cursor masking. */
#define GSM_LINK_VOICE_QUEUE 16u
#define GSM_LINK_VOICE_MASK (GSM_LINK_VOICE_QUEUE - 1u)
#define GSM_LINK_CTRL_QUEUE 32u
#define GSM_LINK_CTRL_MASK (GSM_LINK_CTRL_QUEUE - 1u)
#define GSM_LINK_OP_ID_BYTES 16u
/* One raw SMS TPDU (wire max 320 bytes) fits a control payload with
 * room to spare: 32 slots times ~340 bytes per direction stays a
 * bounded SPSC queue (~11 KiB each way). */
#define GSM_LINK_CTRL_PAYLOAD_MAX 320u
/* DL frames mapped more than this many local groups behind the requested
 * group are too old to be useful (2 groups = 40 ms). */
#define GSM_LINK_DL_MAX_LAG_GROUPS 2u
/* Fallback before a measured network RTT is available:60ms. */
#define GSM_LINK_DL_PLAYOUT_DELAY_GROUPS 3u
/* One GSM FR frame covers 160 samples at 8 kHz. */
#define GSM_LINK_FRAME_SAMPLES 160u

typedef enum GsmLinkFrameKind {
    GSM_LINK_FRAME_SPEECH = 0,
    GSM_LINK_FRAME_SID = 1,
    GSM_LINK_FRAME_ERASURE = 2,
    GSM_LINK_FRAME_NO_DATA = 3
} GsmLinkFrameKind;

/* A voice frame is identified by the sender's media timeline: sequence for
 * ordering across the relay, timestamp for local playout mapping, and kind
 * for SID/DTX/erasure handling.  No sender group or generation values are
 * carried: the consumer attaches local bearer tokens at playout. */
typedef struct GsmLinkVoiceFrame {
    uint64_t seq;
    uint64_t media_ts;
    uint8_t kind;
    uint8_t codec[GSM_TCH_FS_CODEC_BYTES];
} GsmLinkVoiceFrame;

typedef enum GsmLinkCtrlKind {
    GSM_LINK_CTRL_CALL_ORIGINATE = 1,
    GSM_LINK_CTRL_CALL_STATUS = 2,
    GSM_LINK_CTRL_CALL_CLEAR = 3,
    GSM_LINK_CTRL_SMS_SUBMIT = 4,
    GSM_LINK_CTRL_SMS_RESULT = 5,
    GSM_LINK_CTRL_PAGE = 6,
    GSM_LINK_CTRL_WAKE = 7,
    /* SMS_DELIVER (agent to harness only): a relay-fetched TPDU whose
     * payload is the raw DELIVER bytes and whose op_id echoes the
     * relay record op.  The harness answers with SMS_RESULT.  The
     * agent drops a harness-sourced DELIVER the way it drops PAGE. */
    GSM_LINK_CTRL_SMS_DELIVER = 8,
    /* CALL_END_ACK (agent to harness only): the agent processed a
     * harness-initiated CALL_CLEAR, dropped the call context and its
     * UL half, and quiesced DL production for the old call.  Empty
     * payload.  The harness answers with the consumer-side DL reset
     * (gsm_link_voice_reset_dl), which is then ordered strictly after
     * the agent's last delivery for the old call and before the next
     * call's first delivery.  The agent drops a harness-sourced
     * END_ACK the way it drops PAGE. */
    GSM_LINK_CTRL_CALL_END_ACK = 9
} GsmLinkCtrlKind;

typedef struct GsmLinkCtrlRecord {
    uint8_t kind;
    uint8_t op_id[GSM_LINK_OP_ID_BYTES];
    uint64_t session_generation;
    uint64_t machine_epoch;
    uint16_t payload_len;
    uint8_t payload[GSM_LINK_CTRL_PAYLOAD_MAX];
} GsmLinkCtrlRecord;

/* External call/SMS admission decision.  ADMIT proceeds with the legacy
 * adapter flow; REJECT fails the request with a distinct reason; DEFER
 * reports the request busy so a later answer can still admit it. */
typedef enum GsmLinkDecision {
    GSM_LINK_DECISION_ADMIT = 0,
    GSM_LINK_DECISION_REJECT = 1,
    GSM_LINK_DECISION_DEFER = 2
} GsmLinkDecision;

/* Remote progress and disconnect observation.  These notify the service of
 * locally OBSERVED handset progress; adapters remain the GSM state owners
 * and no notification injects signalling or reads private firmware state.
 * Answer policy is explicit: MANUAL waits for the receiving handset's real
 * CONNECT, while AUTO_KEEP answers locally (the legacy test behavior). */
typedef enum GsmLinkAnswerPolicy {
    GSM_LINK_ANSWER_AUTO_KEEP = 0,
    GSM_LINK_ANSWER_MANUAL = 1
} GsmLinkAnswerPolicy;

/* Internal disconnect attribution in the network-function perspective:
 * REMOTE_CLEAR means the observed handset drove clearing, LOCAL_CLEAR
 * means this side's network function did, TIMEOUT means the local
 * no-answer timer fired.  Anything else stays UNSPECIFIED for the service
 * to resolve.  This convention stays internal; the service boundary below
 * names the clearing endpoint and the origin explicitly. */
typedef enum GsmLinkDisconnectReason {
    GSM_LINK_DISC_UNSPECIFIED = 0,
    GSM_LINK_DISC_LOCAL_CLEAR = 1,
    GSM_LINK_DISC_REMOTE_CLEAR = 2,
    GSM_LINK_DISC_REJECTED = 3,
    GSM_LINK_DISC_TIMEOUT = 4,
    GSM_LINK_DISC_LINK_LOSS = 5,
    GSM_LINK_DISC_SERVER_REFUSED = 6
} GsmLinkDisconnectReason;

/* Clearing origin at the service boundary, carried separately from the
 * GSM CC cause.  HANDSET on this peer's leg means this peer's handset
 * hung up (the internal REMOTE_CLEAR); NETWORK means this side's network
 * function cleared; TIMEOUT means the local no-answer timer fired.
 * The GSM cause is the decoded CC cause (16/17/19) when the clearing
 * exchange carried one, else 0. */
typedef enum GsmLinkClearOrigin {
    GSM_LINK_CLEAR_ORIGIN_UNKNOWN = 0,
    GSM_LINK_CLEAR_ORIGIN_HANDSET = 1,
    GSM_LINK_CLEAR_ORIGIN_NETWORK = 2,
    GSM_LINK_CLEAR_ORIGIN_TIMEOUT = 4
} GsmLinkClearOrigin;

typedef struct GsmLinkServiceOps {
    GsmLinkDecision (*decide_mt_call)(void *ctx, const char *caller_number);
    GsmLinkDecision (*decide_mt_sms)(void *ctx, const char *sender,
                                     unsigned septet_count);
    void (*notify_mo_originate)(void *ctx, const char *destination);
    void (*notify_mt_alerting)(void *ctx);
    void (*notify_connected)(void *ctx);
    /* leg_is_mo names the clearing endpoint's leg on this peer (1 = MO,
     * 0 = MT); origin and gsm_cause are separate per above. */
    void (*notify_disconnected)(void *ctx, int leg_is_mo, int origin,
                               int gsm_cause);
    /* Remote network context ended; the local radio release may still be
     * in progress. Optional observer, distinct from its terminal radio edge. */
    void (*notify_network_clear)(void *ctx, int leg_is_mo, int origin,
                                int gsm_cause);
    GsmLinkAnswerPolicy answer_policy;
    void *ctx;
} GsmLinkServiceOps;

/* Split-cursor SPSC voice queue.  `write` is producer-owned, `read` is
 * consumer-owned; both advance monotonically and index with the mask. */
typedef struct GsmLinkVoiceQueue {
    GsmLinkVoiceFrame frames[GSM_LINK_VOICE_QUEUE];
    uint64_t write;
    uint64_t read;
    uint64_t dropped;
} GsmLinkVoiceQueue;

typedef struct GsmLinkCtrlQueue {
    GsmLinkCtrlRecord records[GSM_LINK_CTRL_QUEUE];
    uint64_t write;
    uint64_t read;
} GsmLinkCtrlQueue;

/* Media sync established at media enable: maps the sender timestamp onto
 * the local traffic-group timeline and fences one local bearer. */
typedef struct GsmLinkMediaSync {
    uint64_t sender_ts0;
    uint32_t local_group0;
    uint32_t config_epoch;
    uint32_t assignment_generation;
    uint8_t valid;
    uint8_t played;
} GsmLinkMediaSync;

typedef struct GsmLinkEndpoint {
    uint8_t enabled;
    uint8_t playout_delay_groups;
    uint8_t playout_base_delay_groups;
    uint8_t recommended_delay_groups; /* network producer, atomic publication */
    uint32_t playout_next_adjust_group; /* radio consumer only */
    GsmLinkVoiceQueue ul;
    GsmLinkVoiceQueue dl;
    GsmLinkCtrlQueue to_net;
    GsmLinkCtrlQueue from_net;
    GsmLinkSmsPort sms;
    GsmLinkMediaSync sync;
    uint64_t dl_stale;
    uint64_t dl_consumed;
    uint64_t dl_requests;
} GsmLinkEndpoint;

void gsm_link_endpoint_init(GsmLinkEndpoint *ep);
/* Transient reset: drops queued frames/records, RTT hint, stale counter
 * and media sync; preserves enabled, the configured fallback delay and
 * cumulative drop counters.  Requires quiescence (no concurrent queue access). */
void gsm_link_endpoint_reset(GsmLinkEndpoint *ep);
/* Enable changes require the same quiescence; the data path itself needs
 * none. */
void gsm_link_endpoint_set_enabled(GsmLinkEndpoint *ep, int enabled);
int gsm_link_endpoint_enabled(const GsmLinkEndpoint *ep);
/* Configure fallback under quiescence. Zero keeps immediate/raw playout
 * and disables adaptation. A live radio receiver starts at this fallback
 * until its network producer publishes a measured RTT recommendation.
 * The radio consumer exclusively owns the active delay and clock mapping. */
int gsm_link_endpoint_set_playout_delay(GsmLinkEndpoint *ep, unsigned groups);
/* Network producer publishes only a value hint. Zero RTT restores the
 * configured fallback. The radio consumer alone changes its playout clock.
 * Target: twice the measured relay RTT, rounded up to a20ms frame and
 * bounded to1..8 frames. A zero configured delay keeps raw peers immediate. */
void gsm_link_dl_recommend_rtt(GsmLinkEndpoint *ep, uint32_t rtt_ms);
/* Fix the sender-timeline to local-playout mapping for this bearer. */
void gsm_link_media_sync(GsmLinkEndpoint *ep, uint64_t sender_ts0,
                         uint32_t local_group0, uint32_t config_epoch,
                         uint32_t assignment_generation);

/* Production UL speech publication.  Called once per decoded TCH speech
 * frame at the decoder boundary with the sender timestamp derived from
 * the decoded traffic group.  Drops the frame when the endpoint is
 * disabled.  Never a second drain: the observer ring is untouched. */
void gsm_link_ul_publish(GsmLinkEndpoint *ep,
                         const GsmBtsTchFsUlFrame *frame);
/* Emulator-side UL take is not provided: the observer ring stays the sole
 * emulator drain.  Take pops the oldest frame for transmission. */
int gsm_link_ul_take(GsmLinkEndpoint *ep, GsmLinkVoiceFrame *frame);

/* Queued network DL source.  Called at the existing speech-frame source
 * selection for `group` with the live local bearer tokens.  Maps queued
 * sender timestamps onto the local timeline, fills codec (and kind) from
 * the oldest usable frame, discards stale frames, and returns nonzero on
 * use. The first consume anchors the oldest frame after the configured
 * playout delay. Live playout re-buffers exhausted late history and sheds
 * a full future backlog after a clock discontinuity; sparse DTX gaps keep
 * their timestamps. A bearer move purges and re-arms on the next arrival.
 * Returns zero when disabled, empty, or awaiting a future frame. */
int gsm_link_dl_consume(GsmLinkEndpoint *ep, uint32_t group,
                         uint32_t config_epoch,
                         uint32_t assignment_generation,
                         uint8_t codec[GSM_TCH_FS_CODEC_BYTES],
                         uint8_t *kind_out);
/* Frame-returning variant: identical mapping and consumption, but the
 * caller receives the raw wire metadata (sender sequence, sender
 * timestamp, kind) alongside the codec bytes.  Test clients use it to
 * validate media progression; the radio path uses the wrapper above. */
int gsm_link_dl_consume_frame(GsmLinkEndpoint *ep, uint32_t group,
                               uint32_t config_epoch,
                               uint32_t assignment_generation,
                               GsmLinkVoiceFrame *frame_out);
/* Network-side DL ingress (one bounded copy, drop-newest on full). */
int gsm_link_dl_deliver(GsmLinkEndpoint *ep, const GsmLinkVoiceFrame *frame);
/* Raw receive tap for a headless protocol peer with no playout clock.
 * Shares the DL consumer role with consume_frame: never use two consumers. */
int gsm_link_dl_take(GsmLinkEndpoint *ep, GsmLinkVoiceFrame *frame);
/* Voice-only reset at call end, split by queue owner (no thread may
 * reset the other side's consumer cursor, and the media sync is plain
 * state shared with the DL consumer).
 *
 * gsm_link_voice_reset_ul runs on the agent thread: it discards
 * unforwarded uplink speech by catching the agent-owned UL consumer
 * cursor up to the producer.  The emulator may concurrently publish
 * UL; all cursor traffic is atomic, and a transient depth misread is
 * advisory only (drop-newest on full).
 *
 * gsm_link_voice_reset_dl runs on the peer/emulator thread: it drops
 * unplayed downlink speech by catching the emulator-owned DL consumer
 * cursor up.  It deliberately leaves the media sync alone: a cleared
 * sync would disarm the bearer-move purge in gsm_link_dl_consume that
 * fences agent stragglers still in flight when a locally-initiated
 * clear is posted, so the next call re-anchors on its own first
 * frame either way.  Call it when the call end is observed on the
 * consumer side (from_net CLEAR / PAGE-withdrawn intake, or right
 * after posting a locally-initiated CLEAR) — strictly after the
 * agent's last delivery for the old call and before the next call's
 * first delivery, which the record order guarantees.
 *
 * Control queues are untouched.  Both require quiescence like the data
 * path itself needs none. */
void gsm_link_voice_reset_ul(GsmLinkEndpoint *ep);
void gsm_link_voice_reset_dl(GsmLinkEndpoint *ep);

/* Control transport.  Send reports backpressure (0) on a full queue and
 * never drops; receive pops the oldest record (0 when empty).  Take/deliver
 * are the network-side egress/ingress of the same queues. */
int gsm_link_ctrl_send(GsmLinkEndpoint *ep, const GsmLinkCtrlRecord *record);
int gsm_link_ctrl_recv(GsmLinkEndpoint *ep, GsmLinkCtrlRecord *record);
int gsm_link_ctrl_take(GsmLinkEndpoint *ep, GsmLinkCtrlRecord *record);
int gsm_link_ctrl_deliver(GsmLinkEndpoint *ep,
                          const GsmLinkCtrlRecord *record);

/* Introspection for tests and observability (queue occupancy, loss/late
 * counters).  Payload speech and SMS content are never exposed here. */
unsigned gsm_link_ul_depth(const GsmLinkEndpoint *ep);
unsigned gsm_link_ul_dropped(const GsmLinkEndpoint *ep);
unsigned gsm_link_dl_depth(const GsmLinkEndpoint *ep);
unsigned gsm_link_dl_dropped(const GsmLinkEndpoint *ep);
unsigned gsm_link_dl_stale(const GsmLinkEndpoint *ep);
unsigned gsm_link_dl_consumed(const GsmLinkEndpoint *ep);
unsigned gsm_link_dl_requests(const GsmLinkEndpoint *ep);

#endif /* GSM_LINK_ENDPOINT_H */
