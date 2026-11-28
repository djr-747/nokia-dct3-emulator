/* Internet handset-link network agent (client side).
 *
 * The worker owns sockets, TLS/QUIC state, protocol parsing, reconnect
 * timers and packet ordering (,
 * "Process and thread ownership").  It holds no writable machine, DSP or
 * firmware-memory pointer: the only emulator touchpoint is the
 * GsmLinkEndpoint passed into each call, and only through its network-side
 * egress/ingress functions (take/deliver).  Time and entropy arrive from
 * the transport, so the agent performs no syscall, allocation, or logging
 * on any path; observability is a fixed counter block.
 *
 * Disabled networking means no agent instance exists: no sockets are
 * opened and no worker runs.  A transport reporting down parks the agent
 * in DOWN (the active call is cleared locally once, queues are left for
 * the owner, nothing reconnects by itself).
 *
 * The agent is stepped by the composition owner at existing control
 * boundaries (never per MCU instruction or DSP tick).  Each step does
 * bounded work: at most GsmLinkAgentStep caps below per queue.
 *
 * from_net record contract (network -> emulator), consumed by the live peer:
 * - CALL_STATUS: payload[0] = milestone bit (GSM_LINK_NOTIFY_ALERTING or
 *   GSM_LINK_NOTIFY_CONNECTED, see gsm_live_peer.h), payload[1] = leg
 *   (0 = MO echo on a locally originated leg, 1 = MT offer/update),
 *   len 2. op_id echoes the wire operation; generations pass through.
 * - CALL_CLEAR: payload[0] = GsmLinkClearOrigin, payload[1] = GSM cause
 *   (via gsm_link_wire_cause_to_local), payload[2] = leg_is_mo
 *   (mirrors the service notify_disconnected shape), len 3. Locally
 *   synthesized clears (link loss, shutdown) carry zero op_id.
 * - CALL_ORIGINATE never appears on from_net (single active call per
 *   extension; the agent binds answers to its one call context).
 * - PAGE: payload[0] = 1 (incoming voice call offer) or 0 (withdrawn by
 *   PAGE_CANCEL; terminal), payload[1..16] = request_id (16 binary
 *   bytes), len 17. The wire call_id stays in agent context; the
 *   emulator answers with to_net STATUS/CLEAR, which the agent binds to
 *   the pending offer. WAKE_* / SUSPEND_* are never produced: sleep/wake
 *   is not implemented in this work piece.
 * - SMS_SUBMIT/SMS_RESULT on to_net are answered with from_net
 *   SMS_RESULT payload[0] = 0 (failed): routed SMS is not implemented
 *   and the `sms` capability is never advertised. Server SMS_* shapes
 *   are answered on the wire with ERROR/unsupported.
 * - to_net PAGE/WAKE records have no producer yet and are dropped with
 *   a counter (they become the PAGE_CANCEL path when sleep/wake lands).
 *
 * Datagram path: UL frames are taken, packed with the active call's
 * media epoch/call_id/session and a per-call sequence from a random
 * start, and sent (at most 100/s per direction; excess drops locally
 * and counts). Frames more than 40 ms behind the newest taken timestamp
 * are discarded before transmission. DL datagrams are validated
 * (version/kind/direction/call/media epoch/exact length, 32-packet
 * replay window, adopted-then-stable peer media epoch and sender
 * session per call) and delivered; anything else drops with a counter
 * before it can reach a radio source.
 *
 * Generation fencing (§6): an inbound envelope older than the adopted
 * session is stale and dropped; a newer one re-fences (the connection
 * state is replaced and live calls end). Unknown or closed call_ids
 * drop silently; duplicates are harmless.
 */
#ifndef GSM_LINK_AGENT_H
#define GSM_LINK_AGENT_H

#include <stddef.h>
#include <stdint.h>

#include "net/gsm_link_wire.h"
#include "net/gsm_link_agent_sms.h"
#include "net/gsm_link_status.h"
#include "gsm/bts/gsm_link_endpoint.h"

#ifdef __cplusplus
extern "C" {
#endif

struct GsmLinkEndpoint;

/* Bounded work per step call. */
#define GSM_LINK_AGENT_STEP_CTRL 8u
#define GSM_LINK_AGENT_STEP_VOICE 8u
/* Outbound reliable staging: two max-size records (length + JSON). */
#define GSM_LINK_AGENT_OUT_MAX (2u * (GSM_LINK_WIRE_MAX_RECORD + 4u))
/* Inbound reassembly: same bound; longer prefixes are a framing error. */
#define GSM_LINK_AGENT_IN_MAX (2u * (GSM_LINK_WIRE_MAX_RECORD + 4u))
/* Presence must precede QUIC's 30-second idle deadline even with WAN jitter
 * or a delayed worker poll. The application lease remains 90 seconds. */
#define GSM_LINK_AGENT_HEARTBEAT_MS 10000u
/* Bounded MT poll cadence while READY: the agent FETCHes only when it
 * holds no unacked outbound DELIVER. */
#define GSM_LINK_AGENT_SMS_FETCH_MS 2000u
/* Recent-op rings for SMS correlation (fetch echoes are dropped;
 * submit ops route server ERRORs back to the harness). */
#define GSM_LINK_AGENT_SMS_FETCH_OPS 4u
#define GSM_LINK_AGENT_SMS_SUBMIT_OPS 8u
#define GSM_LINK_AGENT_LEASE_MS 90000u
/* Media: at most 100 datagrams/second per direction; 40 ms TX staleness
 * in 8 kHz timestamp units. */
#define GSM_LINK_AGENT_DATAGRAM_RATE_MAX 100u
#define GSM_LINK_AGENT_TX_STALE_TICKS 320u
/* 32-packet replay window (§6). */
#define GSM_LINK_AGENT_REPLAY_WINDOW 32u

/* Transport owned by the worker (sockets in production, scripted memory
 * in the loopback fixture, QUIC driver later).  send() returns bytes
 * accepted and may be partial or zero (blocked); stream is 0 (control)
 * or 4 (SMS; unused in this piece, always refused by policy).
 * random_bytes must fill len bytes (fixture: seeded PRNG; production:
 * OS CSPRNG). */
typedef struct GsmLinkTransportOps {
    void *ctx;
    unsigned (*send)(void *ctx, unsigned stream, const uint8_t *bytes,
                     unsigned len);
    int (*send_datagram)(void *ctx, const uint8_t *bytes, unsigned len);
    int (*is_up)(void *ctx);
    void (*close)(void *ctx);
    void (*random_bytes)(void *ctx, uint8_t *out, unsigned len);
} GsmLinkTransportOps;

/* Owner-supplied identity.  Credentials never leave this struct except
 * inside the AUTH proof; they are zeroed by shutdown and never logged. */
typedef struct GsmLinkAgentConfig {
    GsmLinkTransportOps transport;
    char device_id[129];
    char credential_id[129];
    uint8_t device_secret[32];
    char invitation[257];
    uint64_t machine_epoch;
    /* In-memory SMS reference for deterministic protocol fixtures only.
     * Production requires the durable journal/controller binding. */
    int volatile_sms_fixture;
    GsmLinkAgentSmsSink sms;
} GsmLinkAgentConfig;

/* Machine-readable observability.  Payload speech and SMS content,
 * credentials and tokens never appear here. */
typedef struct GsmLinkAgentCounters {
    uint64_t tx_records;
    uint64_t rx_records;
    uint64_t rx_stale_dropped;
    uint64_t rx_malformed_dropped;
    uint64_t rx_unknown_call_dropped;
    uint64_t tx_datagrams;
    uint64_t tx_staging_dropped;
    uint64_t rx_datagrams;
    uint64_t tx_datagram_dropped_rate;
    uint64_t tx_datagram_dropped_stale;
    uint64_t tx_datagram_dropped_blocked;
    uint64_t rx_datagram_dropped;
    uint64_t rx_datagram_replay_dropped;
    uint64_t ctrl_backpressure;
    uint64_t ctrl_unsupported;
    uint64_t sms_refused;
    uint64_t sms_fetch_polls;
    uint64_t sms_dropped;
    uint64_t reconnects;
    uint64_t heartbeat_sent;
} GsmLinkAgentCounters;

/* Fixed-size agent; the owner allocates it (static or composition
 * storage).  No field is a machine/DSP/firmware pointer. */
typedef struct GsmLinkAgent {
    GsmLinkAgentConfig config;
    GsmLinkAgentPhase phase;
    int local_ready;
    int transport_was_up;
    int clear_reported;
    int registered_once;
    uint64_t session_generation;
    /* Presentation only: retain the last authenticated relay assignment
     * across transport loss. No call/SMS progression reads this value. */
    char assigned_extension[GSM_LINK_EXTENSION_CAPACITY];
    /* Original generation retained until the old transport's teardown is
     * queued. Consecutive registration publications keep the first value. */
    uint64_t retiring_epoch;
    int have_session;
    uint64_t last_heartbeat_ms;
    uint64_t now_ms;
    /* Reliable stream reassembly + staging. */
    uint8_t in_buf[GSM_LINK_AGENT_IN_MAX];
    unsigned in_len;
    uint8_t out_buf[GSM_LINK_AGENT_OUT_MAX];
    unsigned out_len;
    int sig_have;
    int sig_up;
    /* Validated inbound datagrams awaiting endpoint delivery (ring;
     * full drops the oldest with a counter). */
    uint8_t dg_buf[8][GSM_LINK_WIRE_DATAGRAM_MAX];
    unsigned dg_len[8];
    unsigned dg_head;
    unsigned dg_tail;
    /* Single active call (spec: one per extension). */
    int call_active;
    int call_is_mo;
    uint8_t call_id_bin[16];
    char call_id_hex[33];
    uint32_t media_epoch;
    uint32_t seq_next;
    uint64_t ul_newest_ts;
    int ul_have_ts;
    uint64_t dl_highest_seq;
    uint32_t dl_seen_mask;
    int dl_have_seq;
    uint64_t dl_peer_session;
    int dl_have_peer;
    /* The peer's media epoch, adopted from the first downlink
     * datagram and pinned after (mirrors dl_peer_session): the two
     * legs mint their own epochs, so the receiver cannot expect its
     * own transmit epoch back. */
    uint32_t dl_peer_epoch;
    int dl_have_peer_epoch;
    uint64_t datagram_window_start_ms;
    unsigned datagram_window_count;
    /* Pending MT page offer. */
    int have_page;
    uint8_t page_request_bin[16];
    char page_call_hex[33];
    uint64_t page_expiry_ms;
    /* Pending AUTH op_id (fatal if the server ERRORs it) and pending MO
     * originate op_id (call-scoped ERROR correlation). */
    char pending_auth_op[33];
    char pending_orig_op[33];
    int have_orig_op;
    /* Server-granted capabilities (WELCOME).  SMS machinery stays
     * inert unless the server grants SMS: the code paths exist and
     * are fixture-tested, but the client does not advertise the
     * capability until genuine handset delivery and durable relay
     * acceptance land. */
    unsigned granted_caps, offered_caps;
    GsmLinkAgentSmsStream sms_stream;
    /* SMS routing: FETCH cursor plus poll pacing; unacked records the
     * outstanding DELIVER the FETCH pump must wait for.  The op rings
     * correlate server traffic back to its source: FETCH echoes are
     * dropped, SUBMIT ops route server ERRORs to the harness. */
    uint64_t sms_fetch_cursor;
    uint64_t sms_last_fetch_ms;
    int sms_have_unacked;
    uint8_t sms_unacked_op[16];
    char sms_fetch_op[GSM_LINK_AGENT_SMS_FETCH_OPS][33];
    unsigned sms_fetch_op_head;
    char sms_submit_op[GSM_LINK_AGENT_SMS_SUBMIT_OPS][33];
    unsigned sms_submit_op_head;
    int register_sent;
    /* Quiescence handshake for locally-initiated clears: set when a
     * to_net CALL_CLEAR drops the context; the step emits END_ACK
     * once no from_net record is held.  Cleared with the session. */
    int need_end_ack;
    /* Pending from_net record when the queue is full (head-of-line). */
    int have_pending_net;
    uint8_t pending_net_kind;
    uint8_t pending_net_op[16];
    uint64_t pending_net_session;
    uint64_t pending_net_epoch;
    uint8_t pending_net_payload[GSM_LINK_CTRL_PAYLOAD_MAX];
    unsigned pending_net_len;
    GsmLinkAgentCounters counters;
} GsmLinkAgent;

void gsm_link_agent_init(GsmLinkAgent *agent,
                         const GsmLinkAgentConfig *config);
/* Zero credentials and reset to DOWN.  Requires the same quiescence as
 * the endpoint (no concurrent step/inject on this agent). */
void gsm_link_agent_shutdown(GsmLinkAgent *agent);
/* Owner-observed registration state at a control boundary.  Transitions
 * to ready emit REGISTER; transitions away stop heartbeats (the server
 * lease lapses; no explicit unregister in this piece). */
void gsm_link_agent_set_registration(GsmLinkAgent *agent, int ready,
                                     uint64_t machine_epoch);
/* One bounded step: transport state, to_net drain, inbound dispatch,
 * UL take/pack/send, heartbeat, outbound flush.  now_ms is host
 * monotonic milliseconds (fixture: virtual time). */
void gsm_link_agent_step(GsmLinkAgent *agent, struct GsmLinkEndpoint *ep,
                         uint64_t now_ms);
/* Inbound control bytes (stream 0). SMS stream 4 uses the separate bounded
 * all-or-none gsm_link_agent_sms_inject admission API. Control parsing
 * happens in step.  Oversize prefixes fail the connection's framing
 * (counted) and resync at the next step. */
void gsm_link_agent_inject(GsmLinkAgent *agent, unsigned stream,
                           const uint8_t *bytes, unsigned len);
void gsm_link_agent_inject_datagram(GsmLinkAgent *agent,
                                    const uint8_t *bytes, unsigned len);
void gsm_link_agent_transport_changed(GsmLinkAgent *agent, int up);

GsmLinkAgentPhase gsm_link_agent_phase(const GsmLinkAgent *agent);
const GsmLinkAgentCounters *gsm_link_agent_counters(
    const GsmLinkAgent *agent);

#ifdef __cplusplus
}
#endif

#endif /* GSM_LINK_AGENT_H */
