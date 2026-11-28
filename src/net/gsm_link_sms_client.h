/* Native durable SMS owner. No machine/DSP/firmware pointers or disk calls
 * enter emulator threads. This live object is excluded from snapshots. */
#ifndef GSM_LINK_SMS_CLIENT_H
#define GSM_LINK_SMS_CLIENT_H
#include "net/gsm_link_agent_sms.h"
#include "net/gsm_link_storage.h"
#include "gsm/bts/gsm_link_sms_port.h"
struct GsmLinkAgent;

typedef struct GsmLinkSmsClientMo {
    unsigned used, prepared, local_open, route_closed, published, air_done;
    unsigned result, wanted_result, want_close, wire_started; /* 0 unknown, 1 accepted, 2 rejected, 3 uncertain. */
    unsigned memory_available; /* Durable operation kind, retained across recovery. */
    char local_id[33], op_id[33], tpdu_b64[432], reason[32];
    uint64_t epoch, retry_ms, replay_deadline_ms;
} GsmLinkSmsClientMo;

typedef struct GsmLinkSmsClientMt {
    unsigned used, prepared, authorized, published, local_open, air_done, result_stored, confirmed, parked;
    GsmLinkWireSmsOutcome outcome, server_state;
    unsigned rp_cause;
    char message_id[33], attempt_id[33], tpdu_b64[432];
    uint64_t epoch, deadline_ms, retry_ms;
} GsmLinkSmsClientMt;

typedef struct GsmLinkSmsClient {
    GsmLinkStorage storage;
    unsigned failed;
    uint64_t epoch, now_ms, session;
    GsmLinkSmsClientMo mo;
    GsmLinkSmsClientMt mt;
    /* One storage job preserves deterministic commit ordering. Disk stalls
     * backpressure only SMS; voice/control remain independently admitted. */
    unsigned job_kind;
    uint64_t job_id, job_retry_ms, job_sent_ms;
    unsigned mo_scan_done, mt_scan_done;
    char mo_cursor[33], mt_cursor[33];
    uint64_t rescan_ms;
    unsigned fetch_pending;
    char fetch_id[33];
    uint64_t fetch_sent_ms, fetch_retry_ms;
    /* Retained reliable input; the sink returns zero without side effects
     * when full. This queue has one producer/consumer: the network owner. */
    GsmLinkWireMsg incoming[4];
    unsigned incoming_head, incoming_count;
    struct {
        uint64_t mo_submitted, mo_accepted, mt_published, mt_acked;
        uint64_t stale, invalid, storage_retry, parked_outcome;
    } counters;
} GsmLinkSmsClient;

/* Lifecycle only. Zero-initialize; cfg must select client mode and the
 * authenticated immutable device identity. Start never waits for SQLite. */
int gsm_link_sms_client_start(GsmLinkSmsClient *, const GsmLinkStorageConfig *, uint64_t epoch);
void gsm_link_sms_client_stop(GsmLinkSmsClient *);
GsmLinkAgentSmsSink gsm_link_sms_client_sink(GsmLinkSmsClient *);
/* Network owner only, bounded. Clocks are native monotonic milliseconds. */
void gsm_link_sms_client_poll(GsmLinkSmsClient *, struct GsmLinkAgent *, GsmLinkSmsPort *, uint64_t now_ms);
#endif
