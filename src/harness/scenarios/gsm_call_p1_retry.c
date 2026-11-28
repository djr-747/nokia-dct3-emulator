#include "harness/scenarios/gsm_call_adapter.h"

#include <string.h>

int gsm_call_p1_retry_page(GsmCallP1Adapter *a)
{
    GsmCallP1Adapter saved;

    /* Only a delivered page with no handset response is retryable.  Once
     * RACH, assignment, or any downlink is observed, the old transaction is
     * authoritative and a host retry must not replace it. */
    if (!a || !a->rf || !a->provisioned ||
        a->call.stage != GSM_CALL_RACH_IA ||
        a->mt_call.state != GSM_MT_CALL_READY || a->assigned ||
        a->got_agch || a->setup_queue_attempted || a->setup_queued ||
        a->sabm_seen || a->bts_ua_seen || a->connect_ack.pending ||
        a->release.pending || a->channel_release.pending ||
        a->release_ua.pending || a->sacch_stream_on ||
        !gsm_call_p1_rearm_ledgers_clear(a))
        return 0;

    saved = *a;

    /* Preserve observer cursors and caller identity while resetting just the
     * protocol transaction, then provision one fresh page. */
    memset(a, 0, sizeof *a);
    a->rf = saved.rf;
    gsm_call_init(&a->call);
    gsm_mt_call_init(&a->mt_call);
    a->next = saved.next;
    a->next_opaque = saved.next_opaque;
    a->last_sequence = saved.last_sequence;
    a->native_last_sequence = saved.native_last_sequence;
    a->next_tx_source_sequence = saved.next_tx_source_sequence;
    memcpy(a->imsi, saved.imsi, sizeof a->imsi);
    a->setup_info_len = saved.setup_info_len;
    memcpy(a->setup_info, saved.setup_info, sizeof a->setup_info);
    if (!gsm_call_p1_provision(a, a->imsi)) {
        /* Provisioning can fail after mutating the candidate FSM.  Keep the
         * live adapter usable for the caller's next observed attempt. */
        *a = saved;
        return 0;
    }
    return 1;
}
