#include "gsm/l3/gsm_sms_loopback.h"

#include <assert.h>
#include <stdint.h>
#include <string.h>

static void assert_unchanged(const GsmSmsLoopback *before,
                             const GsmSmsLoopback *after)
{
    assert(!memcmp(before, after, sizeof *before));
}

int main(void)
{
    GsmSmsLoopback loopback, before;

    /* Nonzero delay is required, and frame-to-quarter-symbol conversion must
     * not wrap.  UINT64_MAX is deliberately rejected before mutation. */
    assert(!gsm_sms_loopback_init(&loopback, 0u));
    assert(!gsm_sms_loopback_init(&loopback, UINT64_MAX));
    assert(gsm_sms_loopback_init(&loopback, 3u));
    assert(loopback.state == GSM_SMS_LOOPBACK_WAIT_MO_IDLE);
    assert(loopback.delay_qs == UINT64_C(15000));
    assert(!gsm_sms_loopback_done(&loopback));
    assert(!strcmp(gsm_sms_loopback_state_name(loopback.state),
                   "wait-mo-idle"));

    /* A merely zero-initialized object is not an initialized coordinator. */
    memset(&before, 0, sizeof before);
    loopback = before;
    assert(!gsm_sms_loopback_commit_mo_idle(&loopback, 1u, 7u, 11u, 13u));
    assert_unchanged(&before, &loopback);
    assert(gsm_sms_loopback_init(&loopback, 3u));

    /* Out-of-order and zero-tuple commits are observational. */
    before = loopback;
    assert(!gsm_sms_loopback_commit_mt_arm(&loopback, 15000u));
    assert_unchanged(&before, &loopback);
    assert(!gsm_sms_loopback_commit_mo_idle(&loopback, 1u, 0u, 2u, 3u));
    assert_unchanged(&before, &loopback);

    /* A due-time overflow is rejected without recording a partial MO tuple. */
    assert(!gsm_sms_loopback_commit_mo_idle(&loopback, UINT64_MAX - 14999u,
                                            7u, 11u, 13u));
    assert_unchanged(&before, &loopback);

    assert(gsm_sms_loopback_commit_mo_idle(&loopback, 1000u, 7u, 11u, 13u));
    assert(loopback.state == GSM_SMS_LOOPBACK_WAIT_DELAY);
    assert(loopback.due_qs == 16000u);
    before = loopback;
    assert(!gsm_sms_loopback_arm_ready(&before, 15999u));
    assert_unchanged(&before, &loopback);
    assert(!gsm_sms_loopback_commit_mt_arm(&loopback, 15999u));
    assert_unchanged(&before, &loopback);
    assert(gsm_sms_loopback_arm_ready(&loopback, 16000u));
    assert(gsm_sms_loopback_commit_mt_arm(&loopback, 16000u));
    assert(loopback.state == GSM_SMS_LOOPBACK_WAIT_MT_ASSIGNMENT);

    /* Assignment and native epochs must both advance; BTS config is stable. */
    before = loopback;
    assert(!gsm_sms_loopback_commit_mt_assignment(&loopback, 7u, 11u, 14u));
    assert_unchanged(&before, &loopback); /* equal assignment */
    assert(!gsm_sms_loopback_commit_mt_assignment(&loopback, 8u, 11u, 13u));
    assert_unchanged(&before, &loopback); /* equal native */
    assert(!gsm_sms_loopback_commit_mt_assignment(&loopback, 6u, 11u, 14u));
    assert_unchanged(&before, &loopback); /* regressing assignment */
    assert(!gsm_sms_loopback_commit_mt_assignment(&loopback, 8u, 12u, 14u));
    assert_unchanged(&before, &loopback); /* changed config */
    assert(!gsm_sms_loopback_commit_mt_assignment(&loopback, 8u, 11u, 12u));
    assert_unchanged(&before, &loopback); /* regressing native */
    assert(gsm_sms_loopback_commit_mt_assignment(&loopback, 8u, 11u, 14u));
    assert(loopback.state == GSM_SMS_LOOPBACK_WAIT_MT_IDLE);

    /* Idle requires the exact admitted MT tuple and is also one-shot. */
    before = loopback;
    assert(!gsm_sms_loopback_commit_mt_idle(&loopback, 8u, 11u, 13u));
    assert_unchanged(&before, &loopback);
    assert(!gsm_sms_loopback_commit_mt_idle(&loopback, 9u, 11u, 14u));
    assert_unchanged(&before, &loopback);
    assert(gsm_sms_loopback_commit_mt_idle(&loopback, 8u, 11u, 14u));
    assert(gsm_sms_loopback_done(&loopback));
    assert(loopback.state == GSM_SMS_LOOPBACK_COMPLETE);
    before = loopback;
    assert(!gsm_sms_loopback_commit_mt_idle(&loopback, 8u, 11u, 14u));
    assert_unchanged(&before, &loopback);
    assert(!strcmp(gsm_sms_loopback_state_name(loopback.state), "complete"));
    assert(!strcmp(gsm_sms_loopback_state_name((GsmSmsLoopbackState)99),
                   "invalid"));
    return 0;
}
