#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include "net/gsm_link_sms_budget.h"

int main(void)
{
    uint64_t deadline = 42u;
    /* The relay calculates 60 s remaining after receiving a request. All
     * client/transport/storage/reply delay spends the same original budget. */
    assert(gsm_link_sms_budget_deadline(1000u, 60000u, 2000u, &deadline));
    assert(deadline == 61000u);
    assert(gsm_link_sms_budget_deadline(1000u, 60000u, 60999u, &deadline));
    assert(deadline == 61000u);
    assert(!gsm_link_sms_budget_deadline(1000u, 60000u, 61000u, &deadline));
    assert(deadline == 61000u);
    assert(!gsm_link_sms_budget_deadline(1000u, 60000u, 999u, &deadline));
    assert(!gsm_link_sms_budget_deadline(UINT64_MAX - 10u, 20u, UINT64_MAX - 1u, &deadline));
    assert(!gsm_link_sms_budget_deadline(0u, 0u, 0u, &deadline));
    assert(!gsm_link_sms_budget_deadline(0u, GSM_LINK_SMS_BUDGET_MAX_MS + 1u, 0u, &deadline));
    assert(!gsm_link_sms_budget_deadline(1u, 1u, 1u, NULL));
    assert(gsm_link_sms_budget_deadline(0u, 1u, 0u, &deadline) && deadline == 1u);
    assert(gsm_link_sms_budget_deadline(1000u, GSM_LINK_SMS_BUDGET_MAX_MS, 1001u, &deadline));
    assert(deadline == 1000u + GSM_LINK_SMS_BUDGET_MAX_MS);
    puts("SMS validity: whole round trip charged, exact expiry, overflow/backwards time fail closed");
    return 0;
}
