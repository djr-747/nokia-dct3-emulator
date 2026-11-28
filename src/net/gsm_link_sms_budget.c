#include "net/gsm_link_sms_budget.h"

int gsm_link_sms_budget_deadline(uint64_t sent_ms, uint64_t remaining_ms,
                                uint64_t now_ms, uint64_t *deadline_ms)
{
    uint64_t deadline;
    if (!deadline_ms || !remaining_ms || remaining_ms > GSM_LINK_SMS_BUDGET_MAX_MS ||
        now_ms < sent_ms || sent_ms > UINT64_MAX - remaining_ms) return 0;
    deadline = sent_ms + remaining_ms;
    if (now_ms >= deadline) return 0;
    *deadline_ms = deadline;
    return 1;
}
