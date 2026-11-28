#include "gsm/l3/gsm_sms_loopback.h"

#include <limits.h>
#include <string.h>

static int tuple_nonzero(uint64_t master_qs, uint32_t assignment_generation,
                         uint32_t config_epoch, uint32_t native_config_epoch)
{
    return master_qs != 0u && assignment_generation != 0u &&
           config_epoch != 0u && native_config_epoch != 0u;
}

int gsm_sms_loopback_init(GsmSmsLoopback *loopback, uint64_t delay_frames)
{
    GsmSmsLoopback fresh;

    if (!loopback || delay_frames == 0u ||
        delay_frames > UINT64_MAX / GSM_SMS_LOOPBACK_QS_PER_FRAME)
        return 0;
    memset(&fresh, 0, sizeof fresh);
    fresh.state = GSM_SMS_LOOPBACK_WAIT_MO_IDLE;
    fresh.delay_frames = delay_frames;
    fresh.delay_qs = delay_frames * GSM_SMS_LOOPBACK_QS_PER_FRAME;
    *loopback = fresh;
    return 1;
}

const char *gsm_sms_loopback_state_name(GsmSmsLoopbackState state)
{
    static const char *const names[] = {
        "wait-mo-idle", "wait-delay", "wait-mt-assignment",
        "wait-mt-idle", "complete"
    };
    return (unsigned)state < sizeof names / sizeof names[0] ? names[state]
                                                            : "invalid";
}

int gsm_sms_loopback_done(const GsmSmsLoopback *loopback)
{
    return loopback && loopback->state == GSM_SMS_LOOPBACK_COMPLETE;
}

int gsm_sms_loopback_commit_mo_idle(GsmSmsLoopback *loopback,
                                    uint64_t master_qs,
                                    uint32_t assignment_generation,
                                    uint32_t config_epoch,
                                    uint32_t native_config_epoch)
{
    uint64_t due;

    if (!loopback || loopback->state != GSM_SMS_LOOPBACK_WAIT_MO_IDLE ||
        loopback->delay_frames == 0u || loopback->delay_qs == 0u ||
        !tuple_nonzero(master_qs, assignment_generation, config_epoch,
                       native_config_epoch) ||
        master_qs > UINT64_MAX - loopback->delay_qs)
        return 0;
    due = master_qs + loopback->delay_qs;
    loopback->mo_master_qs = master_qs;
    loopback->mo_assignment_generation = assignment_generation;
    loopback->mo_config_epoch = config_epoch;
    loopback->mo_native_config_epoch = native_config_epoch;
    loopback->due_qs = due;
    loopback->state = GSM_SMS_LOOPBACK_WAIT_DELAY;
    return 1;
}

int gsm_sms_loopback_arm_ready(const GsmSmsLoopback *loopback,
                               uint64_t now_qs)
{
    return loopback && loopback->state == GSM_SMS_LOOPBACK_WAIT_DELAY &&
           now_qs >= loopback->due_qs;
}

int gsm_sms_loopback_commit_mt_arm(GsmSmsLoopback *loopback,
                                   uint64_t now_qs)
{
    if (!gsm_sms_loopback_arm_ready(loopback, now_qs))
        return 0;
    loopback->mt_arm_qs = now_qs;
    loopback->state = GSM_SMS_LOOPBACK_WAIT_MT_ASSIGNMENT;
    return 1;
}

int gsm_sms_loopback_commit_mt_assignment(GsmSmsLoopback *loopback,
                                          uint32_t assignment_generation,
                                          uint32_t config_epoch,
                                          uint32_t native_config_epoch)
{
    if (!loopback || loopback->state != GSM_SMS_LOOPBACK_WAIT_MT_ASSIGNMENT ||
        assignment_generation == 0u || config_epoch == 0u ||
        native_config_epoch == 0u ||
        assignment_generation <= loopback->mo_assignment_generation ||
        native_config_epoch <= loopback->mo_native_config_epoch ||
        config_epoch != loopback->mo_config_epoch)
        return 0;
    loopback->mt_assignment_generation = assignment_generation;
    loopback->mt_config_epoch = config_epoch;
    loopback->mt_native_config_epoch = native_config_epoch;
    loopback->state = GSM_SMS_LOOPBACK_WAIT_MT_IDLE;
    return 1;
}

int gsm_sms_loopback_commit_mt_idle(GsmSmsLoopback *loopback,
                                    uint32_t assignment_generation,
                                    uint32_t config_epoch,
                                    uint32_t native_config_epoch)
{
    if (!loopback || loopback->state != GSM_SMS_LOOPBACK_WAIT_MT_IDLE ||
        assignment_generation != loopback->mt_assignment_generation ||
        config_epoch != loopback->mt_config_epoch ||
        native_config_epoch != loopback->mt_native_config_epoch)
        return 0;
    loopback->state = GSM_SMS_LOOPBACK_COMPLETE;
    return 1;
}
