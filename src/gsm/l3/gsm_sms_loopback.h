/* Pure coordinator for an MO-SMS -> self-addressed MT-SMS loopback. */
#ifndef MAD2_GSM_SMS_LOOPBACK_H
#define MAD2_GSM_SMS_LOOPBACK_H

#include <stdint.h>

/* One GSM frame is 5000 quarter-symbols in the native timing model. */
#define GSM_SMS_LOOPBACK_QS_PER_FRAME UINT64_C(5000)

typedef enum {
    GSM_SMS_LOOPBACK_WAIT_MO_IDLE = 0,
    GSM_SMS_LOOPBACK_WAIT_DELAY,
    GSM_SMS_LOOPBACK_WAIT_MT_ASSIGNMENT,
    GSM_SMS_LOOPBACK_WAIT_MT_IDLE,
    GSM_SMS_LOOPBACK_COMPLETE
} GsmSmsLoopbackState;

typedef struct GsmSmsLoopback {
    GsmSmsLoopbackState state;
    uint64_t delay_frames;
    uint64_t delay_qs;
    uint64_t due_qs;
    uint64_t mo_master_qs;
    uint32_t mo_assignment_generation;
    uint32_t mo_config_epoch;
    uint32_t mo_native_config_epoch;
    uint64_t mt_arm_qs;
    uint32_t mt_assignment_generation;
    uint32_t mt_config_epoch;
    uint32_t mt_native_config_epoch;
} GsmSmsLoopback;

/* Return non-zero on success.  The object is unchanged on rejection. */
int gsm_sms_loopback_init(GsmSmsLoopback *loopback, uint64_t delay_frames);

const char *gsm_sms_loopback_state_name(GsmSmsLoopbackState state);
int gsm_sms_loopback_done(const GsmSmsLoopback *loopback);

/* Record the completed MO leg and arm the inter-transaction delay. */
int gsm_sms_loopback_commit_mo_idle(GsmSmsLoopback *loopback,
                                    uint64_t master_qs,
                                    uint32_t assignment_generation,
                                    uint32_t config_epoch,
                                    uint32_t native_config_epoch);

/* Observational readiness query; it never changes loopback state. */
int gsm_sms_loopback_arm_ready(const GsmSmsLoopback *loopback,
                               uint64_t now_qs);

/* Cross the delay boundary and begin waiting for a fresh MT assignment. */
int gsm_sms_loopback_commit_mt_arm(GsmSmsLoopback *loopback,
                                   uint64_t now_qs);

/* Accept only a strictly newer assignment/native epoch on the same BTS
 * configuration epoch as the MO leg. */
int gsm_sms_loopback_commit_mt_assignment(GsmSmsLoopback *loopback,
                                          uint32_t assignment_generation,
                                          uint32_t config_epoch,
                                          uint32_t native_config_epoch);

/* Complete only when the MT idle tuple is exactly the admitted assignment. */
int gsm_sms_loopback_commit_mt_idle(GsmSmsLoopback *loopback,
                                    uint32_t assignment_generation,
                                    uint32_t config_epoch,
                                    uint32_t native_config_epoch);

#endif
