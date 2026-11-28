#ifndef TEST_COBBA_UA_CAPTURE_INTERNAL_H
#define TEST_COBBA_UA_CAPTURE_INTERNAL_H

#include <stdint.h>
#include "mad2/cobba.h"
#include "gsm/l1/gsm_dl.h"
#include "gsm/radio/radio_api.h"

extern CobbaRfState g_test_rf_state;
extern const GsmRadioCaptureGeometry legacy_capture_geometry;

uint64_t test_cycle_for_s(uint64_t scheduled_qs);
CobbaRfBtsConfig canonical_bts(void);
void install_direct_assignment_for_tn(unsigned tn);
void install_direct_traffic_assignment(void);
void test_latch_at_air(uint64_t target_air_qs);
void queue_ua_at_tn(uint32_t uplink_fn, unsigned tn, GsmBtsUa *ua,
                    GsmUlBlock *decoded, int arm_phase_override);
unsigned assert_response_sample(CobbaRfOwner *owner, uint16_t sample,
                                uint32_t frame, uint8_t tn,
                                const int16_t wave[336][2]);

void cobba_ua_capture_setup_tests(void);
void cobba_ua_capture_bank_tests(void);
void cobba_ua_capture_assigned_retune_test(void);
void cobba_ua_capture_return_tests(void);
void cobba_ua_capture_block_phase_test(void);
void cobba_ua_capture_late_rearm_tests(void);
void cobba_ua_capture_idle_test(void);

#endif
