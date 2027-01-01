#ifndef TEST_COBBA_RACH_SOURCE_WINDOWS_H
#define TEST_COBBA_RACH_SOURCE_WINDOWS_H

#include <stdint.h>

#include "mad2/cobba.h"

extern const uint16_t test_cobba_rach_native_p27_rach17[15];
extern const uint16_t test_cobba_rach_native_p27_normal[15];
extern const uint16_t test_cobba_rach_live_nse5_p27_rach10[15];
extern const uint16_t test_cobba_rach_live_nse5_p27_rach11[15];
extern const uint16_t test_cobba_rach_live_6150_p27_rach06[15];
extern const uint16_t test_cobba_rach_live_3210_p27_rach09[15];
extern const uint16_t test_cobba_rach_live_6190_p27_rach00[15];
extern const uint16_t test_cobba_rach_live_6190_p27_reject[7][15];

void test_cobba_rach_native_publish_lanes(CobbaRfState *state);
uint32_t test_cobba_rach_assert_sabm_link(CobbaRfState *state,
                                          const GsmBtsRxAssignment *grant);
CobbaRfTxTiming test_cobba_rach_native_timing(uint64_t now_cycle,
                                              uint32_t frame);
CobbaRfBtsConfig test_cobba_rach_canonical_bts(void);

void test_cobba_rach_grant_lifetime(const CobbaRfState *source, int established);
void test_cobba_rach_assert_agch_source_window(CobbaRfState *state,
                                               uint32_t first_fn,
                                               int history,
                                               int legacy_origin);
void test_cobba_rach_assert_page_source_window(CobbaRfState *state,
                                               const GsmBtsPage *page);

#endif
