#ifndef TEST_COBBA_TX_TCH_FILL_H
#define TEST_COBBA_TX_TCH_FILL_H

#include "mad2/cobba.h"
#include "gsm/radio/radio_ports.h"

extern CobbaRfState g_test_rf_state;
CobbaRfTxReceiverState configure_traffic_receiver(void);
void configure_distinct_tch_identity(GsmBtsRxAssignment *assignment,
                                      CobbaRfTxReceiverState *receiver);
void assert_tch_frame_echo_delivery(const GsmBtsTchFsUlFrame *frame,
                                     const GsmBtsRxAssignment *assignment,
                                     const uint8_t codec[GSM_TCH_FS_CODEC_BYTES]);
void run_cobba_tx_tchfill_tests(void);

#endif
