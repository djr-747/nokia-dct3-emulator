#ifndef COBBA_CAPTURE_INTERNAL_H
#define COBBA_CAPTURE_INTERNAL_H

#include "mad2/cobba.h"

void rf_capture_block_transaction_reset(CobbaRadio *radio);
void rf_capture_pipeline_swap_previous(CobbaRadio *radio,
                                       CobbaHandset *handset);

#endif
