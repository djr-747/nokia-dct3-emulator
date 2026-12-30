/* Native C54x scheduler boundary: intentionally exposes no hardware layout. */
#pragma once

#include "dsp/host/dsp_services.h"

#include <stdbool.h>

/* Exclusive bound for a clock-only early or established-call window. */
uint64_t c54x_native_quiet_until(void *ctx, const DspTickServices *svc,
                                 uint64_t now);
bool c54x_native_quiet_apply(void *ctx, const DspTickServices *svc);
void c54x_native_tick_fast(void *ctx, const DspTickServices *svc);

/* A true ports_clear requires a port deadline strictly beyond this
 * stamp. Instructions in the grant can still rearm a port. */
void dsp54_bridge_tick_grant(void *ctx, const DspTickServices *svc, bool ports_clear);

/* Cold-loader uploads only. The main side classifies the bus transaction
 * and the current DSP owner applies it between native ticks. */
int c54x_resident_send_payload(void *ctx, uint32_t address, int size);
int c54x_resident_receive_payload(void *ctx, uint32_t address, int size, uint32_t *out);
int c54x_cold_upload_payload(void *ctx, uint32_t address, int size);
void c54x_apply_upload_payload(void *ctx, uint32_t address, int size,
                               uint32_t value);

/* Sample only while parked. A cold grant must finish core binding. */
bool c54x_core_bound(const void *ctx);
