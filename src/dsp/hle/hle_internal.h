#ifndef DCT3_HLE_INTERNAL_H
#define DCT3_HLE_INTERNAL_H

#include <stdint.h>

// Engine inputs sampled by the handset adapter. These functions operate
// only on the selected engine, with a subscriber identity valid for the call.
struct Rom4Dsp;
struct Rom6Dsp;
int rom4_queue_page(struct Rom4Dsp *r, const char *imsi, uint64_t rtc_mono,
                    uint64_t dsp_steps);

void rom6_state_init(struct Rom6Dsp *r);
enum Rom6IncomingKind { ROM6_INCOMING_CALL = 1, ROM6_INCOMING_SMS = 2 };
int rom6_queue_incoming(struct Rom6Dsp *r, enum Rom6IncomingKind kind,
                        const char *address, const char *text, const char *imsi);
int rom6_queue_binary_sms(struct Rom6Dsp *r, const char *imsi, const char *originator,
                          const uint8_t *data, unsigned len, uint16_t destPort,
                          uint16_t srcPort);

#endif
