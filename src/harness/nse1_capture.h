#ifndef MAD2_NSE1_CAPTURE_H
#define MAD2_NSE1_CAPTURE_H

#include <stdint.h>
#include "harness/d2m_observe.h"

#define NSE1_L2_LEN 23u
#define NSE1_BURSTS 4u
#define NSE1_HASH_MAX 32u
#define NSE1_ACK_MAX 64u

typedef enum { NSE1_EMPTY, NSE1_INGRESS_CAPTURED, NSE1_D2M_SNAPSHOT,
               NSE1_D2M_DRAINED, NSE1_UL_ACK_CAPTURED, NSE1_COMPLETE,
               NSE1_INVALID } Nse1CaptureState;

typedef struct { uint32_t assignment_generation, config_epoch, native_config_epoch;
                 uint16_t arfcn; uint8_t bsic, channel_type, tn, subslot, tsc; } Nse1Tuple;
typedef struct { uint32_t fn; uint8_t air_qs, hash_alg, hash_len; uint8_t hash[NSE1_HASH_MAX]; } Nse1Burst;
typedef struct { uint32_t block_fn; Nse1Burst burst[NSE1_BURSTS]; } Nse1Window;
typedef struct { uint64_t source_seq; uint32_t provenance; uint32_t source_id; } Nse1Source;
typedef struct {
    uint8_t l2[NSE1_L2_LEN]; Nse1Source source; Nse1Tuple tuple; Nse1Window window;
} Nse1Ingress;
typedef struct {
    uint64_t native_sequence; uint16_t producer_start, producer_end, head_before, head_after;
    uint8_t op, len, body[NATIVE_D2M_MAX_BODY]; Nse1Tuple tuple; uint32_t fn;
} Nse1D2mSnapshot;
typedef struct { uint64_t native_sequence; uint32_t provenance, source_id, config_epoch, native_config_epoch;
                 uint8_t len, bytes[NSE1_ACK_MAX]; Nse1Tuple tuple; } Nse1Ack;
typedef struct { Nse1CaptureState state; uint64_t rejected; Nse1Ingress ingress;
                 Nse1D2mSnapshot d2m; Nse1Ack ack; } Nse1CaptureSnapshot;
typedef struct { Nse1CaptureState state; uint64_t rejected; } Nse1CaptureStatus;
typedef struct { Nse1CaptureSnapshot snap; uint8_t seen_source; } Nse1CaptureLedger;

void nse1_capture_reset(Nse1CaptureLedger *l);
Nse1CaptureStatus nse1_capture_status(const Nse1CaptureLedger *l);
int nse1_capture_ingress(Nse1CaptureLedger *l, const Nse1Ingress *in);
int nse1_capture_observe_d2m(Nse1CaptureLedger *l, const NativeD2mReport *r);
int nse1_capture_ack(Nse1CaptureLedger *l, const Nse1Ack *ack);
int nse1_capture_snapshot(const Nse1CaptureLedger *l, Nse1CaptureSnapshot *out);

#endif
