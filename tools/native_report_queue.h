#ifndef DCT3_NATIVE_REPORT_QUEUE_H
#define DCT3_NATIVE_REPORT_QUEUE_H

#include "harness/d2m_observe.h"
#include <stdint.h>

#define NATIVE_REPORT_QUEUE_CAP 64u

typedef struct QueuedNativeReport {
    NativeD2mReport report;
    uint64_t cycle;
    unsigned leg;
} QueuedNativeReport;

typedef struct NativeReportQueue {
    QueuedNativeReport slots[NATIVE_REPORT_QUEUE_CAP];
    unsigned head, tail;
} NativeReportQueue;

/* Main produces reports in observation order. The domain takes them in
 * that order when its captured clock reaches the publication cycle. */
static inline int native_report_queue_push(NativeReportQueue *queue,
                                          const NativeD2mReport *report,
                                          uint64_t cycle, unsigned leg)
{
    unsigned tail = __atomic_load_n(&queue->tail, __ATOMIC_RELAXED);
    unsigned head = __atomic_load_n(&queue->head, __ATOMIC_ACQUIRE);
    if (tail - head == NATIVE_REPORT_QUEUE_CAP)
        return 0;
    queue->slots[tail % NATIVE_REPORT_QUEUE_CAP] = (QueuedNativeReport){
        .report = *report, .cycle = cycle, .leg = leg
    };
    __atomic_store_n(&queue->tail, tail + 1u, __ATOMIC_RELEASE);
    return 1;
}

static inline int native_report_queue_take(NativeReportQueue *queue,
                                          uint64_t cycle,
                                          QueuedNativeReport *out)
{
    unsigned head = __atomic_load_n(&queue->head, __ATOMIC_RELAXED);
    unsigned tail = __atomic_load_n(&queue->tail, __ATOMIC_ACQUIRE);
    if (head == tail || queue->slots[head % NATIVE_REPORT_QUEUE_CAP].cycle > cycle)
        return 0;
    *out = queue->slots[head % NATIVE_REPORT_QUEUE_CAP];
    __atomic_store_n(&queue->head, head + 1u, __ATOMIC_RELEASE);
    return 1;
}

#endif
