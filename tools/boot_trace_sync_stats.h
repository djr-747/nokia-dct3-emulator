#ifndef BOOT_TRACE_SYNC_STATS_H
#define BOOT_TRACE_SYNC_STATS_H
#include <stdint.h>
struct Dct3Machine;
typedef struct BootTraceSyncStats BootTraceSyncStats;
/* Frontend-owned opt-in observation. Call only while composing a parked run. */
int boot_trace_sync_stats_bind(struct Dct3Machine *mach,
                               BootTraceSyncStats **state, const char *enabled);
/* Call after domain detach has joined/stopped every callback. */
void boot_trace_sync_stats_finish(BootTraceSyncStats **state, uint64_t rtc);
#endif
