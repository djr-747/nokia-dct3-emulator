#pragma once

#include <stdbool.h>
#include <stdint.h>

struct Dct3Machine;
struct BootTraceConfig;
typedef struct Mu4Native Mu4Native;

bool mu4_native_attach(Mu4Native **native, struct Dct3Machine *machine,
                       const struct BootTraceConfig *cfg, bool gui, bool trace);
uint64_t mu4_native_replay_hold(const Mu4Native *native, uint64_t fallback);
/* Rebind the live baseband and its outputs on an in-place restart.
 * For a full SDL power cycle pass NULL and attach at the next boot. */
bool mu4_native_reset(Mu4Native *native, struct Dct3Machine *machine);
bool mu4_native_close(Mu4Native *native);
