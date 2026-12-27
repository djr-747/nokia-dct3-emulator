#pragma once

#include <stdbool.h>

struct Dct3Machine;
struct BootTraceConfig;
typedef struct Mu4Native Mu4Native;

bool mu4_native_attach(Mu4Native **native, struct Dct3Machine *machine,
                       const struct BootTraceConfig *cfg, bool gui, bool trace);
bool mu4_native_reset(Mu4Native *native);
bool mu4_native_close(Mu4Native *native);
