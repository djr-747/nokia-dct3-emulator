#ifndef DCT3_ROM6_AUDIO_PROVISION_H
#define DCT3_ROM6_AUDIO_PROVISION_H

#include <stddef.h>
#include <stdint.h>
#include "models/model_eeprom.h"

// Pre-boot persistent store-A provisioning. Field locations are resolved from
// the loaded firmware's unique 0301/0302 directory signature, not RAM addresses.
// Preserve populated logical records and replay valid journal entries first.
// Return initialized record count, 0 for no change, -1 for unsafe/unknown layout.
// No file, process-environment, DSP state or logging-policy operations.
int rom6_audio_provision(uint8_t* image, size_t image_len,
                         size_t eeprom_off, size_t eeprom_len,
                         const EepromAudioDefaults* defaults,
                         void (*emit)(void*, const char*), void* emit_ctx);

// Recover an entirely zero-filled bank of six ringing profiles from the
// loaded MCU. A model with no measured reference supplies a zero signature.
int rom6_ringing_provision(uint8_t *image, size_t image_len,
                           size_t eeprom_off, size_t eeprom_len, uint32_t fnv1a,
                           void (*emit)(void*, const char*), void *emit_ctx);

#endif
