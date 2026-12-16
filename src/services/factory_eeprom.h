#ifndef DCT3_FACTORY_EEPROM_H
#define DCT3_FACTORY_EEPROM_H

#include <stddef.h>
#include <stdint.h>

// Apply only to a browser save restored at power-on. The caller owns the
// destination. No SIM, file override or running handset is ever passed here.
int factory_eeprom_upgrade_save(const char *model, uint8_t *bytes, size_t size, int external);

#endif
