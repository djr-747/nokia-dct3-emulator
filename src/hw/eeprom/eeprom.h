/* External 24C16 I2C EEPROM package API (refactor Phase 10: src/hw/eeprom/).
 *
 * The bit-bang engine lives in eeprom.c; file/env loading, provisioning,
 * persistence, and the model bus adapter (BusOps mad2_bus_serial) stay in
 * src/hw/eeprom/ext_eeprom.c (10.9 split). Entry points stay Mad2-based
 * (forward-declared owner; the aggregate stays in mad2.h). Decls absorbed
 * from mad2_internal.h on its retire (10.13). */
#ifndef HW_EEPROM_EEPROM_H
#define HW_EEPROM_EEPROM_H

#include <stddef.h>
#include <stdint.h>

#ifndef MAD2_TYPEDEF
#define MAD2_TYPEDEF
typedef struct Mad2 Mad2;
#endif

void    ext_eeprom_init(Mad2* m);                     /* eager load (machine init); idempotent */
void    ext_eeprom_preload(Mad2* m);                  /* loader seam for the hw engine */
void    ext_eeprom_write(Mad2* m, uint8_t off, uint8_t v);
int     ext_eeprom_sda(Mad2* m);
void    ext_eeprom_save(Mad2* m, const char* path);   /* dump the 24C16 buffer (EE5110SAVE persist) */

#endif /* HW_EEPROM_EEPROM_H */
