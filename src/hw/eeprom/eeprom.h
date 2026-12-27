/* External 24Cxx. The serial engine operates on the chip state and a
 * caller-owned byte array. The GENIO adapter binds the board, clock and
 * persistence services in ext_eeprom.c. */
#ifndef HW_EEPROM_EEPROM_H
#define HW_EEPROM_EEPROM_H

#include <stddef.h>
#include <stdint.h>

#ifndef MAD2_TYPEDEF
#define MAD2_TYPEDEF
typedef struct Mad2 Mad2;
#endif

/* Pointer-free subset of the fitted socket. Bound at machine startup,
 * including on reset. Every byte participates in snapshot validation. */
typedef struct {
    uint16_t size;
    uint8_t address_bytes, page_bytes;
    uint8_t sda_bit, scl_bit, control, control_mask;
} SerialEepromGeometry;

/* Before STOP this is the volatile page latch. A nonzero deadline
 * marks the chip's autonomous programming interval after STOP. */
typedef struct {
    uint64_t deadline, valid;
    uint16_t base;
    uint8_t data[64];
} SerialEepromPage;

typedef struct {
    SerialEepromGeometry chip;
    SerialEepromPage program;
    uint8_t  scl, sda;  // last master-driven SCL / SDA levels
    uint8_t  active;        // selected or receiving the device address
    uint8_t  phase;         // device, word address, data or second address byte
    uint8_t  bit;           // rising edges in this byte, 9 = acknowledge high
    uint8_t  shift;         // byte being clocked in
    uint8_t  reading;       // current transfer direction (1 = master reads EEPROM)
    uint8_t  drive;         // GENIO direction mask at 0x24
    uint8_t  port;          // GENIO output latch at 0x20
    uint8_t  wc;            // driven-high outputs seen during address phase
    uint8_t  rdack;         // read-data ACK belongs to the master
    uint8_t  rbit;          // read-data bit latched at SCL rising (MSB first)
    uint16_t addr;          // chip's current word address
    uint8_t  page;          // block select or first of two address bytes
} SerialEeprom;

typedef enum {
    EE_NONE, EE_START, EE_STOP, EE_SELECTED, EE_ADDRESS, EE_NACK,
    EE_PROTECTED, EE_DISCARD, EE_PROGRAM
} SerialEepromEvent;

SerialEepromEvent serial_eeprom_write(SerialEeprom *s, const uint8_t *array,
                                      uint64_t now, uint8_t off, uint8_t value);
int serial_eeprom_sda(const SerialEeprom *s);
unsigned serial_eeprom_advance(SerialEeprom *s, uint8_t *array, uint64_t now);
int serial_eeprom_valid(const SerialEeprom *s, const SerialEepromGeometry *expected, uint64_t now);

struct Dct3SerialMemory;
void    ext_eeprom_advance(Mad2 *m);
void    ext_eeprom_init(Mad2 *m, const struct Dct3SerialMemory *socket, int warm);
void    ext_eeprom_preload(Mad2* m);                  /* loader seam for the hw engine */
void    ext_eeprom_write(Mad2* m, uint8_t off, uint8_t v);
void    ext_eeprom_save(Mad2* m, const char* path);   /* physical chip size for EE5110SAVE */

#endif /* HW_EEPROM_EEPROM_H */
