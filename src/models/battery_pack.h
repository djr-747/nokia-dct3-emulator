#ifndef DCT3_BATTERY_PACK_H
#define DCT3_BATTERY_PACK_H

#include <stdint.h>

typedef enum {
    DCT3_CHARGER_NONE,
    DCT3_CHARGER_CHAPS_NHM5,
    DCT3_CHARGER_PSCC_NSE8,
    DCT3_CHARGER_CHAPS_GENIO, // CCUT and CHARLIM on MCUGenIO, direct battery sense
    DCT3_CHARGER_CHAPS_GENOUT,  // CHARLIM on MCUGenOut4, direct PWM and battery sense
    DCT3_CHARGER_CHAPS_GENIO2, // CHARLIM on MCUGenIO2, no CCUT
    DCT3_CHARGER_CHAPS_PCMIO, // CHARLIM on MAD2WD1 PCMIO, direct battery sense
} Dct3ChargerCircuit;

typedef enum {
    DCT3_BATTERY_PACK_UNSPECIFIED,
    DCT3_BATTERY_PACK_BMC3,
    DCT3_BATTERY_PACK_BML3,
    DCT3_BATTERY_PACK_BLB2_650,
    DCT3_BATTERY_PACK_BMP1,
    DCT3_BATTERY_PACK_BLD3,
    DCT3_BATTERY_PACK_BLS2N_900,
    DCT3_BATTERY_PACK_BLS2_900,
    DCT3_BATTERY_PACK_BLL2,
    DCT3_BATTERY_PACK_BLC2_950,
    DCT3_BATTERY_PACK_BLB3,
    DCT3_BATTERY_PACK_BLC2_850,
} Dct3BatteryPackId;

typedef struct {
    const char *part_number;
    const char *chemistry;
    uint16_t capacity_mah;
    uint16_t nominal_mv;
} Dct3BatteryPack;

const Dct3BatteryPack *model_battery_pack(Dct3BatteryPackId id);

typedef struct {
    uint16_t vbatt;     // adc[2] startup voltage for this board and fitted pack
    uint16_t bsi;       // adc[3] battery identification on this board
    uint16_t temp;      // adc[4] nominal battery temperature on this board
    uint16_t charger;   // adc[5] charger voltage  (none = 0x000)
    uint8_t charger_circuit;  // Dct3ChargerCircuit
    uint8_t pack;             // Dct3BatteryPackId
} BatterySpec;

// Frontend estimates for a resting pack. Firmware still samples the ADC
// and applies its own filtering, charge limits and display thresholds.
unsigned model_battery_voltage_mv(const BatterySpec *spec, uint16_t adc);
unsigned model_battery_percent(const BatterySpec *spec, uint16_t adc);
uint16_t model_battery_level_adc(const BatterySpec *spec, unsigned percent);

#endif
