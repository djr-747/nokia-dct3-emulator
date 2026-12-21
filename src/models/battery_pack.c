#include "models/battery_pack.h"
#include <stddef.h>

const Dct3BatteryPack *model_battery_pack(Dct3BatteryPackId id)
{
    static const Dct3BatteryPack packs[] = {
        [DCT3_BATTERY_PACK_BMC3] = {"BMC-3", "NiMH", 900, 3600},
        [DCT3_BATTERY_PACK_BML3] = {"BML-3", "NiMH", 1250, 2400},
        [DCT3_BATTERY_PACK_BLB2_650] = {"BLB-2", "Li-ion", 650, 3600},
        [DCT3_BATTERY_PACK_BMP1] = {"BMP-1", "NiMH", 600, 3600},
        [DCT3_BATTERY_PACK_BLD3] = {"BLD-3", "Li-ion", 720, 3600},
        [DCT3_BATTERY_PACK_BLS2N_900] = {"BLS-2N", "Li-ion", 900, 3600},
        [DCT3_BATTERY_PACK_BLS2_900] = {"BLS-2", "Li-ion", 900, 3600},
        [DCT3_BATTERY_PACK_BLL2] = {"BLL-2", "Li-ion", 1200, 3600},
        [DCT3_BATTERY_PACK_BLC2_850] = {"BLC-2", "Li-ion", 850, 3600},
        [DCT3_BATTERY_PACK_BLC2_950] = {"BLC-2", "Li-ion", 950, 3600},
        [DCT3_BATTERY_PACK_BLB3] = {"BLB-3", "Li-ion", 1000, 3600},
    };
    if (id == DCT3_BATTERY_PACK_UNSPECIFIED ||
        (unsigned)id >= sizeof(packs) / sizeof(packs[0]))
        return NULL;
    return &packs[id];
}

unsigned model_battery_voltage_mv(const BatterySpec *spec, uint16_t adc)
{
    if (!adc)
        return 0;
    const unsigned uv = spec->charger_circuit == DCT3_CHARGER_PSCC_NSE8
        ? adc * 4700u : (adc + 22u) * 6250u;
    return (uv + 500u) / 1000u;
}

// Approximate the two halves of a discharge curve around nominal voltage.
// These are controls for supplying a voltage, not a coulomb counter.
typedef struct { unsigned empty, nominal, full; } PackRange;

static PackRange resting_range(const BatterySpec *spec)
{
    const Dct3BatteryPack *pack = model_battery_pack(spec->pack);
    return pack && pack->nominal_mv == 2400u
        ? (PackRange){1900u, 2400u, 2800u}
        : (PackRange){3000u, 3600u, 4200u};
}

unsigned model_battery_percent(const BatterySpec *spec, uint16_t adc)
{
    const PackRange range = resting_range(spec);
    unsigned mv = model_battery_voltage_mv(spec, adc);
    if (mv <= range.empty)
        return 0;
    if (mv >= range.full)
        return 100;
    unsigned base = mv < range.nominal ? range.empty : range.nominal;
    unsigned span = (mv < range.nominal ? range.nominal : range.full) - base;
    return (mv < range.nominal ? 0u : 50u) + ((mv - base) * 50u + span / 2u) / span;
}

uint16_t model_battery_level_adc(const BatterySpec *spec, unsigned percent)
{
    const PackRange range = resting_range(spec);
    if (percent > 100u)
        percent = 100u;
    unsigned base = percent < 50u ? range.empty : range.nominal;
    unsigned span = (percent < 50u ? range.nominal : range.full) - base;
    unsigned mv = base + ((percent < 50u ? percent : percent - 50u) * span + 25u) / 50u;
    if (spec->charger_circuit == DCT3_CHARGER_PSCC_NSE8)
        return (uint16_t)((mv * 1000u + 2350u) / 4700u);
    return (uint16_t)((mv * 1000u + 3125u) / 6250u - 22u);
}
