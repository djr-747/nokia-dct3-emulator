// cobba_serial — see cobba_serial.h.

#include "services/cobba_serial.h"
#include "services/dct3_calcul.h"

#include <stdlib.h>

static uint16_t cobba_reg_value_resolved(unsigned reg, int* overridden) {
    uint16_t dflt = reg == 5 ? COBBA_REG5_DEFAULT
                  : reg == 6 ? COBBA_REG6_DEFAULT : 0u;
    // Bridge init also forces STATUS 0x0D = 0x0C; that register is not part of
    // the record key and stays bridge-owned.
    if (reg != 5 && reg != 6) return dflt;
    char k[24];
    // snprintf is overkill for "DSP54_COBBA_REG<n>"; n is single-digit here.
    k[0] = '\0';
    {
        const char* pre = "DSP54_COBBA_REG";
        unsigned i = 0;
        while (pre[i] && i < sizeof k - 3) { k[i] = pre[i]; ++i; }
        k[i++] = (char)('0' + reg);
        k[i] = '\0';
    }
    const char* v = getenv(k);
    if (v && *v) {
        if (overridden) *overridden = 1;
        return (uint16_t)(strtol(v, 0, 0) & 0xFFFF);
    }
    return dflt;
}

uint16_t cobba_reg_value(unsigned reg) {
    return cobba_reg_value_resolved(reg, NULL);
}

static void cobba_serial_bytes_resolved(uint8_t out[4], int* overridden) {
    if (overridden) *overridden = 0;
    // Pack the two 12-bit identity words into the 24-bit chip serial.
    uint16_t reg5 = cobba_reg_value_resolved(5, overridden) & 0x0FFFu;
    uint16_t w0 = (uint16_t)(reg5 >> 4);
    uint16_t w1 = (uint16_t)((reg5 << 12) |
                             (cobba_reg_value_resolved(6, overridden) & 0x0FFFu));
    out[0] = (uint8_t)(w0 >> 8);
    out[1] = (uint8_t)(w0 & 0xFF);
    out[2] = (uint8_t)(w1 >> 8);
    out[3] = (uint8_t)(w1 & 0xFF);
}

void cobba_serial_bytes(uint8_t out[4]) {
    cobba_serial_bytes_resolved(out, NULL);
}

void cobba_serial_regs(const uint8_t serial[4], uint16_t *reg5, uint16_t *reg6)
{
    const uint16_t high = (uint16_t)(((uint16_t)serial[0] << 8) | serial[1]);
    const uint16_t low = (uint16_t)(((uint16_t)serial[2] << 8) | serial[3]);
    if (reg5)
        *reg5 = (uint16_t)(((high << 4) | (low >> 12)) & 0x0fffu);
    if (reg6)
        *reg6 = (uint16_t)(low & 0x0fffu);
}

int cobba_serial_resolve_msid(const uint8_t msid[13], uint8_t out[4]) {
    if (!out) return 0;

    // Explicit register pins describe a lab override, not a profile identity.
    // Preserve their established precedence over the MSID-derived key.
    int overridden = 0;
    cobba_serial_bytes_resolved(out, &overridden);
    if (overridden) return 0;

    if (msid && calcul_decode_msid(msid, NULL, out, NULL) != 0)
        return 1;

    return 0;
}
