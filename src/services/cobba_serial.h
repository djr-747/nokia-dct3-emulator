// cobba_serial — resolve a modeled COBBA serial from the pinned MSID, falling
// back to hardware defaults only for an absent/invalid MSID. Explicit
// DSP54_COBBA_REG<n> overrides take precedence.
//
// The DSP-side record codec (SIMlock, IMEI, FLASH-ID) mixes a 4-byte COBBA
// serial into every record. The resident 4AC7 handler reads COBBA registers 5
// and 6 and packs them into data 1F0C/1F0D as
//     w0 = (reg5 & 0xFFF) >> 4          (stl a,-4 — shift right by 4)
//     w1 = ((reg5 & 0xF) << 12) | (reg6 & 0xFFF)
// so the modeled defaults reg5=0x0160/reg6=0x0010 present serial 00160010.
// This is used only when no valid pinned MSID (or explicit register override)
// supplies the per-profile record key.
//
// This is a MODELED hardware default, not a serial baked into the mask ROM:
// the bridge lazy-inits the same two registers and honors the same overrides.
// Provisioning reads the resolved key here so both stay coherent. The resolver
// uses the shared MSID codec; the raw register getter remains getenv-only.
#ifndef DCT3_COBBA_SERIAL_H
#define DCT3_COBBA_SERIAL_H

#include <stdint.h>

// Lazy-init defaults for COBBA registers 5/6 (shared with the bridge).
#define COBBA_REG5_DEFAULT 0x0160u
#define COBBA_REG6_DEFAULT 0x0010u

// Decode a valid MSID's COBBA into out and return 1. For absent/invalid MSID,
// resolve the modeled register default (or explicit override) into out and return 0.
int cobba_serial_resolve_msid(const uint8_t msid[13], uint8_t out[4]);

/* Unpack a chip serial into its two 12-bit identity register words. */
void cobba_serial_regs(const uint8_t serial[4], uint16_t *reg5, uint16_t *reg6);

// The default 4-byte record key, big-endian words, resident 1F0C/1F0D packing.
// DSP54_COBBA_REG5/REG6 override the raw registers.
void cobba_serial_bytes(uint8_t out[4]);

// Raw register value after defaults + overrides (for the bridge lazy-init).
uint16_t cobba_reg_value(unsigned reg);

#endif // DCT3_COBBA_SERIAL_H
