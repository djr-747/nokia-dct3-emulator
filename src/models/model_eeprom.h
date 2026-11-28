// Private EEPROM identity descriptors used by model profiles and provisioning.
#ifndef DCT3_MODEL_EEPROM_H
#define DCT3_MODEL_EEPROM_H

#include <stdint.h>

// Factory audio userdata for flash-backed store-A fields 0301/0302. These are
// model-specific calibration defaults, never executable firmware or identity.
// Boot provisioning initializes only a wholly erased logical record.
typedef struct {
    uint8_t record301[132];
    uint8_t record302[8];
} EepromAudioDefaults;

// --- FAID / factory-identity provisioning (external-EEPROM models) -------------
// A factory-fresh external EEPROM ships an ERASED identity block, so the firmware's
// identity comparison fails and it presents "Security code" on every boot (regardless of the
// phone-lock setting), and the integrity-checksum mismatch clears the service-present bit used
// by startup — which blocks network registration. When a model carries this descriptor, the
// eeprom_provision service (src/services/eeprom_provision.c) writes a coherent identity +
// derived security state and finalizes the two integrity checksums so the identity comparison
// passes and service-present stays set. RE + algorithm for the 3210: Gareth Davidson (bitplane),
// github.com/bitplane/nokia-dct3-re (, tools/make_eeprom_profile.py).
// Offsets are per firmware build; 0 fields are skipped. This is a per-model contract so every
// external-EEPROM profile can opt in as its identity block is reverse-engineered.
typedef struct EepromFaid {
    uint16_t identity_off;      // 14 IMEI digits, high-nibble-first BCD  (3210 v6.00 = 0x000C;
                                // the same slot on every external-EEPROM ROM-4 model)
    uint16_t seccode_off;       // 5-digit phone security code, BCD        (3210 = 0x0110)
    uint16_t secstate_off;      // derived 8-byte identity/security state — record 0x0701, whose
                                // bytes 6-7 are the BE16 security-settings checksum the boot
                                // validator compares (3210 = 0x06C8; per model, straight out of
                                // the record directory). Declaring it WITHOUT imei_prefix means
                                // "the blob already holds a real factory identity — only
                                // re-derive that checksum from it" (see eeprom_provision.c).
    uint16_t tunesec_cksum_off; // BE32 tune/security checksum store        (3210 = 0x011C)
    uint16_t tunesec_sum_end;   // tune/security sum range end (exclusive)  (3210 = 0x011E)
    uint16_t config_start;      // contact/config sum range start           (3210 = 0x0120)
    uint16_t config_cksum_off;  // BE16 contact/config checksum store        (3210 = 0x0244)
    uint16_t config_corr0;      // correction byte excluded from config sum  (3210 = 0x0154)
    uint16_t config_corr1;      // second correction byte                    (3210 = 0x0155)
    const char* imei_prefix;    // 14-digit IMEI prefix to provision (NULL -> identity untouched)
    const char* security_code;  // 5-digit security code (NULL -> "12345")
    uint16_t seclevel_off;      // stored security-level user setting; provisioning erases it to
                                // 0xFF = factory default (off). 0x00 = "ask for the security
                                // code at power-up" — a dumped blob may carry the previous
                                // owner's setting; 0 = leave untouched.
                                // The byte lives inside the 44-byte MMI settings record 0x0702
                                // (the record directory is a static flash table: 8-byte group
                                // entries {u32 array ptr, u16 max index} -> 8-byte descriptors
                                // {u32 id, u16 EEPROM offset, u16 len}; 5110 v5.30 @0x2A6438,
                                // lookup 0x289138 / resolver 0x2893FE / read 0x2894C8). The
                                // byte INDEX inside 0x0702 is not stable across builds, so each
                                // model's offset is pinned by a single-byte EEPROM sweep against
                                // the boot screen, not by arithmetic:
                                //   3210 v6.00  = 0x06EE   (rec 0x0702 @0x06D0 +0x1E)
                                //   5110 v5.30  = 0x02C7   (rec 0x0702 @0x02A8 +0x1F)
                                //   5130 v5.30  = 0x02C7   (same NSE-1 layout)
                                //   6110 v5.48  = 0x03A7   (rec 0x0702 @0x0388 +0x1F)
                                //   6130 v5.61  = 0x03D7   (rec 0x0702 @0x03B8 +0x1F)
                                //   6150 v5.23  = 0x03F3   (rec 0x0702 @0x03D4 +0x1F)
                                //   5190 v6.71  = 0x04CF   (rec 0x0702 @0x04B0 +0x1F)
                                //   8810 v6.02  = 0x181B   (rec 0x0702 @0x17FC +0x1F)
} EepromFaid;

// ROM-4 low-record descriptor: which external-EEPROM models get the generic offline
// family provisioning, and the build's measured {70 16} transit framing. Offsets are
// layout-invariant across the family (measured off every boot ring); only the transit
// mask varies per build, verified from captures — never guessed from the model name.
typedef struct EepromLowRec {
    uint8_t verbatim_simlock;   // {70 16} ships EE 0x20..0x37 UNMASKED (measured per
                                // build: 8810 NSE-6, 5130 NSK-1, 5190 NSB-1, 6190 NSB-3,
                                // 3210 NSE-8). 0 = masked with the IMEI-derived pad
                                // like 5110 NSE-1 / 6110 NSE-3 / 6130 NSK-3 / 6150 NSM-1
                                // (see siml_pad_from_imei in eeprom_provision.c).
    uint8_t simlock_pairs;      // number of 24-byte SIMlock pairs at 0x20 (default 1)
    uint8_t checksum_in_faid;   // 3210-style layout: identity finalizer owns the checksum
} EepromLowRec;


#endif
