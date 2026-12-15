// External 24C16 I2C EEPROM engine (refactor Phase 10: src/hw/eeprom/eeprom.c):
// the bit-bang FSM (START/STOP, clocked bytes, ACK) + the SDA level the slave
// presents. File/env loading, provisioning and persistence stay in
// src/hw/eeprom/ext_eeprom.c, as does the model bus adapter (BusOps mad2_bus_serial).
// Entry points stay Mad2-based (owned-ctx split deferred, like hw/sim).

#include "hw/mad2/mad2.h"
#include "hw/eeprom/eeprom.h"
#include <stdio.h>
#include <stdlib.h>

// Write to GENIO port 0x20 (SCL bit2 / SDA-out bit0) or 0x24 (SDA direction bit0).
// Runs the 24C16 FSM on the SCL/SDA edges produced by 0x20 writes.
void ext_eeprom_write(Mad2* m, uint8_t off, uint8_t v) {
    ext_eeprom_preload(m);
    // Device geometry from the model: 24C16 (2K, 1 word-address byte, 3 page bits in the device
    // address) for the 5110; 24C64 (8K, 2 word-address bytes, device-addr bits = chip-select) for
    // the 6110. addr_mask wraps the auto-increment within the device. Default 24C16 if unset.
    uint32_t dev_size = (m->model && m->model->i2c_eeprom_size) ? m->model->i2c_eeprom_size : 2048u;
    if (dev_size > sizeof m->i2c_eeprom) dev_size = sizeof m->i2c_eeprom;
    uint16_t addr_mask = (uint16_t)(dev_size - 1);
    int two_byte = dev_size > 2048 || (m->model && m->model->i2c_two_byte_addr);
                                                         // 24C32/64/128/256 (>2K), OR a small device
                                                         // the firmware nonetheless addresses with a
                                                         // 2-byte word address (NSB-1/NSB-3 v6.x)
    if (off == 0x24) {                                   // SDA direction: bit0 1=drive,0=input
        m->i2c_drive = v & 1;
        return;
    }
    // off == 0x20
    // 5110 EL backlight (PUP_GENIO_LED = bit6/0x40) shares this port with the I2C
    // bit-bang (SDA bit0 / SCL bit2). The bit-bang driver RMWs only bits 0/2 and
    // preserves the upper bits, so bit6 cleanly reflects the led_set state: lit on
    // user activity (keypress), off at idle. Memory-mapped models track led_lcd in
    // mad2_bus case 0x20, but for the serial family that case never runs (this hook
    // claims 0x20 first), so the backlight must be latched here. (MADos led scheme 2:
    // PUP_GENIO bit6 = the EL backlight; bit5/0x20 = the LCD-module DISP line, not it.)
    if (!m->model || !m->model->led.cobba_lcd_mask) {
        uint8_t lmask = (m->model && m->model->led.lcd_mask) ? m->model->led.lcd_mask : 0x40;
        m->led_lcd = (v & lmask) ? 1 : 0;
        if (m->model && m->model->led.single_backlight)
            m->led_kbd = m->led_lcd;
    }
    // I2C SDA/SCL pin positions in I/O 0x20 are per-model (early-MAD2 serial-bus
    // default SDA=bit0/SCL=bit2; the 3210 oddball drives SCL on bit3). See ModelProfile.i2c_{sda,scl}_bit.
    uint8_t sda_sh = (m->model) ? m->model->i2c_sda_bit : 0;
    uint8_t scl_sh = (m->model && m->model->i2c_scl_bit) ? m->model->i2c_scl_bit : 2;
    uint8_t scl = (v >> scl_sh) & 1;
    uint8_t sda = (v >> sda_sh) & 1;                     // master-driven SDA level (when driving)
    uint8_t pscl = m->i2c_scl, psda = m->i2c_sda;
    int log = getenv("I2CLOG") ? 1 : 0;

    // START / STOP are only meaningful while the MCU is driving SDA (a falling/rising SDA
    // edge with SCL steady high). When the line is released (input) the EEPROM owns it.
    if (m->i2c_drive && scl && pscl) {                   // SCL steady high: START / STOP
        if (psda && !sda) { m->i2c_active = 1; m->i2c_phase = 0; m->i2c_bit = 0;
                            m->i2c_shift = 0; m->i2c_reading = 0;
                            if (log) printf("[i2c] START\n"); }
        else if (!psda && sda) { if (log) printf("[i2c] STOP\n"); m->i2c_active = 0; }
    }
    // i2c_dout doubles as the ACK-phase flag (1 = we are in the 9th/ACK clock). The MCU sets
    // SCL high THEN separately reads SDA, so the ACK level must persist across the whole 9th
    // clock-high and only resolve on the 9th SCL falling (clearing here would lose the ACK).
    if (m->i2c_active && scl && !pscl) {                 // SCL rising: clock one bit
        if (m->i2c_dout) {
            if (m->i2c_bit == 8) m->i2c_bit = 9;         // 9th (ACK) clock now high
        } else if (m->i2c_bit < 8) {
            if (m->i2c_reading && m->i2c_phase == 2) {
                // EEPROM read: the master raises SCL THEN samples SDA, so present this
                // clock's data bit using the PRE-increment index (MSB first). Latching
                // before the i2c_bit++ below fixes a 1-bit read misalignment that left
                // every sequential read byte shifted left one bit (read = byte<<1 | next>>7),
                // which corrupted the calibration-record checksum -> false CONTACT SERVICE.
                m->i2c_rbit = (uint8_t)((m->i2c_eeprom[m->i2c_addr & addr_mask] >> (7 - m->i2c_bit)) & 1);
            } else {                                     // master-write: sample SDA (MSB first)
                m->i2c_shift = (uint8_t)((m->i2c_shift << 1) | (sda & 1));
            }
            m->i2c_bit++;
            if (m->i2c_bit == 8) {                       // byte complete -> latch, then ACK clock
                // Who ACKs this byte? The EEPROM ACKs every byte the MASTER wrote (device
                // address — read or write — word address, write data). Only the data bytes
                // the EEPROM CLOCKS OUT in a read are master-ACKed. Capture that BEFORE the
                // latch flips i2c_reading/i2c_phase (the read device-addr byte is itself
                // master-written, so it must still get an EEPROM ACK).
                m->i2c_rdack = (m->i2c_reading && m->i2c_phase == 2);
                m->i2c_dout = 1;                         // enter ACK phase (held through 9th high)
                if (!m->i2c_rdack) {
                    if (m->i2c_phase == 0) {             // device addr: 1010 A2 A1 A0 R/W
                        m->i2c_page    = (uint8_t)((m->i2c_shift >> 1) & 0x07);
                        m->i2c_reading = m->i2c_shift & 1;
                        if (m->i2c_reading) {
                            // Read: the address was set by the preceding write-mode addressing.
                            // 24C16 folds the device-addr page bits into the high address bits
                            // (they can change between the addr-set and the read); 24C64+ device
                            // bits are chip-select (no address) so leave the full address intact.
                            if (!two_byte) m->i2c_addr = (uint16_t)((m->i2c_page << 8) | (m->i2c_addr & 0xFF));
                            m->i2c_phase = 2;
                        } else m->i2c_phase = 1;
                        if (log) printf("[i2c] devaddr %02X page=%d %s\n", m->i2c_shift, m->i2c_page,
                                        m->i2c_reading ? "READ" : "WRITE");
                    } else if (m->i2c_phase == 1) {      // word address (24C16: low 8 bits; 24C64+: HIGH byte)
                        if (two_byte) {                  // 24C64+: high byte now, low byte next
                            m->i2c_addr  = (uint16_t)(m->i2c_shift << 8);
                            m->i2c_phase = 3;
                            if (log) printf("[i2c] wordaddr hi -> 0x%02X--\n", m->i2c_shift);
                        } else {                         // 24C16: page<<8 | byte
                            m->i2c_addr  = (uint16_t)((m->i2c_page << 8) | m->i2c_shift);
                            m->i2c_phase = 2;
                            if (log) printf("[i2c] wordaddr -> 0x%03X\n", m->i2c_addr);
                        }
                    } else if (m->i2c_phase == 3) {      // 24C64+ word address LOW byte
                        m->i2c_addr  = (uint16_t)((m->i2c_addr & 0xFF00) | m->i2c_shift);
                        m->i2c_phase = 2;
                        if (log) printf("[i2c] wordaddr -> 0x%04X\n", m->i2c_addr);
                    } else {                             // data write
                        m->i2c_eeprom[m->i2c_addr & addr_mask] = m->i2c_shift;
                        m->i2c_addr = (uint16_t)((m->i2c_addr + 1) & addr_mask);
                        m->i2c_eeprom_writes++;          // NVRAM-changed signal for web auto-save
                    }
                }
            }
        }
    }
    if (m->i2c_active && !scl && pscl && m->i2c_bit == 9) {   // SCL falling AFTER the 9th (ACK) rising
        if (m->i2c_rdack) {                              // master's ACK/NACK of a read-data byte
            if (sda) m->i2c_active = 0;                  // NACK -> end of read
            else     m->i2c_addr = (uint16_t)((m->i2c_addr + 1) & addr_mask);
        }
        m->i2c_dout = 0; m->i2c_bit = 0;                 // leave ACK phase, next byte
    }
    m->i2c_scl = scl; m->i2c_sda = sda;
}

// SDA level the slave presents on a port-0x20 read. Only meaningful when the MCU has
// released the line (i2c_drive == 0); otherwise the bus reads back the master's own level.
// EEPROM pulls SDA low to ACK each master-write byte, and clocks out read data MSB-first.
int ext_eeprom_sda(Mad2* m) {
    ext_eeprom_preload(m);   // normally already completed by the setup writes; covers read-first paths
    // SDA is an open-drain wired-AND: the line is low if EITHER side pulls it low. The MCU
    // pulls low only when it drives a 0; otherwise (driving 1, or released to input) it lets
    // the EEPROM own the line. So the EEPROM's ACK (low after a write byte) wins even while
    // the MCU still has the pin configured as a (high) output.
    int mcu = (m->i2c_drive && !(m->i2c_sda & 1)) ? 0 : 1;
    int eep = 1;
    if (m->i2c_active) {
        if (m->i2c_reading && m->i2c_phase == 2 && m->i2c_bit <= 8)
            eep = m->i2c_rbit;                           // read-data bit (latched at SCL rising)
        else if (m->i2c_dout)                            // 9th (ACK) clock: EEPROM ACKs master
            eep = m->i2c_rdack ? 1 : 0;                  // writes; read-data ACK is master-driven
    }
    return mcu & eep;
}
