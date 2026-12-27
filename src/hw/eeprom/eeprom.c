/* External 24Cxx on MAD2 GENIO. A page load, its internal programming
 * interval and the nonvolatile array are three distinct states. */
#include "hw/eeprom/eeprom.h"
#include "models/board.h"
#include "gsm/radio/clocks.h"
#include <string.h>

enum { DEVICE, ADDRESS, DATA, ADDRESS_LOW };

/* A representative 5 ms tWR, in reference clocks. This is a chip-family
 * approximation, independent of the CPU speed and of host file I/O. */
#define WRITE_CYCLES (GSM_MCU_HZ / 200u)

static unsigned sda_mask(const SerialEeprom *s)
{
    return 1u << s->chip.sda_bit;
}

static int page_valid(const SerialEepromPage *p, const SerialEepromGeometry *chip)
{
    unsigned page = chip->page_bytes;
    return page && page <= sizeof p->data && !(p->base & (page - 1)) &&
           p->base + page <= chip->size &&
           (page == 64 || !(p->valid >> page));
}

int serial_eeprom_valid(const SerialEeprom *s, const SerialEepromGeometry *expected, uint64_t now)
{
    const SerialEepromPage *p = &s->program;
    const SerialEepromGeometry *chip = &s->chip;
    if (memcmp(chip, expected, sizeof *chip)) return 0;
    if (!chip->size) return !p->valid && !p->deadline && !s->active;
    if (s->addr >= chip->size ||
        s->phase > ADDRESS_LOW || s->bit > 9 ||
        s->reading > 1 || s->active > 1 || s->rdack > 1 ||
        s->sda > 1 || s->scl > 1 || s->rbit > 1) return 0;
    if (!p->valid) return !p->deadline;
    if (!page_valid(p, chip)) return 0;
    if (p->deadline)
        return p->deadline > now && p->deadline - now <= WRITE_CYCLES &&
               (!s->active || s->phase == DEVICE);
    return s->active && s->phase == DATA && !s->reading &&
           p->base == (s->addr & ~(chip->page_bytes - 1));
}

unsigned serial_eeprom_advance(SerialEeprom *s, uint8_t *array, uint64_t now)
{
    SerialEepromPage *p = &s->program;
    if (!p->deadline || now < p->deadline) return 0;
    unsigned count = 0;
    for (unsigned i = 0; p->valid; ++i, p->valid >>= 1) {
        if (p->valid & 1) {
            array[p->base + i] = p->data[i];
            ++count;
        }
    }
    *p = (SerialEepromPage){0};
    return count;
}

static SerialEepromEvent stop(SerialEeprom *s, uint64_t now)
{
    SerialEepromPage *p = &s->program;
    if (!p->valid || p->deadline) return EE_STOP;
    const SerialEepromGeometry *chip = &s->chip;
    /* WP inhibits programming of the selected range. On the ST device
     * WC has already gated data acknowledgment in receive_byte(). */
    int wp = !!(s->port & s->drive & chip->control_mask);
    if (!s->active || s->bit > 1 ||
        (wp && (chip->control == SERIAL_WP_ALL ||
                (chip->control == SERIAL_WP_UPPER_QUARTER &&
                 p->base >= chip->size * 3u / 4u)))) {
        *p = (SerialEepromPage){0};
        return EE_DISCARD;
    }
    p->deadline = now + WRITE_CYCLES;
    return EE_PROGRAM;
}

/* On the falling edge after eight bits, decide whether to drive ACK
 * through the ninth high clock. The address byte of a read is still a
 * master write. Only subsequent bytes are acknowledged by the master. */
static SerialEepromEvent receive_byte(SerialEeprom *s)
{
    const SerialEepromGeometry *chip = &s->chip;
    if (!chip->size) return EE_NACK;
    unsigned mask = chip->size - 1;
    uint8_t byte = s->shift;
    SerialEepromPage *p = &s->program;
    switch (s->phase) {
    case DEVICE:
        /* 24C16 selects blocks with bits 3..1. Two-byte parts on these
         * boards have select code zero. A busy chip releases SDA. */
        if ((byte & (chip->address_bytes == 1 ? 0xf0 : 0xfe)) != 0xa0 || p->deadline)
            return EE_NACK;
        s->page = (byte >> 1) & 7;
        s->reading = byte & 1;
        s->phase = s->reading ? DATA : ADDRESS;
        return EE_SELECTED;
    case ADDRESS:
        if (chip->address_bytes == 2) {
            s->page = byte;
            s->phase = ADDRESS_LOW;
            break;
        }
        /* fall through */
    case ADDRESS_LOW:
        s->addr = ((s->page << 8) | byte) & mask;
        s->phase = DATA;
        return EE_ADDRESS;
    case DATA: {
        if (chip->control == SERIAL_WC_ALL && (s->wc & chip->control_mask))
            return EE_PROTECTED;
        unsigned page_mask = chip->page_bytes - 1;
        unsigned slot = s->addr & page_mask;
        p->base = s->addr & ~page_mask;
        p->data[slot] = byte;
        p->valid |= UINT64_C(1) << slot;
        s->addr = p->base | ((slot + 1) & page_mask);
        break;
    }
    }
    return EE_NONE;
}

static void rising(SerialEeprom *s, const uint8_t *array, unsigned sda)
{
    if (s->bit == 8) {
        ++s->bit;
        if (s->rdack) {
            /* Even the final byte, followed by NACK, advances the
             * current-address pointer. Sequential reads cross pages. */
            s->addr = (s->addr + 1) & (s->chip.size - 1);
            if (sda) s->active = 0;
        }
        return;
    }
    if (s->bit >= 8) return;
    s->rdack = s->reading && s->phase == DATA;
    if (s->rdack)
        s->rbit = (array[s->addr] >> (7 - s->bit)) & 1;
    else
        s->shift = (uint8_t)((s->shift << 1) | sda);
    ++s->bit;
}

SerialEepromEvent serial_eeprom_write(SerialEeprom *s, const uint8_t *array,
                                      uint64_t now, uint8_t off, uint8_t v)
{
    SerialEepromEvent event = EE_NONE;
    if (off == 0x24) {
        s->drive = v;
        if (s->active && s->phase != DATA) s->wc |= s->port & v;
        return event;
    }
    unsigned scl = (v >> s->chip.scl_bit) & 1;
    unsigned sda = !!(v & sda_mask(s));
    unsigned driving = s->drive & sda_mask(s);
    s->port = v;
    if (s->active && s->phase != DATA) s->wc |= v & s->drive;
    if (driving && scl && s->scl && s->sda != sda) {
        if (!sda) {
            /* A repeated START abandons a page load. A write cycle
             * already launched by a previous STOP is independent. */
            if (s->program.valid && !s->program.deadline)
                s->program = (SerialEepromPage){0};
            s->active = 1;
            s->phase = DEVICE;
            s->bit = s->shift = s->reading = s->rdack = 0;
            s->wc = v & s->drive;
            event = EE_START;
        } else {
            event = stop(s, now);
            s->active = 0;
        }
    } else if (s->active && scl && !s->scl) {
        rising(s, array, !driving || sda);
    } else if (s->active && !scl && s->scl) {
        if (s->bit == 8 && !s->rdack) {
            event = receive_byte(s);
            if (event == EE_NACK || event == EE_PROTECTED) s->active = 0;
        } else if (s->bit == 9)
            s->bit = 0;
    }
    s->scl = scl;
    s->sda = sda;
    return event;
}

int serial_eeprom_sda(const SerialEeprom *s)
{
    /* Open drain. An addressed chip can pull down a released line, or
     * a master output set high. It never overrides a master's zero. */
    if ((s->drive & sda_mask(s)) && !s->sda) return 0;
    if (!s->active) return 1;
    if (s->bit == 9 || (s->bit == 8 && !s->scl)) return s->rdack;
    return s->rdack && s->bit ? s->rbit : 1;
}
