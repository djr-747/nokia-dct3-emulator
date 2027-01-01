/* Synthetic 6090 command streams. Optional stock-ROM replay accepts
 * BE16 length + payload records on stdin, emits 504 page bytes per list. */
#include "hw/display/display.h"
#include "models/mcu_id.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static DisplayState init(void)
{
    DisplayState d = {0};
    DisplayGeometry geo = {DISPLAY_CTRL_RTE2HJ, 84, 48, 6, 0, 0};
    display_init(&d, &geo);
    return d;
}

static void check(void)
{
    DisplayState d = init();
    const uint8_t lights[] = {0x36,12,0,0x7c,52,5,12,91};
    display_rte2hj(&d, lights, sizeof lights, NULL, 0, 0);
    assert(d.handset.light == 52 && !d.data_writes);
    const uint8_t invalid[] = {0x36,12,0,0x7c,101,5,12,91};
    display_rte2hj(&d, invalid, sizeof invalid, NULL, 0, 0);
    assert(d.handset.rejected == 1 && d.handset.light == 52);
    const uint8_t off[] = {0x36,12,0,0x80,0,0,84,48};
    display_rte2hj(&d, off, sizeof off, NULL, 0, 0);
    assert(!d.handset.light && !d.data_writes);
    d = init();
    const uint8_t bitmap[] = {0x36,12,0,0x90,0x6c,82,39,0,0,0,0,1,9,3,
                              0x81,0x10,0xff,1,1,1,0x78,0xa4,0x55};
    display_rte2hj(&d, bitmap, sizeof bitmap, NULL, 0, 0);
    assert(!d.handset.rejected && d.handset.refreshes == 1);
    assert(mad2_lcd_px(&d, 82, 39) && mad2_lcd_px(&d, 82, 46) && mad2_lcd_px(&d, 82, 47));
    assert(!mad2_lcd_px(&d, 83, 39) && mad2_lcd_px(&d, 83, 43) && mad2_lcd_px(&d, 83, 47));
    assert(!mad2_lcd_px(&d, 0, 47) && !d.fb[84 * 6]);
    DisplayState before = d;
    /* Withhold even one byte through the A4 terminator. */
    for (unsigned n = 0; n <= sizeof bitmap - 2; ++n) {
        display_rte2hj(&d, bitmap, n, NULL, 0, 0);
        assert(d.handset.rejected == n + 1 && d.cmd_writes == before.cmd_writes);
        assert(d.data_writes == before.data_writes && !memcmp(d.fb, before.fb, sizeof d.fb));
    }
    const uint8_t rollback[] = {0x36,12,0,0x90,0x74,0,0,84,48,0xfe,0xa4};
    display_rte2hj(&d, rollback, sizeof rollback, NULL, 0, 0);
    assert(d.handset.last_bad == 0xfe && !memcmp(d.fb, before.fb, sizeof d.fb));
    const uint8_t malformed[] = {0x36,12,0,0x98,0,1,6,255,1,0,0,0};
    display_rte2hj(&d, malformed, sizeof malformed, NULL, 0, 0);
    assert(d.handset.last_bad == 0x98 && !memcmp(d.fb, before.fb, sizeof d.fb));
    const uint8_t missing[] = {0x36,12,0,0x70,0,0,0,0,0,0,1,49};
    display_rte2hj(&d, missing, sizeof missing, NULL, 0, 0);
    assert(d.handset.last_bad == 0x70 && !memcmp(d.fb, before.fb, sizeof d.fb));
    const uint8_t area[] = {0x36,12,0,0x7e,82,39,2,99,0x11,0xff};
    display_rte2hj(&d, area, sizeof area, NULL, 0, 0);
    uint8_t blank[84 * 6] = {0};
    assert(!memcmp(d.fb, blank, sizeof blank));
    const uint8_t crop[] = {0x36,12,0,0x6c,1,2,1,1,1,2,1,8,2,0xff,0x02};
    display_rte2hj(&d, crop, sizeof crop, NULL, 0, 0);
    assert(mad2_lcd_px(&d, 1, 2) && !mad2_lcd_px(&d, 1, 3) && !mad2_lcd_px(&d, 2, 2));
    assert(d.fb[1] == 4);
    display_init(&d, &d.geo);
    assert(!d.handset.rejected && !d.data_writes && !d.handset.refreshes);
    const uint8_t track[] = {0x36,12,0,0x90,0x64,2,81,7,81,36,1,1,0x78,0xa4};
    display_rte2hj(&d, track, sizeof track, NULL, 0, 0);
    assert(!d.handset.rejected && d.handset.refreshes == 1);
    for (unsigned y = 0; y < 48; ++y)
        assert(!!mad2_lcd_px(&d, 81, y) == (y >= 7 && y <= 36));
    const uint8_t diagonal[] = {0x36,12,0,0x64,2,90,52,81,43,1,4};
    display_rte2hj(&d, diagonal, sizeof diagonal, NULL, 0, 0);
    for (unsigned x = 81; x < 84; ++x)
        assert(mad2_lcd_px(&d, x, x - 38));
    display_rte2hj(&d, diagonal, sizeof diagonal - 1, NULL, 0, 0);
    assert(d.handset.last_bad == 0x64 && mad2_lcd_px(&d, 81, 43));
    display_init(&d, &d.geo);
    const uint8_t border[] = {0x36,12,0,0x68,2,1,1,0,7,84,8,2};
    display_rte2hj(&d, border, sizeof border, NULL, 0, 0);
    assert(!d.handset.rejected && !mad2_lcd_px(&d, 0, 7));
    assert(mad2_lcd_px(&d, 1, 8) && mad2_lcd_px(&d, 2, 7));
    assert(!mad2_lcd_px(&d, 2, 9) && mad2_lcd_px(&d, 83, 10));
    assert(mad2_lcd_px(&d, 80, 14) && !mad2_lcd_px(&d, 80, 15));
    const uint8_t modes[] = {0x36,12,0,0x90,0x7e,0,0,3,1,1,0x7e,2,0,3,1,4,
                             0x7e,0,0,1,1,0x18,0x7e,4,0,1,1,2,0xa4};
    display_rte2hj(&d, modes, sizeof modes, NULL, 0, 0);
    assert(!mad2_lcd_px(&d, 0, 0) && mad2_lcd_px(&d, 1, 0));
    assert(!mad2_lcd_px(&d, 2, 0) && mad2_lcd_px(&d, 3, 0) && mad2_lcd_px(&d, 4, 0));
}

static void replay(const char *path)
{
    uint32_t size = 2u << 20;
    uint8_t *flash = malloc(size);
    FILE *f = fopen(path, "rb");
    assert(f && flash && fread(flash, 1, size, f) == size && getc(f) == EOF);
    fclose(f);
    DisplayState d = init();
    int hi;
    while ((hi = getchar()) != EOF) {
        int lo = getchar();
        if (hi == 0 && lo == 0) {
            d = init();
            continue;
        }
        uint8_t packet[544];
        unsigned n = 256u * hi + lo;
        assert(lo >= 0 && n <= sizeof packet && fread(packet, 1, n, stdin) == n);
        display_rte2hj(&d, packet, n, flash, size, DCT3_MCU_BASE);
        if (d.handset.rejected) {
            fprintf(stderr, "Rejected display command %02x\n", d.handset.last_bad);
            abort();
        }
        assert(fwrite(d.fb, 1, 84 * 6, stdout) == 84 * 6);
    }
    free(flash);
    assert(!ferror(stdin) && !ferror(stdout));
}

int main(int argc, char **argv)
{
    check();
    if (argc == 2)
        replay(argv[1]);
    else
        puts("6090 display tests passed");
    return 0;
}
