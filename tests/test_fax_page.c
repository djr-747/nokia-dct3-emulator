#include "host/fax_page.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static void bits(FaxPage *page, const char *text)
{
    while (*text)
        fax_page_bit(page, *text++ == '1');
}

#define EOL "000000000001"
#define RTC EOL EOL EOL EOL EOL EOL
#define WHITE_1728 "010011011" "00110101"
#define BLACK_1728 "00110101" "0000001100101" "0000110111"

int main(void)
{
    FaxPage page;
    fax_page_reset(&page);
    bits(&page, "0000" EOL WHITE_1728 EOL BLACK_1728 EOL);
    assert(page.lines == 2 && !fax_page_complete(&page));
    /* 1664 white, 64 black. The last terminal code is followed by fill. */
    bits(&page, "011000" "00110101" "0000001111" "0000110111" "0000" RTC);
    assert(fax_page_complete(&page) && page.lines == 3);
    for (unsigned x = 0; x < FAX_WIDTH / 8; ++x) {
        assert(page.rows[0][x] == 0);
        assert(page.rows[1][x] == 255);
        assert(page.rows[2][x] == (x < 208 ? 0 : 255));
    }
    fax_page_reset(&page);
    bits(&page, EOL "010011011" "000111" RTC); /* 1729 */
    assert(page.invalid && !fax_page_complete(&page));
    fax_page_reset(&page);
    bits(&page, EOL "011000" "00110101" RTC); /* 1664 */
    assert(page.invalid && !fax_page_complete(&page));
    fax_page_reset(&page);
    bits(&page, EOL WHITE_1728 EOL EOL EOL EOL EOL);
    assert(!fax_page_complete(&page));
    fax_page_reset(&page);
    bits(&page, EOL);
    for (unsigned i = 0; i < FAX_MAX_LINES; ++i)
        bits(&page, WHITE_1728 EOL);
    assert(page.lines == FAX_MAX_LINES && !page.invalid);
    bits(&page, WHITE_1728 RTC);
    assert(page.invalid && !fax_page_complete(&page));
    puts("Group 3 scan lines, fill, page boundaries and invalid widths passed");
    return 0;
}
