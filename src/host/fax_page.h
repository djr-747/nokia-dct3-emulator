#ifndef DCT3_HOST_FAX_PAGE_H
#define DCT3_HOST_FAX_PAGE_H

#include <stdbool.h>
#include <stdint.h>

/* T.4, basic A4 width and standard vertical resolution. Keep a little
 * more than 297 mm at 3.85 lines/mm. The caller owns storage per call. */
enum { FAX_WIDTH = 1728, FAX_MAX_LINES = 1152 };

typedef struct FaxPage {
    uint8_t rows[FAX_MAX_LINES][FAX_WIDTH / 8];
    unsigned lines, column, makeup, zeros, eols;
    uint16_t prefix;
    bool started, black, invalid;
} FaxPage;

void fax_page_reset(FaxPage *page);
void fax_page_bit(FaxPage *page, unsigned bit);
bool fax_page_complete(const FaxPage *page);
bool fax_page_save(const FaxPage *page, const char *path);

#endif
