#ifndef DSP54_RF_TRACE_CONFIG_H
#define DSP54_RF_TRACE_CONFIG_H

#include <errno.h>
#include <stdint.h>
#include <stdlib.h>

/* Both RF traces require a complete, unsigned base-0 option. Leave the
 * destination unchanged on failure so each observer can apply its policy. */
static inline int rf_trace_parse_u64(const char *text, uint64_t *out)
{
    char *end;
    unsigned long long value;

    if (!text || !*text || !out || *text == '-' || *text == '+' ||
        *text == ' ' || (*text >= '\t' && *text <= '\r'))
        return 0;
    errno = 0;
    value = strtoull(text, &end, 0);
    if (errno == ERANGE || end == text || *end != '\0')
        return 0;
    *out = (uint64_t)value;
    return 1;
}

#endif
