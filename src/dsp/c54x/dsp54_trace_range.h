#ifndef DSP54_TRACE_RANGE_H
#define DSP54_TRACE_RANGE_H

#include <errno.h>
#include <stdint.h>
#include <stdlib.h>

static inline int dsp54_trace_range_parse_u64_pair(const char *text,
                                                    uint64_t *lo_out,
                                                    uint64_t *hi_out)
{
    const char *comma;
    const char *p;
    char *end;
    unsigned long long lo;
    unsigned long long hi;

    if (!text || !lo_out || !hi_out)
        return 0;
    comma = text;
    while (*comma && *comma != ',') {
        if (*comma < '0' || *comma > '9')
            return 0;
        ++comma;
    }
    if (comma == text || *comma != ',' || !comma[1])
        return 0;
    for (p = comma + 1; *p; ++p) {
        if (*p < '0' || *p > '9')
            return 0;
    }

    errno = 0;
    lo = strtoull(text, &end, 10);
    if (errno == ERANGE || end != comma || lo > UINT64_MAX)
        return 0;
    errno = 0;
    hi = strtoull(comma + 1, &end, 10);
    if (errno == ERANGE || end == comma + 1 || *end || hi > UINT64_MAX ||
        lo > hi)
        return 0;

    *lo_out = (uint64_t)lo;
    *hi_out = (uint64_t)hi;
    return 1;
}

#endif
