#ifndef DCT3_SERVICES_IMEI14_H
#define DCT3_SERVICES_IMEI14_H

// Fallback text holds exactly the 14 ASCII digits preceding the check digit.
static inline int imei14_valid(const char* s) {
    if (!s) return 0;
    for (int i = 0; i < 14; ++i)
        if (s[i] < '0' || s[i] > '9') return 0;
    return s[14] == '\0';
}

#endif
