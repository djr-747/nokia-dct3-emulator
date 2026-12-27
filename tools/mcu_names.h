#ifndef DCT3_TOOL_MCU_NAMES_H
#define DCT3_TOOL_MCU_NAMES_H
#include <string.h>

// type code -> marketing name. Identity only: no geometry or record layout depends
// on this table, so an unknown code is harmless (the tool still works, unnamed).
static inline const char* model_name_of_type(const char* t) {
    static const struct { const char* code; const char* name; } map[] = {
        { "NHM-2", "3410" }, { "NHM-3", "6250" }, { "NHM-5", "3310" }, { "NHM-6", "3330" },
        { "NHM-9", "3350" }, { "NSM-1", "6150" }, { "NSM-2", "8850" }, { "NSM-3", "8210" },
        { "NSM-3D","8250" }, { "NSM-4", "8855" }, { "NSM-5", "5210" }, { "NSE-1", "5110" },
        { "NSE-2", "5110i"}, { "NSE-3", "6110" }, { "NSE-5", "7110" }, { "NSE-6", "8810" },
        { "NSE-8", "3210" }, { "NSB-1", "5190" }, { "NSB-3", "6190" }, { "NSB-6", "8890" },
        { "NSB-7", "8290" }, { "NSK-1", "5130" }, { "NSK-3", "6130" }, { "NPE-3", "6210" },
        { "NPB-1", "3390" }, { "NPB-1BB", "3395" },
        { "NAM-1", "3610" }, { "NPM-5", "5510" }, { "NAM-2", "2100" }, { "NME-3", "6090" },
    };
    for (size_t i = 0; i < sizeof map / sizeof map[0]; i++)
        if (strcmp(map[i].code, t) == 0) return map[i].name;
    return NULL;
}

#endif
