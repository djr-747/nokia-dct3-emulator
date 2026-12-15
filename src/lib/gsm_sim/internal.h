#ifndef GSM_SIM_INTERNAL_H
#define GSM_SIM_INTERNAL_H
#include "gsm_sim.h"
#include <string.h>

#define SIM_MF 0x3F00u
#define SIM_GSM 0x7F20u
#define SIM_DCS1800 0x7F21u
#define SIM_TELECOM 0x7F10u
#define SIM_OK 0x9000u

const SimFile *sim_find(const SimMedia *media, uint16_t df, uint16_t fid);
int sim_directory(const SimMedia *media, uint16_t df);
int sim_add_file(SimMedia *media, uint16_t df, uint16_t fid,
                 unsigned size, unsigned kind, unsigned record_size,
                 unsigned invalid, const uint8_t *data);
int sim_code_valid(const uint8_t *digits, unsigned minimum);
void sim_media_defaults(SimMedia *media);
int sim_import_legacy(SimMedia *media, const uint8_t *data, size_t size);
uint16_t sim_toolkit_command(SimCard *card, const uint8_t *cmd, uint8_t *out,
                             unsigned *len);
int sim_toolkit_valid(const SimCard *card);
#endif
