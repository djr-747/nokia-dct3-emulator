/* Private wire-codec seams shared by the envelope and SMS body modules. */
#ifndef GSM_LINK_WIRE_INTERNAL_H
#define GSM_LINK_WIRE_INTERNAL_H
#include "net/gsm_link_wire.h"
#ifndef JSMN_H
#define JSMN_HEADER
#include "jsmn.h"
#undef JSMN_HEADER
#endif
typedef struct {
    const char *js;
    const jsmntok_t *toks;
    unsigned count;
} GsmLinkWireCursor;

typedef struct {
    char *buf;
    unsigned cap;
    unsigned len;
    int ok;
} GsmLinkWireOut;


int gsm_link_wire_i_streq_n(const char *, const char *, size_t);
int gsm_link_wire_i_tok_span(const GsmLinkWireCursor *, unsigned, const char **, size_t *);
int gsm_link_wire_i_obj_find(const GsmLinkWireCursor *, unsigned, const char *, size_t);
int gsm_link_wire_i_copy_string(const GsmLinkWireCursor *, unsigned, char *, unsigned);
int gsm_link_wire_i_parse_u64str(const GsmLinkWireCursor *, unsigned, uint64_t *);
int gsm_link_wire_i_copy_hex32z(const GsmLinkWireCursor *, unsigned, char [33]);
int gsm_link_wire_i_parse_retry01(const GsmLinkWireCursor *, unsigned, int *);
int gsm_link_wire_i_exact_keys(const GsmLinkWireCursor *, unsigned, const char *const *, unsigned);
void gsm_link_wire_i_w_putc(GsmLinkWireOut *, char);
void gsm_link_wire_i_w_puts(GsmLinkWireOut *, const char *);
void gsm_link_wire_i_w_str(GsmLinkWireOut *, const char *);
void gsm_link_wire_i_w_qstr(GsmLinkWireOut *, const char *, const char *);
void gsm_link_wire_i_w_qu64(GsmLinkWireOut *, const char *, uint64_t);
void gsm_link_wire_i_w_uint_field(GsmLinkWireOut *, const char *, uint64_t);
int gsm_link_wire_i_w_valid_hex32(const char *);
int gsm_link_wire_sms_parse(const GsmLinkWireCursor *, unsigned, GsmLinkWireMsg *);
int gsm_link_wire_sms_emit(GsmLinkWireOut *, const GsmLinkWireMsg *);
#endif
