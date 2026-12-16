/* Standalone, allocation-free GSM test card. The host owns the storage.
 * The structs below expose storage sizes and read-only observations. They
 * are not the save format. Mutate the card only through this interface. */
#ifndef GSM_SIM_H
#define GSM_SIM_H
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    SIM_SMS_RECORDS = 15,
    SIM_MAX_FILES = 128,
    SIM_STORAGE = 8192,
    SIM_RESPONSE_MAX = 258,       /* response bytes including SW1 and SW2 */
    SIM_IMAGE_MAX = 11264,        /* upper bound for either native writer */
    SIM_IMPORT_MAX = 65536        /* includes legacy runtime envelopes */
};

typedef enum {
    SIM_PROFILE_DEFAULT,          /* historical Australian test fixture */
    SIM_PROFILE_TELSTRA,
    SIM_PROFILE_OPTUS
} SimProfile;

typedef enum {
    SIM_TRANSPARENT = 0,
    SIM_LINEAR = 1,
    SIM_CYCLIC = 3
} SimStructure;

typedef struct {
    uint16_t df, fid, offset, size;
    uint8_t structure, record_size, invalid;
} SimFile;

typedef struct {
    uint8_t pin[8], puk[8];       /* ASCII digits, padded with FF */
    uint8_t tries, puk_tries, enabled;
} SimCode;

typedef struct {
    SimCode codes[2];
    uint8_t key[16];              /* emulator test subscriber only */
    uint8_t application;          /* on-card services, 0 for the original profile */
    uint16_t count, used;
    SimFile files[SIM_MAX_FILES]; /* sorted by (df, fid) */
    uint8_t bytes[SIM_STORAGE];
} SimMedia;

typedef struct {
    uint8_t number, installed, fetched, length;
    uint8_t command[128];          /* current proactive BER-TLV */
} SimToolkit;

typedef struct {
    uint16_t df, ef;
    uint8_t record;               /* one-based, zero means no current record */
    uint8_t verified;             /* bit per CHV */
    uint8_t first;                /* implicit MF response after activation */
    uint8_t pending_len, pending[255];
    uint8_t terminal_len, terminal[255];
    SimToolkit toolkit;
} SimSession;

typedef struct {
    uint32_t serial;
    uint16_t df, fid;
    uint8_t header[4], record, len, data[255];
} SimUpdate;

typedef struct {
    SimMedia media;
    SimSession session;
    SimUpdate update;             /* most recent successful terminal UPDATE */
    uint32_t writes;              /* includes changes to retry counters */
} SimCard;

/* Initialise or replace a card with an independent test profile. A reset
 * clears the selected file, verification and pending response only. */
int sim_init(SimCard *card, SimProfile profile);
/* Provision a new blank card with 1..SIM_SMS_RECORDS slots, e.g. for
 * storage-full testing. Existing images keep their original geometry. */
int sim_init_with_sms_records(SimCard *card, SimProfile profile, unsigned records);
void sim_reset(SimCard *card);
void sim_destroy(SimCard *card);
/* An observer epoch belongs to a host run. It never modifies media. */
void sim_begin_epoch(SimCard *card);

/* A nonzero result means P3 specifies bytes to send to the card. */
int sim_command_takes_data(uint8_t ins);

/* Execute a complete T=0 command (5 byte header, optional data). Response
 * buffer must hold SIM_RESPONSE_MAX bytes. Returns length INCLUDING SW1/SW2,
 * or -1 on a caller error. The reader owns procedure bytes and timing. */
int sim_transceive(SimCard *card, const uint8_t *command, size_t length,
                   uint8_t *response, size_t capacity);

/* Portable card images start a new session. A snapshot also saves the exact
 * in-flight session, response cursor and update observer. Writers return
 * bytes written or zero. Readers return 1 on success. A rejected image
 * leaves the destination unchanged. Input/output must not alias the card. */
size_t sim_image_size(const SimCard *card);
size_t sim_save(const SimCard *card, uint8_t *out, size_t capacity);
/* Export a test card with a two-digit-MNC home PLMN and encoded EF_SPN.
 * Pass NULL for the PLMN to change only the provider. Leaves the running
 * session and its original card untouched. */
size_t sim_save_network(const SimCard *card, const uint8_t plmn[3], const uint8_t spn[17],
                        uint8_t *out, size_t capacity);
int sim_load(SimCard *card, const uint8_t *data, size_t length);
size_t sim_snapshot_size(const SimCard *card);
size_t sim_snapshot_save(const SimCard *card, uint8_t *out, size_t capacity);
int sim_snapshot_restore(SimCard *card, const uint8_t *data, size_t length);

/* Profile provisioning. These do not change the selected file or generate
 * terminal UPDATE events. The returned view expires on card mutation. */
const uint8_t *sim_file_data(const SimCard *card, uint16_t df, uint16_t fid,
                             size_t *length);
/* Validate a length-prefixed GSM EF_IMSI. An optional output receives
 * a zero-terminated decimal identity only on success. */
int sim_decode_imsi(const uint8_t *ef, size_t n, char out[16]);
int sim_set_binary(SimCard *card, uint16_t df, uint16_t fid,
                   const uint8_t *data, size_t length);
int sim_set_code(SimCard *card, unsigned index, const char *pin,
                 const char *puk, int enabled);
void sim_set_test_key(SimCard *card, const uint8_t key[16]);
void sim_auth_vector(const uint8_t key[16], const uint8_t challenge[16],
                     uint8_t response[12]);

#ifdef __cplusplus
}
#endif
#endif
