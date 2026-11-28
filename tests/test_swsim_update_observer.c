#include "sim_swsim.h"

#include <assert.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#define SWSIM_FS_DEFAULT_PATH "/tmp/dct3_swsim.swiccfs"

static const char *expected_fs_out_path(void)
{
    const char *path = getenv("SWSIM_FS_OUT");
    return path && *path ? path : SWSIM_FS_DEFAULT_PATH;
}

static int apdu_data(const uint8_t *cmd, int len, uint8_t *out, int out_cap,
                     uint8_t *sw1, uint8_t *sw2)
{
    return swsim_backend_apdu(cmd, len, out, out_cap, sw1, sw2);
}

static int apdu(const uint8_t *cmd, int len, uint8_t *sw1, uint8_t *sw2)
{
    uint8_t response[256];
    return apdu_data(cmd, len, response, (int)sizeof response, sw1, sw2);
}

int main(void)
{
    static const uint8_t select_telecom[] = {
        0xA0, 0xA4, 0x00, 0x00, 0x02, 0x7F, 0x10
    };
    static const uint8_t select_sms[] = {
        0xA0, 0xA4, 0x00, 0x00, 0x02, 0x6F, 0x3C
    };
    static const uint8_t read_sms_record[] = {
        0xA0, 0xB2, 0x01, 0x04, 0xB0
    };
    uint8_t update[5 + 176];
    uint8_t update_after_boundary[5 + 176];
    uint8_t sw1 = 0, sw2 = 0;

    /* GSM SELECT returns 9Fxx: the FCP is pending behind GET RESPONSE, but
     * this is still a successful selection for the update observer. */
    assert(apdu(select_telecom, (int)sizeof select_telecom, &sw1, &sw2) == 0);
    assert(sw1 == 0x9F && sw2 != 0);
    assert(apdu(select_sms, (int)sizeof select_sms, &sw1, &sw2) == 0);
    assert(sw1 == 0x9F && sw2 != 0);
    assert(swsim_backend_update_serial() == 0);

    update[0] = 0xA0;
    update[1] = 0xDC;
    update[2] = 0x01; /* record 1 */
    update[3] = 0x04; /* absolute/current mode */
    update[4] = 176;
    for (unsigned i = 0; i < 176; ++i)
        update[5 + i] = (uint8_t)(0x40u + (i * 37u) % 0xB0u);

    assert(apdu(update, (int)sizeof update, &sw1, &sw2) == 0);
    assert(sw1 == 0x90 && sw2 == 0x00);
    assert(swsim_backend_update_serial() == 1);

    uint16_t fid = 0;
    uint8_t update_record = 0;
    const uint8_t *payload = NULL;
    uint16_t payload_len = 0;
    assert(swsim_backend_last_update(&fid, &update_record, &payload, &payload_len));
    assert(fid == 0x6F3C);
    assert(update_record == 1);
    assert(payload_len == 176);
    assert(!memcmp(payload, update + 5, payload_len));

    uint8_t cla = 0, ins = 0, p1 = 0, p2 = 0;
    assert(swsim_backend_last_update_apdu(&cla, &ins, &p1, &p2));
    assert(cla == update[0] && ins == update[1] && p1 == update[2] &&
           p2 == update[3]);

    /* Save the card, then cross both boundary types.  Observer state must be
     * fresh while the EF_SMS record itself remains persistent. */
    uint8_t *snapshot = NULL;
    int snapshot_len = 0;
    assert(swsim_backend_snapshot(&snapshot, &snapshot_len) > 0);
    assert(snapshot && snapshot_len > 0);
    /* No override keeps the historical /tmp path; an override must be the
     * writable stage used by init and snapshot. This test runs in both modes. */
    assert(access(expected_fs_out_path(), F_OK) == 0);

    swsim_backend_new_boot();
    assert(swsim_backend_writes() == 0);
    assert(swsim_backend_update_serial() == 0);
    assert(!swsim_backend_last_update(NULL, NULL, NULL, NULL));
    assert(apdu(select_sms, (int)sizeof select_sms, &sw1, &sw2) == 0);
    assert(sw1 == 0x9F && sw2 != 0);
    uint8_t record_data[256];
    int record_len = apdu_data(read_sms_record, (int)sizeof read_sms_record,
                               record_data, (int)sizeof record_data, &sw1, &sw2);
    assert(sw1 == 0x90 && sw2 == 0x00);
    assert(record_len == 176);
    assert(!memcmp(record_data, update + 5, 176));
    assert(swsim_backend_writes() == 0);
    assert(swsim_backend_update_serial() == 0);

    /* A card-only remount also starts a new observer epoch; it must not lose
     * the previously written EF_SMS record. */
    assert(swsim_backend_card_restore(snapshot, snapshot_len));
    assert(swsim_backend_writes() == 0);
    assert(swsim_backend_update_serial() == 0);
    assert(!swsim_backend_last_update(NULL, NULL, NULL, NULL));
    assert(apdu(select_sms, (int)sizeof select_sms, &sw1, &sw2) == 0);
    assert(sw1 == 0x9F && sw2 != 0);
    record_len = apdu_data(read_sms_record, (int)sizeof read_sms_record,
                           record_data, (int)sizeof record_data, &sw1, &sw2);
    assert(sw1 == 0x90 && sw2 == 0x00 && record_len == 176);
    assert(!memcmp(record_data, update + 5, 176));

    /* The first genuine firmware SELECT+UPDATE after the boundary is the only
     * update observed in the new epoch and is attributed to that new EF. */
    memcpy(update_after_boundary, update, sizeof update_after_boundary);
    update_after_boundary[5] ^= 0x5Au;
    assert(apdu(update_after_boundary, (int)sizeof update_after_boundary,
                &sw1, &sw2) == 0);
    assert(sw1 == 0x90 && sw2 == 0x00);
    assert(swsim_backend_update_serial() == 1);
    assert(swsim_backend_writes() == 1);
    fid = 0;
    update_record = 0;
    payload_len = 0;
    assert(swsim_backend_last_update(&fid, &update_record, &payload, &payload_len));
    assert(fid == 0x6F3C && update_record == 1 && payload_len == 176);
    assert(!memcmp(payload, update_after_boundary + 5, payload_len));
    return 0;
}
