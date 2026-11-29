/* Host-facing swSIM bridge API.
 *
 * The card image is swICC's D3SWSIM envelope (filesystem bytes plus optional
 * whole-machine runtime state). Card-only restore mounts the filesystem with
 * fresh T=0/card-selection runtime while preserving every persistent EF,
 * including EF_LOCI and EF_SMS.
 */
#ifndef DCT3_SWSIM_BRIDGE_H
#define DCT3_SWSIM_BRIDGE_H

#include <stdint.h>

/* Card-FS staging path: SWSIM_FS_OUT remains the explicit override; the
 * legacy SWSIM_FS_PATH name is accepted as a compatibility override.  When
 * neither is set, use /tmp while writable and the workspace-local tmp/
 * fallback otherwise.  Resolution is latched for one process. */
const char *swsim_pick_fs_path(const char *env, int tmp_writable);
const char *swsim_fs_path(void);
void swsim_fs_path_reset(void);
void swsim_backend_provision_gsm_ki(const uint8_t ki[16]);
/* Stateless COMP128 evaluation for a network-owned subscriber record. */
void swsim_gsm_auth_vector(const uint8_t ki[16], const uint8_t rand[16],
                           uint8_t sres_kc[12]);

int swsim_backend_apdu(const uint8_t *apdu, int apdu_len,
                       uint8_t *out, int out_cap,
                       uint8_t *sw1, uint8_t *sw2);
/* The returned snapshot buffer remains owned by the backend and is valid only
 * until the next swsim_backend_snapshot call. Callers must not free it. */
int swsim_backend_snapshot(uint8_t **buf, int *len);
int swsim_backend_restore(const uint8_t *buf, int len);
int swsim_backend_restore_ex(const uint8_t *buf, int len, int keep_state);
/* Restore only persistent card media. Runtime APDU/selection state is reset;
 * no EF is wiped. */
int swsim_backend_card_restore(const uint8_t *buf, int len);
/* Start a fresh firmware-run observer epoch without changing persistent EFs. */
void swsim_backend_new_boot(void);
int swsim_backend_write_ef(uint16_t df, uint16_t fid,
                           const uint8_t *data, int len);
unsigned swsim_backend_writes(void);
/* Read-only observer of the most recent firmware-owned EF update. The returned
 * payload remains backend-owned until the next APDU; callers must copy it if
 * they need it after another card operation. */
unsigned swsim_backend_update_serial(void);
int swsim_backend_last_update(uint16_t *fid, uint8_t *record,
                               const uint8_t **data, uint16_t *len);
int swsim_backend_last_update_apdu(uint8_t *cla, uint8_t *ins,
                                   uint8_t *p1, uint8_t *p2);

#endif
