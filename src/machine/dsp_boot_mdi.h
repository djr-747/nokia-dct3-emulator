#ifndef DCT3_DSP_BOOT_MDI_H
#define DCT3_DSP_BOOT_MDI_H

#include "dsp/c54x/dsp54_bridge_cobba.h"
#include "machine/dsp_boot_csd.h"
#include <stdbool.h>
#include <stdint.h>

#define BOOT_MDI_SEND_TAIL 0x52u
#define BOOT_MDI_ROM6_CANDIDATES 40u
#define BOOT_MDI_SEND_HEAD 0x53u
#define BOOT_MDI_RECV_TAIL 0xe4u
#define BOOT_MDI_RECV_HEAD 0xe5u
#define BOOT_MDI_IDENTITY_SIZE 16u
#define BOOT_MDI_SIMLOCK_SIZE 52u
#define BOOT_MDI_SELFTEST_SIZE 2u
#define BOOT_MDI_VERSION_SIZE 4u
#define BOOT_MDI_CODE_STATUS_SIZE 4u
#define BOOT_MDI_SCH_DATA_SIZE 4u
#define BOOT_MDI_XCCH_SIZE 23u
#define BOOT_COBBA_COMMAND 0x70u
/* Overlay lives in DSP data RAM above the MCU-accessible HPI aperture. */
#define BOOT_MDI_OVERLAY_BASE 0x2000u
#define BOOT_MDI_OVERLAY_WORDS 0x0800u

typedef struct DspMdiSetup {
    uint16_t parameter;
    uint16_t item_count;
    uint16_t payload[2];
} DspMdiSetup;

typedef struct DspBootRfCalibration {
    uint16_t radio_control;
    uint16_t level_curve[2][18];
    uint16_t level_offset[2];
    uint16_t level_limits[2];
    uint16_t gain_offset;
    uint16_t gain_curve[2][20];
    uint16_t gain_coefficients[12];
    uint16_t power_curve[2][32];
    uint16_t cobba_trim[2];
    uint16_t alternate_offset;
    uint16_t temperature_reference;
    uint16_t temperature_sample;
    uint16_t filter[8][32];
    uint16_t rom6_operation_20[34];
    uint16_t rom6_operation_21[14];
    uint16_t rom6_operation_22[15];
} DspBootRfCalibration;

typedef struct DspBootSearch {
    union {
        struct {
            uint16_t bitmap[32];
            uint16_t channels;
            int16_t minimum_level;
            uint8_t control;
        } rom4;
        struct {
            uint16_t list[80];
            uint8_t cursor;
        } rom6;
    };
    uint8_t pending;
} DspBootSearch;

typedef struct DspBootChannelConfig {
    uint32_t frame_delta;
    uint16_t arfcn;
    uint16_t slot_qs;
    uint16_t flags;
    uint8_t coding;
    uint8_t bsic;
    uint8_t tsc;
    uint8_t logical;
    uint8_t selector;
    uint8_t request_words;
} DspBootChannelConfig;

/* Non-combined CCCH. Block 0 is reserved for access grants on this cell.
 * 0x10 is also used for measurement and 0x1a requests continuous CCCH. */
static inline bool dsp_boot_mdi_paging_channel(const DspBootChannelConfig *config)
{
    return config->logical == 0x60 && config->selector >= 0x11 && config->selector <= 0x18;
}

typedef struct DspBootAccess {
    uint16_t mode;
    uint16_t base_frame;
    uint8_t ra;
    uint8_t count;
} DspBootAccess;

typedef struct DspBootRom4NeighbourRequest {
    uint16_t timing;
    uint16_t arfcn;
    uint16_t slot;
    uint8_t mode;
    uint8_t bsic;
} DspBootRom4NeighbourRequest;

typedef struct DspBootMdi {
    Dsp54CobbaPar parallel;
    DspMdiSetup config_d0;
    DspMdiSetup config_f4;
    DspBootRfCalibration rf;
    DspBootSearch search;
    uint16_t msi_carrier;
    uint16_t neighbour_control;
    uint16_t tx_control[2];
    uint8_t access_tx_power;
    uint8_t traffic_tx_power;
    uint16_t overlay[BOOT_MDI_OVERLAY_WORDS];
    uint8_t seed[4];
    uint8_t algo;
    uint8_t faid_valid;
    uint8_t imei_valid;
    uint8_t simlock_valid;
} DspBootMdi;

typedef struct DspBootAuxControl {
    uint16_t pending;
    uint16_t scale_slow;
    uint16_t scale_fast;
    uint16_t pa1_status;
    uint8_t mode;
    uint8_t edge;
    uint8_t pa0_strobe;
    uint8_t pa2_control_enabled;
} DspBootAuxControl;

enum { BOOT_MDI_CBCH_WORDS = 26 };

typedef struct DspBootCbchSetup {
    uint16_t words[BOOT_MDI_CBCH_WORDS];
} DspBootCbchSetup;

unsigned dsp_boot_mdi_peek_cbch(const uint16_t *shared, DspBootCbchSetup *setup, unsigned version);
bool dsp_boot_mdi_cbch_valid(const DspBootCbchSetup *setup, unsigned version);

/* ROM4 passes each of the four basic-channel blocks to the MCU separately. */
typedef struct DspBootCbchPage {
    uint16_t serial;
    uint16_t topic;
    uint8_t page;
    uint8_t dcs;
    uint8_t next; /* 0 awaiting a header, 1..3 in progress, 4 already delivered */
} DspBootCbchPage;

bool dsp_boot_cbch_page_valid(const DspBootCbchSetup *setup, const DspBootCbchPage *page,
                              unsigned version);
bool dsp_boot_rom4_cbch_skip(DspBootCbchPage *page, uint16_t command);
bool dsp_boot_rom4_cbch_block(const DspBootCbchSetup *setup, DspBootCbchPage *page,
                              const uint8_t data[BOOT_MDI_XCCH_SIZE]);

typedef struct DspBootRom6AuxSetup {
    uint16_t words[4];
    uint16_t pa1_status;
    uint16_t pa2_mask;
    uint16_t pa0c_latch;
    uint8_t count;
    uint8_t edge;
} DspBootRom6AuxSetup;

unsigned dsp_boot_mdi_rom6_aux_setup(DspBootRom6AuxSetup *setup, uint16_t *shared);
unsigned dsp_boot_rom6_aux_setup_step(DspBootRom6AuxSetup *setup);
bool dsp_boot_rom6_aux_setup_valid(const DspBootRom6AuxSetup *setup, unsigned version);
bool dsp_boot_rom6_aux_link_ack(const DspBootRom6AuxSetup *setup, uint8_t *ack);
bool dsp_boot_rom6_mu4_registration_ack(uint16_t *shared, uint8_t *ack);
unsigned dsp_boot_rom6_take_mu4_data(uint16_t *shared, uint8_t *frame, unsigned capacity);
unsigned dsp_boot_rom6_take_mu4_wire(uint16_t *shared, uint8_t *frame, unsigned capacity);
bool dsp_boot_rom6_mu4_retire_ack(uint16_t *shared, uint16_t *type_sequence);

enum { DSP_BOOT_ROM6_AUX_ACTIVE_PENDING = 0x0980 };

typedef struct DspBootAuxParameters {
    uint16_t words[4];
    uint8_t pa0c_control_enabled;
    uint8_t awaiting_parameters;
} DspBootAuxParameters;

bool dsp_boot_mdi_aux_control_ready(const uint16_t *shared, bool ir_fitted);
bool dsp_boot_mdi_aux_control(DspBootAuxControl *control, uint16_t *shared, bool ir_fitted);
bool dsp_boot_mdi_rom4_aux_active(DspBootAuxControl *control, uint16_t *shared);
bool dsp_boot_mdi_rom6_aux_active(DspBootAuxControl *control,
                                  DspBootAuxParameters *parameters, uint16_t *shared);
unsigned dsp_boot_rom6_aux_active_step(DspBootAuxControl *control,
                                       DspBootAuxParameters *parameters);
bool dsp_boot_rom6_aux_active_valid(const DspBootAuxControl *control,
                                    const DspBootAuxParameters *parameters, unsigned version);

unsigned dsp_boot_aux_control_step(DspBootAuxControl *control, Dsp54CobbaPar *parallel,
                                   unsigned version);
bool dsp_boot_aux_control_valid(const DspBootAuxControl *control, unsigned version, bool running);

typedef enum DspBootIdentityRecord {
    DSP_BOOT_IDENTITY_NONE,
    DSP_BOOT_IDENTITY_FAID,
    DSP_BOOT_IDENTITY_IMEI
} DspBootIdentityRecord;

typedef enum DspBootMdiAction {
    DSP_BOOT_MDI_UNHANDLED,
    DSP_BOOT_MDI_IMPORTED,
    DSP_BOOT_MDI_IMEI,
    DSP_BOOT_MDI_SEARCH_STARTED,
    DSP_BOOT_MDI_SEND_IDENTITY,
    DSP_BOOT_MDI_SEND_SIMLOCK,
    DSP_BOOT_MDI_SEND_SELFTEST,
    DSP_BOOT_MDI_SEND_VERSION,
    DSP_BOOT_MDI_SEND_CODE_STATUS,
} DspBootMdiAction;

DspBootMdiAction dsp_boot_mdi_dispatch(DspBootMdi *mdi, Dsp54CobbaRegs *cobba,
                                      uint16_t *shared, unsigned version,
                                      const uint8_t serial[4], uint8_t codec_status,
                                      uint8_t response[BOOT_MDI_SIMLOCK_SIZE]);
/* Stop on a complete request that the worker did not consume. */
bool dsp_boot_mdi_complete_request(const uint16_t *shared);
enum { BOOT_MDI_ROM6_RADIO_STATUS_SIZE = 6 };
bool dsp_boot_mdi_rom6_radio_status(uint16_t *shared, uint16_t afc_code,
                                   uint8_t gain, uint8_t ccch_quality,
                                   uint8_t response[BOOT_MDI_ROM6_RADIO_STATUS_SIZE]);
/* Apply the setup at the consumer head, then advance the head. The host
 * tail is the publication boundary for the payload. */
bool dsp_boot_mdi_setup(DspBootMdi *mdi, uint16_t *shared);
bool dsp_boot_mdi_peek_channel(const uint16_t *shared, unsigned version,
                               DspBootChannelConfig *config);
unsigned dsp_boot_mdi_peek_rom4_neighbour(const uint16_t *shared,
                                         DspBootRom4NeighbourRequest *request);
void dsp_boot_mdi_consume_channel(uint16_t *shared, const DspBootChannelConfig *config);
bool dsp_boot_mdi_serving_request(DspBootMdi *mdi, uint16_t *shared, uint16_t carrier,
                                  unsigned version, bool pcs_sweep);
typedef struct DspBootRom6TxControl {
    uint8_t access_ramp;
    uint8_t traffic_secondary;
    uint8_t traffic_ramp;
} DspBootRom6TxControl;

bool dsp_boot_mdi_rom6_tx_control(DspBootMdi *mdi, DspBootRom6TxControl *control,
                                  uint16_t *shared, bool dedicated);
bool dsp_boot_mdi_tx_control(DspBootMdi *mdi, uint16_t *shared, unsigned version, bool dedicated);
unsigned dsp_boot_mdi_peek_access(const uint16_t *shared, unsigned version, DspBootAccess *access);
typedef enum DspBootRom6SweepMode {
    BOOT_ROM6_SWEEP_AUTOMATIC = 0,
    BOOT_ROM6_SWEEP_MANUAL = 1,
    BOOT_ROM6_SWEEP_PCS = 2,
    BOOT_ROM6_SWEEP_GSM900 = 3,
    BOOT_ROM6_SWEEP_SERVING = 4,
    BOOT_ROM6_SWEEP_SERVING_PCS = 5,
    BOOT_ROM6_SWEEP_SERVING_GSM900 = 6,
} DspBootRom6SweepMode;

static inline bool dsp_boot_rom6_pcs_sweep(DspBootRom6SweepMode mode)
{
    return mode == BOOT_ROM6_SWEEP_PCS || mode == BOOT_ROM6_SWEEP_SERVING_PCS;
}

unsigned dsp_boot_mdi_rom6_sweep_words(const uint16_t *shared, DspBootRom6SweepMode *request);
unsigned dsp_boot_mdi_candidate_words(const uint16_t *shared,
                                           uint16_t channels[BOOT_MDI_ROM6_CANDIDATES]);
void dsp_boot_mdi_consume_access(uint16_t *shared, unsigned words);
/* Peek one complete, channel-owned transmit record. The radio scheduler
 * advances MDISND only after it accepts ownership. */
void dsp_boot_mdi_discard_released_csd(uint16_t *shared, uint8_t channel);
unsigned dsp_boot_mdi_peek_csd(const uint16_t *shared, uint8_t channel,
                              uint8_t record[DSP_BOOT_CSD_RECORD_BYTES]);

bool dsp_boot_mdi_peek_xcch(const uint16_t *shared, unsigned version, uint8_t *logical,
                            uint8_t block[BOOT_MDI_XCCH_SIZE],
                            uint8_t *words);
bool dsp_boot_mdi_cipher(uint16_t *shared, unsigned version, uint8_t key[8], uint8_t *enabled);
bool dsp_boot_mdi_identity(DspBootMdi *mdi, uint16_t *shared, unsigned version,
                           const uint8_t serial[4], uint8_t response[BOOT_MDI_IDENTITY_SIZE]);
DspBootIdentityRecord dsp_boot_mdi_identity_record(DspBootMdi *mdi, uint16_t *shared,
                                                   const uint8_t serial[4]);
bool dsp_boot_mdi_simlock(DspBootMdi *mdi, uint16_t *shared, const uint8_t serial[4],
                          uint8_t response[BOOT_MDI_SIMLOCK_SIZE]);
bool dsp_boot_mdi_selftest(uint16_t *shared, uint8_t status,
                           uint8_t response[BOOT_MDI_SELFTEST_SIZE]);
bool dsp_boot_mdi_rf_calibration(DspBootRfCalibration *data, Dsp54CobbaRegs *cobba,
                                 uint16_t *shared, unsigned version);
bool dsp_boot_mdi_post_reply(uint16_t *shared, const uint8_t *response, uint8_t length);
bool dsp_boot_mdi_post_record(uint16_t *shared, uint8_t opcode,
                              const uint8_t *response, uint8_t length);
void dsp_boot_mdi_sch_data(uint8_t data[BOOT_MDI_SCH_DATA_SIZE],
                          const uint8_t decoded[35]);
bool dsp_boot_cobba_apply(Dsp54CobbaRegs *cobba, uint16_t *shared);
uint8_t dsp_boot_cobba_selftest(Dsp54CobbaRegs *cobba, unsigned version);

#endif
