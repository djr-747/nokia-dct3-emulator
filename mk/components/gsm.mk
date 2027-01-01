# GSM protocol components - explicit source manifest (refactor Phase 5).
#
# Pure protocol packages with no hardware/DSP/environment/host-I/O/global
# dependencies (see the Phase 5 dependency gate). L2 (LAPDm) and L3 (RR/MM/
# CC/SMS) lists land here as their pieces complete; adapters and scenario
# orchestration (gsm_*_adapter.c, gsm_mixed_chain.c, mdi_gsm.c) are NOT
# protocol and stay out of these lists.
#
# Included by web.mk / native.mk; each list is sorted.

GSM_L1 := \
    src/gsm/l1/gsm_agch.c \
    src/gsm/l1/gsm_dl.c \
    src/gsm/l1/gsm_gmsk.c \
    src/gsm/l1/gsm_pch.c \
    src/gsm/l1/gsm_rach.c \
    src/gsm/l1/gsm_ul.c

GSM_FR_CODEC_SRCS := $(addprefix third_party/gsm610/, \
    add.c code.c dct3_gsm_fr.c decode.c gsm_decode.c gsm_encode.c long_term.c \
    lpc.c preprocess.c rpe.c short_term.c table.c)

GSM_L2 := \
    src/gsm/l2/gsm_ua.c

GSM_L3 := \
    src/gsm/l3/gsm_call.c \
    src/gsm/l3/gsm_mm.c \
    src/gsm/l3/gsm_mo_call.c \
    src/gsm/l3/gsm_mo_call_sdcch.c \
    src/gsm/l3/gsm_mo_call_timeout.c \
    src/gsm/l3/gsm_mo_call_link.c \
    src/gsm/l3/gsm_mo_call_setup.c \
    src/gsm/l3/gsm_ss.c \
    src/gsm/l3/gsm_mo_call_target.c \
    src/gsm/l3/gsm_mo_sms.c \
    src/gsm/l3/gsm_mt_call.c \
    src/gsm/l3/gsm_mt_call_timeout.c \
    src/gsm/l3/gsm_mt_call_link.c \
    src/gsm/l3/gsm_mt_sms.c \
    src/gsm/l3/gsm_sms.c \
    src/gsm/l3/gsm_sms_rp_result.c \
    src/gsm/l3/gsm_sms_status_report.c \
    src/gsm/l3/gsm_sms_loopback.c

GSM_BTS := \
    src/gsm/bts/gsm_bts.c \
    src/gsm/bts/gsm_bts_si.c \
    src/gsm/bts/gsm_bts_air.c \
    src/gsm/bts/gsm_bts_clock.c \
    src/gsm/bts/gsm_bts_withdraw.c \
    src/gsm/bts/gsm_bts_hle.c \
    src/gsm/bts/gsm_link_endpoint.c \
    src/gsm/bts/gsm_link_sms_port.c

# Standalone, caller-owned GSM 11.11 card (also built for Android).
GSM_SIM_SRCS := \
    src/lib/gsm_sim/auth.c \
    src/lib/gsm_sim/card.c \
    src/lib/gsm_sim/codec.c \
    src/lib/gsm_sim/command.c \
    src/lib/gsm_sim/legacy.c \
    src/lib/gsm_sim/toolkit.c
GSM_SIM_HDRS := src/lib/gsm_sim/gsm_sim.h src/lib/gsm_sim/internal.h
