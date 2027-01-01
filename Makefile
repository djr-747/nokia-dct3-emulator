# DCT3 Emulator — top-level build.
#
#   make             build the WASM module (web/dct3.js + web/dct3.wasm)
#   make test        build & run the native ARM core test suite (gcc)
#   make check-core  verify the vendored mGBA ARM core compiles for wasm32
#   make serve       build, then serve web/ on :8000
#   make clean       remove build artifacts
#
# WASM build needs emscripten (emcc); native test needs a C compiler (cc).

EMCC ?= emcc
CC   ?= cc

# Failed compilers/linkers must not leave a partial target considered current.
.DELETE_ON_ERROR:

# Default toolchain and test scratch to the checkout's ignored tmp directory.
# Parallel jobs can override TMPDIR with their own disk-backed directories.
export TMPDIR ?= $(CURDIR)/tmp
ifneq ($(shell mkdir -p -- "$(TMPDIR)" || echo failed),)
$(error Could not create TMPDIR)
endif
ifneq ($(filter tmpfs ramfs,$(shell for dir in "$(CURDIR)" "$(CURDIR)/build" "$(TMPDIR)"; do findmnt -n -o FSTYPE -T "$$dir" 2>/dev/null; done)),)
$(error Checkout, build output and TMPDIR must use disk-backed storage)
endif

CORE_INC := -Ithird_party/mgba-arm/include
APP_INC  := -Isrc $(CORE_INC)
DEFS     := -DENABLE_DEBUGGERS          # compile in the vendored disassembler

# Real C54x interpreter and device bridge shared by native and opt-in web builds.
DSP_C54X_DIR := src/dsp/c54x
C54_SRCS := src/lib/c54/run.c
MSP430_SRCS := src/lib/msp430/cpu.c src/lib/msp430/decode.c
MSP430_HDRS := src/lib/msp430/msp430.h src/lib/msp430/alu.h
F135_SRCS := src/hw/msp430/f135.c src/hw/msp430/bus.c src/hw/msp430/clocks.c src/hw/msp430/timer.c $(MSP430_SRCS)
F135_HDRS := src/hw/msp430/f135.h src/hw/msp430/internal.h $(MSP430_HDRS)
C54_HDRS := $(wildcard src/lib/c54/*.h src/lib/c54/ops/*.inc src/lib/c54/generated/*.inc)
VC5416_DIR := $(DSP_C54X_DIR)/chips/vc5416
VC5416_SRCS := $(VC5416_DIR)/vc5416.c $(VC5416_DIR)/boot.c $(VC5416_DIR)/dma.c
C54X_DIAGNOSTIC_COMPAT_SRCS := $(DSP_C54X_DIR)/dsp54_diag_tx_ram_oracle.c
C54X_BRIDGE_DIAG_SRCS := $(DSP_C54X_DIR)/dsp54_bridge_diag.c \
    $(DSP_C54X_DIR)/dsp54_bridge_pc_trace.c \
    $(DSP_C54X_DIR)/dsp54_bridge_ctsi_trace.c \
    $(DSP_C54X_DIR)/dsp54_bridge_frame_trace.c
C54X_BRIDGE_REQUESTS_SRC := $(DSP_C54X_DIR)/dsp54_bridge_requests.c
C54X_MU4_SRCS := $(DSP_C54X_DIR)/mu4/board.c $(DSP_C54X_DIR)/mu4/nand.c \
    $(DSP_C54X_DIR)/mu4/u301.c $(DSP_C54X_DIR)/mu4/hle.c $(VC5416_SRCS) $(C54_SRCS) $(F135_SRCS)
C54X_ACCIF_SRC := $(DSP_C54X_DIR)/dsp54_accif.c $(DSP_C54X_DIR)/dsp54_bridge_accif.c $(C54X_MU4_SRCS)
C54X_CODED_XCCH_TX_SRC := $(DSP_C54X_DIR)/dsp54_coded_xcch_tx.c
C54X_PRODUCTION_RF_SRCS := $(C54X_CODED_XCCH_TX_SRC)
C54X_PRODUCTION_RF_HEADERS := $(DSP_C54X_DIR)/dsp54_coded_xcch_tx.h
C54X_RX_CONJUGATION_SRC := $(DSP_C54X_DIR)/dsp54_diag_rx_conjugation.c
C54X_TX_RAM_ORACLE_OBSERVER_SRC := src/harness/diagnostics/dsp54_tx_ram_oracle_observer.c
C54X_ORACLE_SRCS := $(C54X_RX_CONJUGATION_SRC) $(C54X_TX_RAM_ORACLE_OBSERVER_SRC) src/harness/diagnostics/dsp54_rx_conjugation_control.c $(DSP_C54X_DIR)/dsp54_descriptor_oracle.c $(DSP_C54X_DIR)/dsp54_descriptor_oracle_bridge.c src/harness/diagnostics/dsp54_descriptor_oracle.c
C54X_ORACLE_HEADERS := src/dsp/host/dsp54_tx_ram_oracle_observer.h src/dsp/host/dsp54_rx_conjugation_control.h $(DSP_C54X_DIR)/dsp54_diag_rx_conjugation.h $(DSP_C54X_DIR)/dsp54_descriptor_oracle.h $(DSP_C54X_DIR)/dsp54_rom6_request_symbols.h src/dsp/host/dsp54_descriptor_oracle.h
C54X_BRIDGE_TICK_PA09_SRCS := \
	$(DSP_C54X_DIR)/dsp54_bridge_tick_rf_producer.c \
	$(DSP_C54X_DIR)/dsp54_bridge_tick_pa09_queue.c \
	$(DSP_C54X_DIR)/dsp54_bridge_tick_pa09_window.c \
	$(DSP_C54X_DIR)/dsp54_bridge_tick_pa09_capture.c \
	$(DSP_C54X_DIR)/dsp54_bridge_tick_pa09_recover.c \
	$(DSP_C54X_DIR)/dsp54_bridge_tick_pa09_live_edge.c \
	$(DSP_C54X_DIR)/dsp54_bridge_tick_pa09_service.c
C54X_BRIDGE_SUPPORT_SRCS := $(C54X_BRIDGE_DIAG_SRCS) $(C54X_BRIDGE_REQUESTS_SRC) $(C54X_ACCIF_SRC) $(C54X_PRODUCTION_RF_SRCS) $(C54X_ORACLE_SRCS) $(C54X_BRIDGE_TICK_PA09_SRCS)
C54X_TRACE_EDGE_SRCS := src/harness/diagnostics/dsp54_rf_refill_trace_edge.c src/harness/diagnostics/dsp54_voice_trace_edge.c src/harness/diagnostics/dsp54_comm_trace.c src/harness/diagnostics/dsp54_hpi_trace.c src/harness/diagnostics/dsp54_lifecycle_trace.c src/harness/diagnostics/dsp54_hpi_report_trace.c src/harness/diagnostics/dsp54_upload_trace.c src/harness/diagnostics/dsp54_reset_trace.c src/harness/diagnostics/dsp54_synth_trace.c src/harness/diagnostics/dsp54_diag_edge_io.c
C54X_RF_EDGE_SRCS := $(DSP_C54X_DIR)/dsp54_bridge_rf_edge.c \
    $(DSP_C54X_DIR)/dsp54_bridge_pa09_acquisition.c \
    $(DSP_C54X_DIR)/dsp54_bridge_pa09_phase.c \
    $(DSP_C54X_DIR)/dsp54_bridge_pa09_schedule.c
C54X_A5_P0F_CONTRACT_SRC := src/harness/diagnostics/dsp54_a5_p0f_contract.c
C54X_A5_P0F_CONTRACT_SUPPORT := $(C54X_A5_P0F_CONTRACT_SRC) src/harness/diagnostics/dsp54_a5_p0f_contract.h
C54X_RF_EDGE_SUPPORT := $(C54X_RF_EDGE_SRCS) \
    $(DSP_C54X_DIR)/dsp54_bridge_rf_edge.h \
    $(DSP_C54X_DIR)/dsp54_machine_stamp.h \
    $(DSP_C54X_DIR)/dsp54_rf_edge_contract.h \
    src/dsp/host/dsp54_rf_edge_trace.h \
    src/gsm/bts/gsm_bts_ports.h
C54X_RF_SCHEDULE_TRACE_SUPPORT := \
    $(DSP_C54X_DIR)/dsp54_rf_schedule_trace.h \
    src/dsp/host/dsp54_rf_schedule_trace.h
C54X_HPI_REPORT_TRACE_SRC := src/harness/diagnostics/dsp54_hpi_report_trace.c
C54X_TRACE_EDGE_SRCS += src/harness/diagnostics/dsp54_rf_edge_trace.c
C54X_TRACE_EDGE_SRCS += src/harness/diagnostics/dsp54_bridge_inputs.c
C54X_TRACE_EDGE_SRCS += src/harness/diagnostics/dsp54_cobba_inputs.c
C54X_TRACE_EDGE_SRCS += src/harness/diagnostics/dsp54_p27_trace.c
C54X_TRACE_EDGE_SRCS += src/harness/diagnostics/dsp54_port_trace.c
C54X_TRACE_EDGE_SRCS += src/harness/diagnostics/dsp54_rf_schedule_trace.c
C54X_TRACE_EDGE_SRCS += src/harness/diagnostics/dsp54_rf_counter_trace.c
C54X_AUX_SRCS := $(DSP_C54X_DIR)/dsp54_rssi_sweep_trace.c $(DSP_C54X_DIR)/dsp54_rf_refill_trace.c $(DSP_C54X_DIR)/dsp54_bridge_port_trace.c src/harness/diagnostics/dsp54_fcch_signal_observer.c $(DSP_C54X_DIR)/dsp54_rf_schedule_trace.c $(C54X_TRACE_EDGE_SRCS)
C54X_RF_MONITOR_SRCS := $(DSP_C54X_DIR)/dsp54_rf_monitor_bridge.c
C54X_RF_MONITOR_SUPPORT := $(C54X_RF_MONITOR_SRCS) $(DSP_C54X_DIR)/dsp54_rf_monitor_bridge.h
C54X_TX_MONITOR_SRCS := $(DSP_C54X_DIR)/dsp54_bridge_tx_monitor.c
C54X_TX_MONITOR_SUPPORT := $(C54X_TX_MONITOR_SRCS) $(DSP_C54X_DIR)/dsp54_bridge_tx_monitor.h
C54_BASEBAND_SRCS := $(DSP_C54X_DIR)/chips/baseband/mad2_dsp.c $(DSP_C54X_DIR)/chips/timer_port.c \
    $(DSP_C54X_DIR)/dsp54_device.c $(DSP_C54X_DIR)/dsp54_device_state.c $(DSP_C54X_DIR)/dsp54_drom_loader.c
C54X_SRCS := $(C54_BASEBAND_SRCS) $(C54X_BRIDGE_SUPPORT_SRCS) $(C54X_AUX_SRCS) $(DSP_C54X_DIR)/dsp54_bridge_ctsi.c $(DSP_C54X_DIR)/dsp54_bridge_tick.c $(DSP_C54X_DIR)/dsp54_bridge_tick_quiet.c $(DSP_C54X_DIR)/dsp54_bridge_cobba.c $(DSP_C54X_DIR)/dsp54_bridge_ports.c $(C54X_RF_MONITOR_SRCS) $(C54X_TX_MONITOR_SRCS) $(DSP_C54X_DIR)/dsp54_bridge_image.c $(DSP_C54X_DIR)/dsp54_bridge_lifecycle.c $(DSP_C54X_DIR)/dsp54_bridge_hpi.c $(DSP_C54X_DIR)/dsp54_rf_synth.c $(DSP_C54X_DIR)/dsp54_bridge_synth.c $(DSP_C54X_DIR)/dsp54_bridge_timed_output.c $(DSP_C54X_DIR)/dsp54_bridge_txlanes.c $(DSP_C54X_DIR)/mad2_dsp_c54x.c $(DSP_C54X_DIR)/tick_pump.c
C54X_SRCS += $(C54X_RF_EDGE_SRCS) $(DSP_C54X_DIR)/dsp54_bridge_frame.c $(DSP_C54X_DIR)/dsp54_bridge_grant.c
C54X_SRCS += $(C54X_A5_P0F_CONTRACT_SRC)
C54X_RF_COUNTER_SRCS := $(DSP_C54X_DIR)/dsp54_rf_counter.c $(DSP_C54X_DIR)/dsp54_bridge_rf_counter.c
C54X_SRCS += $(C54X_RF_COUNTER_SRCS)
C54X_SLOTTIMER_SRC := $(DSP_C54X_DIR)/dsp54_bridge_slottimer.c
C54X_MDI_DIAG_SRCS := $(DSP_C54X_DIR)/dsp54_mdisnd_inject.c $(DSP_C54X_DIR)/dsp54_mdircv_replace.c
C54X_SRCS += $(C54X_SLOTTIMER_SRC) $(C54X_MDI_DIAG_SRCS)
C54X_BRIDGE_SNAPSHOT_SRC := $(DSP_C54X_DIR)/dsp54_bridge_snapshot.c
DSP54_BRIDGE_CONTRACT_TEST_SRCS := \
	tests/test_dsp54_bridge_descriptor_oracle.c \
	tests/test_dsp54_bridge_rom6_output.c \
	tests/test_dsp54_bridge_rom6_request.c \
	tests/test_dsp54_bridge_synth_p0f.c \
	tests/test_dsp54_bridge_synth_decode.c
C54X_SRCS += $(C54X_BRIDGE_SNAPSHOT_SRC)
C54X_SRCS += $(DSP_C54X_DIR)/dsp54_bridge_reset.c $(DSP_C54X_DIR)/dsp54_bridge_bus.c
C54X_SRCS += $(DSP_C54X_DIR)/dsp54_bridge_port_ledger.c
C54X_SRCS += $(DSP_C54X_DIR)/dsp54_bridge_rx.c
C54X_SRCS += $(DSP_C54X_DIR)/dsp54_bridge_rx_trace.c
C54X_SRCS += $(DSP_C54X_DIR)/dsp54_rx_sequence.c
C54X_SRCS += $(DSP_C54X_DIR)/dsp54_tx_port.c
C54X_SRCS += $(DSP_C54X_DIR)/dsp54_bridge_irq.c
C54X_SRCS += $(DSP_C54X_DIR)/dsp54_bridge_rx_control.c
C54X_SRCS += $(DSP_C54X_DIR)/dsp54_cobba_registers.c
C54X_SRCS += $(DSP_C54X_DIR)/dsp54_codec.c
C54X_SRCS += $(DSP_C54X_DIR)/dsp54_bridge_stores.c $(DSP_C54X_DIR)/dsp54_bridge_xcch.c
# C54x diagnostics are a deliberate build choice.  Lean is the default for
# co-simulation; `make C54X_BUILD=diag ...` (or `C54X_DIAG=1`) restores the
# full forensic surface.
C54X_BUILD ?= lean
ifneq ($(filter $(C54X_BUILD),lean diag),$(C54X_BUILD))
$(error C54X_BUILD must be 'lean' or 'diag', got '$(C54X_BUILD)')
endif
ifeq ($(C54X_BUILD),diag)
C54X_DIAG_DEFS := -DC54X_DIAGNOSTIC_BUILD=1
else ifeq ($(C54X_DIAG),1)
C54X_DIAG_DEFS := -DC54X_DIAGNOSTIC_BUILD=1
else
C54X_DIAG_DEFS := -DC54X_DIAGNOSTIC_BUILD=0
endif
C54X_INC  := -I$(DSP_C54X_DIR) $(C54X_DIAG_DEFS)

# Host formatters required by native test closures that link NAT_MAD2_DSP.
# Keep these outside C54X_SRCS so production/native/web compositions do not
# acquire duplicate definitions through their existing harness manifests.
DSP_TRACE_FORMATTER_SRCS := \
    src/harness/diagnostics/dsp_mdi_trace.c \
    src/harness/diagnostics/dsp_rom6_csd_trace.c

# --- Sources ---
# Object files are emitted UNDER $(OBJDIR) mirroring the source tree (e.g.
# src/hw/mad2/bus.c -> build/obj/src/hw/mad2/bus.o), never next to the .c. Keeps the
# source tree clean and confines all build output to build/ (one `rm -rf build`).
OBJDIR    := build/obj
# Explicit web composition (refactor Phase 3): the wasm link no longer globs
# src/ — mk/components/web.mk names every translation unit. The drift check
# below fails the build if a src file is added without updating the manifest
# (new files must also join the explicit native lists). GSM protocol
# components live in mk/components/gsm.mk (refactor Phase 5).
include mk/components/gsm.mk
include mk/components/web.mk
# Sources excluded from the default HLE web composition. The optional co-sim
# target adds the C54x source list after checking the base manifest below.
NATIVE_ONLY_SRCS := src/harness/snapshot.c \
    src/harness/handset_dump.c \
    src/harness/staged_file.c \
    src/harness/provenance/provenance.c \
    src/harness/mixed_chain_runner.c \
    src/harness/provenance/replay_runner.c \
    src/dsp/c54x/dsp54_drom_loader.c \
    src/dsp/c54x/dsp54_bridge_snapshot.c \
    src/dsp/c54x/dsp54_bridge_cobba.c \
    src/dsp/c54x/dsp54_bridge_ctsi.c src/dsp/c54x/dsp54_bridge_frame.c \
    src/dsp/c54x/dsp54_rf_refill_trace.c \
    src/dsp/c54x/dsp54_bridge_port_trace.c \
    src/dsp/c54x/dsp54_codec.c \
    src/dsp/c54x/dsp54_cobba_registers.c \
    src/dsp/c54x/dsp54_bridge_rx_control.c \
    src/dsp/c54x/dsp54_bridge_irq.c \
    src/dsp/c54x/dsp54_tx_port.c \
    src/dsp/c54x/dsp54_rx_sequence.c \
    src/dsp/c54x/dsp54_bridge_rx.c \
    src/dsp/c54x/dsp54_bridge_rx_trace.c \
    src/dsp/c54x/dsp54_bridge_port_ledger.c \
    src/harness/diagnostics/dsp54_fcch_signal_observer.c \
    src/dsp/c54x/dsp54_bridge_slottimer.c \
    $(C54X_MDI_DIAG_SRCS) \
    $(C54X_BRIDGE_DIAG_SRCS) \
    src/dsp/c54x/dsp54_coded_xcch_tx.c \
    src/dsp/c54x/dsp54_diag_rx_conjugation.c \
    src/harness/diagnostics/dsp54_rx_conjugation_control.c \
    src/harness/diagnostics/dsp54_tx_ram_oracle_observer.c \
    src/dsp/c54x/dsp54_rf_schedule_trace.c \
    src/harness/diagnostics/dsp54_rf_refill_trace_edge.c \
    src/harness/diagnostics/dsp54_voice_trace_edge.c \
    src/harness/diagnostics/dsp54_comm_trace.c \
    src/harness/diagnostics/dsp54_hpi_trace.c \
    src/harness/diagnostics/dsp54_lifecycle_trace.c \
    src/harness/diagnostics/dsp54_hpi_report_trace.c \
    src/harness/diagnostics/dsp54_upload_trace.c \
    src/harness/diagnostics/dsp54_reset_trace.c \
    src/harness/diagnostics/dsp54_synth_trace.c \
    src/harness/diagnostics/dsp54_rf_edge_trace.c \
    src/harness/diagnostics/dsp54_bridge_inputs.c \
    src/harness/diagnostics/dsp54_cobba_inputs.c \
    src/harness/diagnostics/dsp54_p27_trace.c \
    src/harness/diagnostics/dsp54_port_trace.c \
    src/harness/diagnostics/dsp54_rf_schedule_trace.c \
    src/harness/diagnostics/dsp54_descriptor_oracle.c \
    src/dsp/c54x/dsp54_rf_counter.c \
    src/dsp/c54x/dsp54_bridge_rf_counter.c \
    src/dsp/c54x/dsp54_bridge_requests.c \
    src/dsp/c54x/dsp54_accif.c \
    src/dsp/c54x/dsp54_bridge_accif.c \
    $(C54X_MU4_SRCS) \
    src/dsp/c54x/dsp54_descriptor_oracle.c \
    src/dsp/c54x/dsp54_descriptor_oracle_bridge.c \
    src/dsp/c54x/dsp54_bridge_timed_output.c \
    src/dsp/c54x/dsp54_rssi_sweep_trace.c \
    src/dsp/c54x/dsp54_bridge_hpi.c \
    src/dsp/c54x/dsp54_rf_synth.c \
    src/dsp/c54x/dsp54_bridge_synth.c \
    src/dsp/c54x/dsp54_bridge_image.c \
    src/dsp/c54x/dsp54_bridge_startup_diag.c \
    src/dsp/c54x/dsp54_bridge_lifecycle.c \
    src/dsp/c54x/dsp54_bridge_ports.c \
    src/harness/diagnostics/dsp54_a5_p0f_contract.c \
    $(C54X_RF_EDGE_SRCS) \
    src/dsp/c54x/dsp54_rf_monitor_bridge.c \
    src/dsp/c54x/dsp54_bridge_tx_monitor.c \
    src/dsp/c54x/dsp54_bridge_grant.c \
    src/dsp/c54x/dsp54_bridge_tick.c src/dsp/c54x/dsp54_bridge_tick_quiet.c \
    $(C54X_BRIDGE_TICK_PA09_SRCS) \
    src/dsp/c54x/dsp54_bridge_txlanes.c \
    src/dsp/c54x/dsp54_bridge_xcch.c \
    src/dsp/c54x/dsp54_bridge_stores.c \
    src/dsp/c54x/dsp54_bridge_bus.c \
    src/dsp/c54x/mad2_dsp_c54x.c \
    src/dsp/c54x/tick_pump.c
# The native roster includes the MBUS car handset. The browser does not.
NME3_DISPLAY_SRCS := src/hw/display/rte2hj_lcd.c src/hw/display/rte2hj_resources.c
NME3_HW_SRCS := src/hw/mbus/rte2hj.c $(NME3_DISPLAY_SRCS)
NATIVE_ONLY_SRCS += src/models/6090/profile.c $(NME3_HW_SRCS)
NATIVE_MODEL_DEFS := -DDCT3_NME3
NATIVE_ONLY_SRCS += src/dsp/c54x/dsp54_bridge_reset.c
NATIVE_ONLY_SRCS += src/dsp/c54x/mu4/worker.c
NATIVE_ONLY_SRCS += $(DSP_C54X_DIR)/chips/baseband/mad2_dsp.c
NATIVE_ONLY_SRCS += $(DSP_C54X_DIR)/chips/timer_port.c
NATIVE_ONLY_SRCS += $(DSP_C54X_DIR)/dsp54_device.c $(DSP_C54X_DIR)/dsp54_device_state.c
# Internet-handset link wire codec: native-only (worker + tests), never in the web bundle.
NATIVE_ONLY_SRCS += src/net/gsm_link_wire.c src/net/gsm_link_wire_sms.c
NATIVE_ONLY_SRCS += src/net/gsm_link_agent.c src/net/gsm_link_agent_stream.c src/net/gsm_link_agent_sms.c
NATIVE_ONLY_SRCS += src/net/gsm_link_crypto.c src/net/gsm_link_sms_budget.c
NATIVE_ONLY_SRCS += src/host/v110.c src/host/fax_page.c src/host/fax_bcs.c src/host/fax.c
NATIVE_ONLY_SRCS += src/harness/scenarios/gsm_live_peer_link.c
NATIVE_ONLY_SRCS += src/harness/scenarios/gsm_live_peer_link_pump.c
NATIVE_ONLY_SRCS += src/net/gsm_link_quic.c
NATIVE_ONLY_SRCS += src/net/gsm_link_owner.c
NATIVE_ONLY_SRCS += src/net/gsm_link_worker.c
NATIVE_ONLY_SRCS += src/net/gsm_link_storage.c src/net/gsm_link_storage_json.c
NATIVE_ONLY_SRCS += src/net/gsm_link_sms_client.c src/net/gsm_link_sms_client_json.c src/net/gsm_link_sms_client_mo.c src/net/gsm_link_sms_client_mt.c
# Complete native SMS owner closure; keep module dependencies in one place.
LINK_SMS_CLIENT_COMMON := src/net/gsm_link_sms_client.c src/net/gsm_link_sms_client_json.c src/net/gsm_link_sms_client_mo.c src/net/gsm_link_sms_client_mt.c src/net/gsm_link_sms_client.h src/net/gsm_link_sms_client_internal.h src/net/gsm_link_storage.c src/net/gsm_link_storage_json.c src/net/gsm_link_storage.h src/net/gsm_link_sms_budget.c src/net/gsm_link_sms_budget.h src/gsm/bts/gsm_link_sms_port.c src/gsm/bts/gsm_link_sms_port.h
_WEBAPP_GLOB := $(sort $(shell find src -name '*.c' 2>/dev/null))
ifneq ($(sort $(WEBAPP_SRCS) $(NATIVE_ONLY_SRCS) $(C54X_DIAGNOSTIC_COMPAT_SRCS)),$(_WEBAPP_GLOB))
$(error WEBAPP_SRCS drifted from src glob — update mk/components/web.mk; diff: $(filter-out $(sort $(WEBAPP_SRCS) $(NATIVE_ONLY_SRCS) $(C54X_DIAGNOSTIC_COMPAT_SRCS)),$(_WEBAPP_GLOB)) missing from manifests / $(filter-out $(_WEBAPP_GLOB),$(sort $(WEBAPP_SRCS) $(NATIVE_ONLY_SRCS) $(C54X_DIAGNOSTIC_COMPAT_SRCS))) removed from tree)
endif
APP_SRCS  := $(WEBAPP_SRCS)
# The regular browser uses the event DSP and the live radio. Preserve the
# explicit legacy and C54x builds. Never apply web defines to native objects.
ifeq ($(origin WEB_COSIM),undefined)
WEB_COSIM := 1
WEB_HLE ?= 1
endif
ifeq ($(WEB_COSIM),1)
WEB_COSIM_DIR := cosim
WEB_DSP_INC := $(C54X_INC) -DDCT3_WEB_COSIM=1
ifeq ($(WEB_HLE),1)
WEB_COSIM_DIR := hle
WEB_DSP_INC += -DDCT3_WEB_HLE=1
else ifeq ($(WEB_THREADS),1)
WEB_COSIM_DIR := cosim-threaded
WEB_THREAD_FLAGS := -pthread
endif
OBJDIR := build/web-$(WEB_COSIM_DIR)/obj
APP_SRCS := $(sort $(APP_SRCS) $(C54X_SRCS) $(GSM_FR_CODEC_SRCS))
endif
APP_OBJS  := $(patsubst %.c,$(OBJDIR)/%.o,$(APP_SRCS))
# Explicit native composition (refactor Phase 3): same components as the web
# manifest, minus src/web. Drift-checked like the web list.
include mk/components/native.mk
NAT_FRONTEND_HEADERS += $(DSP_C54X_DIR)/dsp54_bridge_rf_edge.h \
    $(DSP_C54X_DIR)/dsp54_machine_stamp.h src/gsm/bts/gsm_bts_ports.h \
    $(C54X_RF_SCHEDULE_TRACE_SUPPORT)
NAT_FRONTEND_HEADERS += src/harness/diagnostics/dsp54_a5_p0f_contract.h $(C54X_ORACLE_HEADERS)
RF_CAPTURE_GEOMETRY_HEADERS := $(DSP_C54X_DIR)/dsp54_rf_edge_contract.h src/gsm/radio/clocks.h \
    src/hw/cobba/cobba_capture_internal.h
NAT_FRONTEND_HEADERS += $(RF_CAPTURE_GEOMETRY_HEADERS) src/harness/arm_boot_image.h src/core/mad_arm_boot.h
include mk/components/gsm_tests.mk
_NAT_GLOB := $(sort $(shell find src/mad2 src/lib src/models src/services src/harness src/core src/gsm src/hw src/machine src/host src/dsp/hle src/dsp/mdi src/hw/mbus src/hw/keypad src/hw/flash src/hw/display src/hw/ccont -name '*.c' 2>/dev/null) $(wildcard third_party/gsm610/*.c))
# The DSP and MU4 targets link their processors separately.
_NAT_GLOB := $(filter-out $(C54_SRCS) $(F135_SRCS),$(_NAT_GLOB))
ifneq ($(sort $(NAT_ALL)),$(_NAT_GLOB))
$(error NAT_ALL drifted from src globs — update mk/components/native.mk; diff: $(filter-out $(sort $(NAT_ALL)),$(_NAT_GLOB)) missing from manifest / $(filter-out $(_NAT_GLOB),$(sort $(NAT_ALL))) removed from tree)
endif
APP_HDRS  := $(shell find src -name '*.h' 2>/dev/null)
APP_HDRS += $(filter %.inc,$(C54_HDRS))
APP_HDRS += $(wildcard third_party/gsm610/*.h)
ARM_FETCH_HDRS := third_party/mgba-arm/include/mgba/internal/arm/arm.h third_party/mgba-arm/include/mgba/internal/arm/isa-inlines.h
APP_HDRS += $(ARM_FETCH_HDRS)
NAT_FRONTEND_HEADERS += $(C54_HDRS)
CORE_SRCS := $(shell find third_party/mgba-arm/src -name '*.c' 2>/dev/null)
CORE_OBJS := $(patsubst %.c,$(OBJDIR)/%.o,$(CORE_SRCS))

# The header-dependency rule below is the FIRST explicit rule in the file, which
# would silently become make's default goal ("make" = build one .o, not the wasm
# the header comment promises). Pin the documented default.
.DEFAULT_GOAL := all

# Header dependency via compiler depfiles (refactor Phase 3): each wasm object
# records its own .h closure (-MMD -MP in the %.o rules below); make includes
# them here. This replaces the old every-object-depends-on-every-header rule,
# so a struct change rebuilds only its real dependents. (Caught by `make webtest`.)
WASM_OBJS := $(APP_OBJS) $(CORE_OBJS)
WASM_DEPS := $(WASM_OBJS:.o=.d)
-include $(WASM_DEPS)

OUT_DIR := web
ifeq ($(WEB_COSIM),1)
ifneq ($(WEB_HLE),1)
OUT_DIR := web/$(WEB_COSIM_DIR)
endif
endif
OUT_JS  := $(OUT_DIR)/dct3.js

CFLAGS      := -std=gnu11 -O2 -flto -Wall -Wextra $(APP_INC) $(WEB_DSP_INC) $(DEFS)
CORE_CFLAGS := -std=c99 -O2 -flto -Wall $(CORE_INC) $(DEFS)   # -O2 (was -Os): faster ARM core

# C functions exposed to JS: boot + run loop + framebuffer + keypad.
EXPORTS := _malloc,_free,_dct3_version,_dct3_web_setenv,_dct3_web_boot,_dct3_web_run,_dct3_web_run_cycles,_dct3_web_cycles,_dct3_web_fb,_dct3_web_step,_dct3_web_powered_off,_dct3_web_reset_request,_dct3_web_reset_last_reason,_dct3_web_reset_total,_dct3_web_reset_recovered,_dct3_web_reset_count,_dct3_web_reset_last_pc,_dct3_web_reset_last_cpsr,_dct3_web_warm_reset,_dct3_web_reg,_dct3_web_lcd_writes,_dct3_web_lcd_mode,_dct3_web_leds,_dct3_web_led_rgb,_dct3_web_buzzer_on,_dct3_web_buzzer_div,_dct3_web_buzzer_vol,_dct3_web_buzzer_chirp,_dct3_web_pcm_read,_dct3_web_pcm_ptr,_dct3_web_pcm_rate,_dct3_web_tone_hz,_dct3_web_tone_hz2,_dct3_web_tone_amp,_dct3_web_vibra_on,_dct3_web_set_battery,_dct3_web_get_battery,_dct3_web_set_charger,_dct3_web_get_charger,_dct3_web_set_sim,_dct3_web_get_sim,_dct3_web_sim_apdus,_dct3_web_incoming_call,_dct3_web_incoming_sms,_dct3_web_set_sim_pin_enabled,_dct3_web_set_sim_pin,_dct3_web_set_sim_puk,_dct3_web_sim_pin_state,_dct3_web_ccont_mask,_dct3_web_ccont_lines,_dct3_web_rtc_now,_dct3_web_rtc_min_edges,_dct3_web_rtc_writes,_dct3_web_rtc_raw,_dct3_web_rtc_wr_pc,_dct3_web_getstr_on,_dct3_web_getstr_dump,_dct3_web_key,_dct3_web_key_logical,_dct3_web_key_logical_raw,_dct3_web_power,_dct3_web_pc,_dct3_web_t0_ticks,_dct3_web_t1_edges,_dct3_web_fiq8_ticks,_dct3_web_t0_counter,_dct3_web_t1_counter,_dct3_web_fiqs,_dct3_web_irqs,_dct3_web_ram,_dct3_web_kbd,_dct3_web_key_raw,_dct3_web_dbg_watch,_dct3_web_dbg_count,_dct3_web_set_key_hold,_dct3_web_get_key_hold,_dct3_web_msglog_pc,_dct3_web_msglog_buf,_dct3_web_msglog_size,_dct3_web_msglog_w,_dct3_web_ram_ptr,_dct3_web_msglog_lrbuf,_dct3_web_stub_add,_dct3_web_stub_clear,_dct3_web_stub_hits,_dct3_web_wrwatch_on,_dct3_web_wrwatch_npc,_dct3_web_wrwatch_pc,_dct3_web_wrwatch_net,_dct3_web_wrwatch_cnt,_dct3_web_wrwatch_lr,_dct3_web_wrwatch_szn,_dct3_web_wrwatch_sz,_dct3_web_wrwatch_sza,_dct3_web_wrwatch_szf,_dct3_web_acall_window,_dct3_web_acall_n,_dct3_web_acall_lr,_dct3_web_acall_cnt,_dct3_web_acall_egsz,_dct3_web_call,_dct3_web_call_count,_dct3_web_call_result,_dct3_web_seccode_reset,_dct3_web_regspike,_dct3_web_regspike_count,_dct3_web_cap_set,_dct3_web_cap_val,_dct3_web_cap_hits,_dct3_web_ccw,_dct3_web_difftrace,_dct3_web_sendlog_on,_dct3_web_sendlog_w,_dct3_web_sendlog_at,_dct3_web_sendlog_lr,_dct3_web_eeprom_off,_dct3_web_eeprom_size,_dct3_web_eeprom_writes,_dct3_web_i2c_eeprom_ptr,_dct3_web_i2c_eeprom_size,_dct3_web_i2c_eeprom_writes,_dct3_web_sim_writes,_dct3_web_sim_save,_dct3_web_sim_load,_dct3_web_sim_new,_dct3_web_sim_profile,_dct3_web_sim_pending,_dct3_web_sim_set_digits,_dct3_web_sim_set_spn,_dct3_web_reprovision,_dct3_web_reprovision_state,_dct3_web_reprovision_status,_dct3_web_reprovision_progress,_dct3_web_has_identity,_dct3_web_flash_cmds,_dct3_web_flash_programs,_dct3_web_flash_last_addr,_dct3_web_model,_dct3_web_flash_hi,_dct3_web_lcd_pixel_aspect,_dct3_web_lcd_w,_dct3_web_lcd_h,_dct3_web_lcd_banks,_dct3_web_kp_family,_dct3_web_pcring_crashed,_dct3_web_pcring_w,_dct3_web_pcring_n,_dct3_web_pcring_at,_dct3_web_pcring_cpsr,_dct3_web_set_recover,_dct3_web_get_recover,_dct3_web_set_wdt_service,_dct3_web_get_wdt_service,_dct3_web_wdt_inhibited,_dct3_web_set_reboot_early,_dct3_web_get_reboot_early,_dct3_web_postmortem_buf,_dct3_web_postmortem_len,_dct3_web_assert_count,_dct3_web_heap_fail_count,_dct3_web_heap_fail_lr,_dct3_web_leak_on,_dct3_web_heapcurve_on,_dct3_web_heap_used,_dct3_web_leak_count,_dct3_web_leak_dump,_dct3_web_leak_buf,_dct3_web_leak_len,_dct3_web_heapcurve_count,_dct3_web_heapcurve_step,_dct3_web_heapcurve_used,_dct3_web_trace_on,_dct3_web_trace_count,_dct3_web_trace_cyc,_dct3_web_trace_step,_dct3_web_trace_pc,_dct3_web_trace_cpsr,_dct3_web_trace_fiq,_dct3_web_trace_irq,_dct3_web_branch_on,_dct3_web_branch_arm,_dct3_web_branch_count,_dct3_web_branch_pc,_dct3_web_branch_target,_dct3_web_branch_lr,_dct3_web_branch_sp,_dct3_web_branch_step,_dct3_web_branch_type,_dct3_web_branch_depth,_dct3_web_branch_cpsr_mode,_dct3_web_branch_r0,_dct3_web_branch_r1,_dct3_web_branch_r4,_dct3_web_branch_r9,_dct3_web_irq_mask,_dct3_web_fiq_mask,_dct3_web_irq_pending,_dct3_web_fiq_pending
EXPORTS := $(EXPORTS),_dct3_web_set_headset,_dct3_web_get_headset
EXPORTS := $(EXPORTS),_dct3_web_extui_traf_on,_dct3_web_extui_traf_w,_dct3_web_extui_traf_at

# Flash image preloaded into MEMFS at /fw.fls (fetched at runtime as web/dct3.data).
# Factory-reset v5.79: clean defaults, no carrier customisations, neutral
# starting state for first-time visitors. Override on the command line if
# you want a different baseline: `make web WEB_FW="firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls"`.
WEB_FW ?=

LDFLAGS := -O2 -flto --no-entry \
           -sWASM=1 -sMODULARIZE=1 -sEXPORT_NAME=DCT3Module \
           -sALLOW_MEMORY_GROWTH=1 -sSTACK_SIZE=$(if $(filter 1,$(WEB_COSIM)),1MB,256KB) \
           -sEXPORTED_FUNCTIONS=$(EXPORTS) \
           -sEXPORTED_RUNTIME_METHODS=ccall,cwrap,HEAPU8,HEAP16,HEAPU32,FS

WEB_PRELOAD :=

.PHONY: all serve clean check-core test threaded-frontier-test webtest sizecheck archcheck archcheck-test trace gui gui-release deb disfw simprobe fw-manifest nse1-capture-test gsm-mt-sms-test gsm-mt-sms-adapter-test gsm-mo-sms-test gsm-mo-sms-adapter-test gsm-sms-loopback-test gsm-mixed-chain-test registration-observer-test registration-sources-test registration-bts-observer-test registration-bts-trace-test registration-setup-test gsm-live-peer-audio-test gsm-live-peer-pcm-test gui-key-record-test cosim-live-peer-actions-test cosim-live-peer-mo-prelude-test cosim-rf-monitor-test cosim-gui-rf-test cosim-rf-spectrum-test cosim-monitor-determinism-test gsm-radio-fcch-detector-test cobba-rf-fcch-test cobba-rf-sch-test cobba-laurent-roundtrip-test dsp54-fcch-signal-observer-test cobba-rf-phase-contract-test pgo-trace-gen pgo-trace-use pgo-gui-gen pgo-gui-use pgo-trace-check pgo-gui-check pgo-check pgo-clean FORCE
.PHONY: sim-card sim-tools-test gsm-sim-lib gsm-sim-test sim-bench
sim-card: build/sim_card

sim-tools-test: build/sim_card build/simprobe
	@python3 tests/test_sim_tools.py
test: sim-tools-test

.PHONY: factory-eeprom-test
factory-eeprom-test:
	@python3 -B tests/test_factory_eeprom.py
	@node tests/test_nav_eeprom.mjs
test: factory-eeprom-test

.PHONY: web-nvram-test
web-nvram-test:
	@node tests/test_web_nvram.mjs
test: web-nvram-test

.PHONY: web-input-test
web-input-test:
	@node tests/test_web_input.mjs
	@node tests/test_web_power.mjs
	@node tests/test_web_supply.mjs
	@node tests/test_web_pacing.mjs
test: web-input-test

.PHONY: web-watchdog-test
web-watchdog-test: $(OUT_JS) tests/test_web_watchdog.mjs tests/nhm5_program.mjs
	@node tests/test_web_watchdog.mjs "$(OUT_DIR)"

.PHONY: web-rtc-test
web-rtc-test: $(OUT_JS) tests/test_web_rtc.mjs tests/nhm5_program.mjs
	@node tests/test_web_rtc.mjs "$(OUT_DIR)"

# The local peer can be checked without a handset image. The optical
# replay also needs the stock NSM-3 v5.31 A flash and factory EEPROM.
.PHONY: irda-peer-test web-irda-test
irda-peer-test: web/irda-peer.js tools/irda-files.mjs tools/irda.mjs tests/test_irda_peer.mjs
	@node tests/test_irda_peer.mjs
test: irda-peer-test

web-irda-test: $(OUT_JS) tests/test_irda.mjs tests/test_irda_recovery.mjs
	@node tests/test_irda.mjs --web-build "$(OUT_DIR)" --case roundtrip
	@node tests/test_irda.mjs --web-build "$(OUT_DIR)" --case split
	@node tests/test_irda.mjs --web-build "$(OUT_DIR)" --case recovery

.PHONY: web-sim-test
web-sim-test: build/sim_card $(OUT_JS) web/sim-cards.js tests/test_web_sim.mjs
	@node tests/test_web_sim.mjs "$(OUT_DIR)"

.PHONY: web-mu4-test
web-mu4-test: $(OUT_JS) web/mu4.js tests/test_web_mu4.mjs
	@node tests/test_web_mu4.mjs "$(OUT_DIR)"

# Embeddable host library. Both test programs and the CLI link this
# same archive, without MAD2, a serial reader, or a handset configuration.
GSM_SIM_OBJECTS := $(patsubst src/lib/gsm_sim/%.c,build/gsm-sim/%.o,$(GSM_SIM_SRCS))
GSM_SIM_CFLAGS := -std=c11 -pedantic -O2 -Wall -Wextra -Isrc/lib/gsm_sim
gsm-sim-lib: build/libgsm_sim.a

build/gsm-sim/%.o: src/lib/gsm_sim/%.c $(GSM_SIM_HDRS)
	@mkdir -p $(@D)
	$(CC) $(GSM_SIM_CFLAGS) -c $< -o $@

build/libgsm_sim.a: $(GSM_SIM_OBJECTS) mk/components/gsm.mk
	@rm -f $@.tmp
	$(AR) rcs $@.tmp $(GSM_SIM_OBJECTS)
	@mv -f $@.tmp $@

build/sim_card: tools/sim_card.c tools/sim_store.c tools/sim_store.h build/libgsm_sim.a
	$(CC) $(GSM_SIM_CFLAGS) $(NATIVE_PLATFORM_CFLAGS) -Isrc -Itools tools/sim_card.c tools/sim_store.c build/libgsm_sim.a -o $@

gsm-sim-test: build/test_gsm_sim build/test_sim_migration
	@./build/test_gsm_sim
	@./build/test_sim_migration

build/test_gsm_sim build/test_sim_migration: build/%: tests/%.c build/libgsm_sim.a
	$(CC) $(GSM_SIM_CFLAGS) $< build/libgsm_sim.a -o $@

sim-bench:
	@tools/perf/bench_sim.sh
MANIFEST := $(OUT_DIR)/asset-manifest.json

all: $(MANIFEST)

.PHONY: handset-shells
handset-shells:
	python3 tools/generate_handset_shells.py

.PHONY: web-hle web-cosim web-cosim-threaded
# Use the live radio and the event-driven GSM DSP without any preloaded
# handset, DSP or media file. Keep the co-simulator's object graph separate.
web-hle:
	$(MAKE) WEB_COSIM=1 WEB_HLE=1 WEB_THREADS=0 WEB_FW= OUT_DIR=web/hle all

web-cosim-threaded:
	$(MAKE) WEB_COSIM=1 WEB_HLE=0 WEB_THREADS=1 all

web-cosim:
	$(MAKE) WEB_COSIM=1 WEB_HLE=0 all

ifeq ($(WEB_COSIM),1)
ifneq ($(WEB_HLE),1)
WEB_DSP_IMAGES := $(foreach rom,rom4 rom6,$(addprefix firmware/dsp/$(rom)/,program.be16 drom.txt))
WEB_PRELOAD += $(foreach image,$(WEB_DSP_IMAGES),--preload-file $(image)@/$(image))
WEB_CALL_FIXTURE := tests/fixtures/gsm-fr-audio/fish.fr
WEB_PRELOAD += --preload-file $(WEB_CALL_FIXTURE)@/$(WEB_CALL_FIXTURE)
endif
ifeq ($(WEB_THREADS),1)
CFLAGS += $(WEB_THREAD_FLAGS)
CORE_CFLAGS += $(WEB_THREAD_FLAGS)
LDFLAGS += $(WEB_THREAD_FLAGS) -sPTHREAD_POOL_SIZE=1 -sINITIAL_MEMORY=96MB
endif
endif

# Only a local web build with a handset image may bundle the optional
# boot page. Track changes and removal, including a switch to WEB_FW=.
# Retire a stale data package only when it is still our generated file.
WEB_ARM_BOOT := firmware/bootrom/bootrom.bin
WEB_FW_STAMP := $(OBJDIR)/.preload-$(subst /,_,$(OUT_DIR))
$(WEB_FW_STAMP): FORCE
	@mkdir -p $(dir $@)
	@set -e; { if [ -f "$(WEB_FW)" ]; then \
	  cksum "$(WEB_FW)"; \
	  if [ -f "$(WEB_ARM_BOOT)" ]; then cksum "$(WEB_ARM_BOOT)"; fi; \
	fi; } > "$@.tmp"; \
	if cmp -s "$@.tmp" "$@"; then rm -f "$@.tmp"; else mv "$@.tmp" "$@"; fi

$(OUT_JS): $(APP_OBJS) $(CORE_OBJS) $(WEB_DSP_IMAGES) $(WEB_CALL_FIXTURE) $(WEB_FW_STAMP)
	@mkdir -p $(dir $@)
	@set -e; if [ -f "$(WEB_FW)" ]; then \
	  echo "[web] preloading firmware: $(WEB_FW)"; \
	  set -- --preload-file "$(WEB_FW)@/fw.fls"; \
	  if [ -f "$(WEB_ARM_BOOT)" ]; then \
	    set -- "$$@" --preload-file "$(WEB_ARM_BOOT)@/firmware/bootrom/bootrom.bin"; \
	  fi; \
	  $(EMCC) $(LDFLAGS) "$$@" $(WEB_PRELOAD) $(APP_OBJS) $(CORE_OBJS) -o $(OUT_JS); \
	  cksum "$(OUT_DIR)/dct3.data" > "$(WEB_FW_STAMP).data"; \
	else \
	  echo "[web] no firmware at '$(WEB_FW)' — building without handset flash or a supplied reset page"; \
	  $(EMCC) $(LDFLAGS) $(WEB_PRELOAD) $(APP_OBJS) $(CORE_OBJS) -o $(OUT_JS); \
	  if [ -z "$(strip $(WEB_PRELOAD))" ] && [ -f "$(WEB_FW_STAMP).data" ] && \
	     [ -f "$(OUT_DIR)/dct3.data" ] && \
	     cksum "$(OUT_DIR)/dct3.data" | cmp -s - "$(WEB_FW_STAMP).data"; then \
	    rm -f "$(OUT_DIR)/dct3.data" "$(WEB_FW_STAMP).data"; \
	  fi; \
	fi

# Content-address the immutable web assets (hashed filenames + no-store manifest)
# so the browser can never serve a stale core. Re-runs when the wasm, the UI
# harness, or the loader change. See tools/web_fingerprint.mjs.
$(MANIFEST): $(OUT_JS) web/main.js web/sim-cards.js web/mu4.js web/pcm.js \
             web/irda-port.js web/irda-peer.js web/irda-ui.js web/index.html tools/web_fingerprint.mjs
	@node tools/web_fingerprint.mjs $(OUT_DIR)

$(OBJDIR)/src/%.o: src/%.c
	@mkdir -p $(dir $@)
	$(EMCC) $(CFLAGS) -MMD -MP -MF "$(@:.o=.d)" -c $< -o $@

$(OBJDIR)/third_party/gsm610/%.o: third_party/gsm610/%.c
	@mkdir -p $(dir $@)
	$(EMCC) $(CFLAGS) -MMD -MP -MF "$(@:.o=.d)" -c $< -o $@

$(OBJDIR)/third_party/mgba-arm/src/%.o: third_party/mgba-arm/src/%.c
	@mkdir -p $(dir $@)
	$(EMCC) $(CORE_CFLAGS) -MMD -MP -MF "$(@:.o=.d)" -c $< -o $@

# Standalone compile check for the vendored core (no link).
check-core: $(CORE_OBJS)
	@echo "mGBA ARM core compiles for wasm32 ($(words $(CORE_OBJS)) objects)."

# --- Native test suite: one self-contained gcc build, no shared objects ---
TEST_BIN    := build/dct3_test
TEST_SRCS   := tests/test_core.c src/core/dct3_core.c src/core/dct3_debug_stub.c $(CORE_SRCS)
TEST_BASE_CFLAGS := -std=gnu99 -O1 -g -Wall $(APP_INC) -Itools $(DEFS)
TEST_CFLAGS := $(TEST_BASE_CFLAGS) $(NATIVE_MODEL_DEFS)
# Optimized native build for boot_trace/gui: the co-sim is an interpreter in a
# tight loop (ARM core + 4x C54x per step) — -O1 -g left ~2-3x on the table.
# -O2 keeps -g line info. make test guards correctness; default boot stays
# byte-identical (integer interpreters are opt-level-stable). 2026-06-09.
# -flto: the hot loop is dominated by cheap cross-TU helpers
# (dsp54_hpi_read/peek per cosim tick, the harness hooks) that the per-file build
# could not inline; LTO inlines them and ~doubles the 5110 cosim rate (0.44->0.75x
# realtime), lifting non-cosim models well past realtime. -O3/-march=native were
# tried and REGRESSED (interpreter I-cache pressure) — keep -O2. Integer-stable:
# `make guard` stays byte-identical.
TRACE_CFLAGS := -std=gnu99 -O2 -flto -g -Wall $(APP_INC) -Itools $(DEFS)
TEST_WR_BIN := build/dct3_test_wr
TEST_GUEST_STEP_BIN := build/dct3_test_guest_step
TEST_MAD2_BIN := build/dct3_test_mad2
FLASH_DEVICE_SRCS := src/hw/flash/flash.c src/hw/flash/geometry.c src/hw/flash/jedec.c src/hw/flash/lrs13071.c
TEST_FLASH_CATALOGUE_BIN := build/dct3_test_flash_catalogue
TEST_FLASH_JEDEC_BIN := build/dct3_test_flash_jedec
TEST_FLASH_TIME_BIN := build/dct3_test_flash_time
TEST_FLASH_FETCH_BIN := build/dct3_test_flash_fetch
TEST_HANDSET_DUMP_BIN := build/dct3_test_handset_dump
TEST_FLASH_LOCK_BIN := build/dct3_test_flash_lock
TEST_FLASH_SHARP_BIN := build/dct3_test_flash_sharp
TEST_MACHINE_WARM_RESET_BIN := build/dct3_test_machine_warm_reset
TEST_MDI_BIN := build/dct3_test_mdi
TEST_MDI_GSM_STATE_BIN := build/dct3_test_mdi_gsm_state
TEST_MDI_QUEUE_BIN := build/dct3_test_mdi_queue
TEST_GSM_DL_BIN := build/dct3_test_gsm_dl
TEST_GSM_GMSK_BIN := build/dct3_test_gsm_gmsk
TEST_GSM_FCCH_DETECTOR_BIN := build/dct3_test_gsm_radio_fcch_detector
TEST_COBBA_RF_FCCH_BIN := build/dct3_test_cobba_rf_fcch
TEST_COBBA_RF_SCH_BIN := build/dct3_test_cobba_rf_sch
TEST_COBBA_LAURENT_ROUNDTRIP_BIN := build/dct3_test_cobba_laurent_roundtrip
TEST_DSP54_FCCH_SIGNAL_OBSERVER_BIN := build/dct3_test_dsp54_fcch_signal_observer
TEST_COBBA_RF_PHASE_CONTRACT_BIN := build/dct3_test_cobba_rf_phase_contract
TEST_GSM_RACH_BIN := build/dct3_test_gsm_rach
TEST_GSM_AGCH_BIN := build/dct3_test_gsm_agch
TEST_GSM_UL_BIN := build/dct3_test_gsm_ul
TEST_GSM_UA_BIN := build/dct3_test_gsm_ua
TEST_GSM_CLOCKS_BIN := build/dct3_test_gsm_clocks
TEST_GSM_BTS_BIN := build/dct3_test_gsm_bts
TEST_GSM_BTS_SI_BIN := build/dct3_test_gsm_bts_si
TEST_GSM_BTS_AIR_BIN := build/dct3_test_gsm_bts_air
TEST_GSM_BTS_CLOCK_BIN := build/dct3_test_gsm_bts_clock
TEST_GSM_BTS_HLE_BIN := build/dct3_test_gsm_bts_hle
TEST_GSM_CALL_BIN := build/dct3_test_gsm_call
TEST_GSM_MT_CALL_BIN := build/dct3_test_gsm_mt_call
TEST_GSM_CALL_ADAPTER_BIN := build/dct3_test_gsm_call_adapter
TEST_GSM_CALL_P1_RETRY_BIN := build/dct3_test_gsm_call_p1_retry
TEST_GSM_SS_BIN := build/dct3_test_gsm_ss
TEST_GSM_MO_CALL_BIN := build/dct3_test_gsm_mo_call
TEST_GSM_MO_CALL_ADAPTER_BIN := build/dct3_test_gsm_mo_call_adapter
TEST_GSM_LINK_WIRE_BIN := build/dct3_test_gsm_link_wire
TEST_GSM_LINK_AGENT_BIN := build/dct3_test_gsm_link_agent
TEST_GSM_LINK_QUIC_BIN := build/dct3_test_gsm_link_quic
TEST_GSM_LINK_WORKER_BIN := build/dct3_test_gsm_link_worker
OPENSSL_SYSROOT := build/sysroot-openssl
OPENSSL_STAMP := $(OPENSSL_SYSROOT)/.extracted
include mk/native_platform.mk
TEST_GSM_SMS_BIN := build/dct3_test_gsm_sms
TEST_GSM_MT_SMS_BIN := build/dct3_test_gsm_mt_sms
TEST_GSM_MO_SMS_BIN := build/dct3_test_gsm_mo_sms
TEST_GSM_MO_SMS_ADAPTER_BIN := build/dct3_test_gsm_mo_sms_adapter
TEST_GSM_SMS_LOOPBACK_BIN := build/dct3_test_gsm_sms_loopback
TEST_GSM_MM_BIN := build/dct3_test_gsm_mm
TEST_GSM_MIXED_CHAIN_BIN := build/dct3_test_gsm_mixed_chain
TEST_REGISTRATION_OBSERVER_BIN := build/dct3_test_registration_observer
TEST_REGISTRATION_SOURCES_BIN := build/dct3_test_registration_sources
TEST_REGISTRATION_BTS_OBSERVER_BIN := build/dct3_test_registration_bts_observer
TEST_REGISTRATION_BTS_TRACE_BIN := build/dct3_test_registration_bts_trace
TEST_REGISTRATION_RUN_BIN := build/dct3_test_registration_run
TEST_GSM_LIVE_PEER_AUDIO_BIN := build/dct3_test_gsm_live_peer_audio
TEST_GSM_LINK_PORTS_BIN := build/dct3_test_gsm_link_ports
TEST_GSM_LIVE_PEER_PCM_BIN := build/dct3_test_gsm_live_peer_pcm
TEST_GUI_KEY_RECORD_BIN := build/dct3_test_gui_key_record
TEST_COSIM_LIVE_PEER_ACTIONS_BIN := build/dct3_test_cosim_live_peer_actions
TEST_COSIM_LIVE_PEER_MO_PRELUDE_BIN := build/dct3_test_cosim_live_peer_mo_prelude
TEST_GSM_LIVE_PEER_LINK_MT_BIN := build/dct3_test_gsm_live_peer_link_mt
TEST_COSIM_RF_MONITOR_BIN := build/dct3_test_cosim_rf_monitor
TEST_COSIM_GUI_RF_BIN := build/dct3_test_gui_rf_monitor
TEST_COSIM_RF_SPECTRUM_BIN := build/dct3_test_cosim_rf_spectrum
COSIM_LIVE_PEER_MO_PRELUDE_UA_STUB_OBJ := build/cosim_live_peer_mo_ua_ledger.o
TEST_NATIVE_D2M_BIN := build/dct3_test_native_d2m
TEST_NATIVE_D2M_ADAPTER_BIN := build/dct3_test_native_d2m_adapter
TEST_NSE1_CAPTURE_BIN := build/dct3_test_nse1_capture
TEST_PCM_LOOPBACK_BIN := build/dct3_test_pcm_loopback
TEST_PCM_INPUT_BIN := build/dct3_test_pcm_input
PCM_RESAMPLE_BIN := build/dct3_pcm_resample
TEST_RF_INTERFERENCE_BIN := build/dct3_test_rf_interference
TEST_5510_DIGIT_BRIDGE_BIN := build/dct3_test_5510_digit_bridge
TEST_5510_SOFTKEY_WEDGE_BIN := build/dct3_test_5510_softkey_wedge
TEST_5510_COMMS_LIVENESS_BIN := build/dct3_test_5510_comms_liveness

pcm-loopback-test: $(TEST_PCM_LOOPBACK_BIN)
	@./$(TEST_PCM_LOOPBACK_BIN)

nse1-capture-test: $(TEST_NSE1_CAPTURE_BIN)
	@./$(TEST_NSE1_CAPTURE_BIN)

gsm-mt-sms-test: $(TEST_GSM_MT_SMS_BIN)
	@./$(TEST_GSM_MT_SMS_BIN)

TEST_GSM_MT_SMS_ADAPTER_BIN := build/dct3_test_gsm_mt_sms_adapter
gsm-mt-sms-adapter-test: $(TEST_GSM_MT_SMS_ADAPTER_BIN)
	@./$(TEST_GSM_MT_SMS_ADAPTER_BIN)

.PHONY: gsm-mt-sms-status-report-adapter-test
gsm-mt-sms-status-report-adapter-test: $(TEST_GSM_MT_SMS_ADAPTER_BIN)
	@./$(TEST_GSM_MT_SMS_ADAPTER_BIN) status-report
test: gsm-mt-sms-status-report-adapter-test

gsm-mo-sms-test: $(TEST_GSM_MO_SMS_BIN)
	@./$(TEST_GSM_MO_SMS_BIN)

gsm-mo-sms-adapter-test: $(TEST_GSM_MO_SMS_ADAPTER_BIN)
	@./$(TEST_GSM_MO_SMS_ADAPTER_BIN)

gsm-sms-loopback-test: $(TEST_GSM_SMS_LOOPBACK_BIN)
	@./$(TEST_GSM_SMS_LOOPBACK_BIN)

gsm-mixed-chain-test: $(TEST_GSM_MIXED_CHAIN_BIN)
	@./$(TEST_GSM_MIXED_CHAIN_BIN)

registration-observer-test: $(TEST_REGISTRATION_OBSERVER_BIN)
	@./$(TEST_REGISTRATION_OBSERVER_BIN)

registration-sources-test: $(TEST_REGISTRATION_SOURCES_BIN)
	@./$(TEST_REGISTRATION_SOURCES_BIN)

registration-bts-observer-test: $(TEST_REGISTRATION_BTS_OBSERVER_BIN)
	@./$(TEST_REGISTRATION_BTS_OBSERVER_BIN)

registration-bts-trace-test: $(TEST_REGISTRATION_BTS_TRACE_BIN)
	@./$(TEST_REGISTRATION_BTS_TRACE_BIN)

registration-run-test: $(TEST_REGISTRATION_RUN_BIN)
	@./$(TEST_REGISTRATION_RUN_BIN)

registration-setup-test: tests/test_registration_setup.py
	@python3 tests/test_registration_setup.py

build/dct3_test_fiasco: tests/test_fiasco.c tools/fiasco.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_fiasco.c -o $@

.PHONY: fiasco-test
fiasco-test: build/dct3_test_fiasco
	@./build/dct3_test_fiasco
.PHONY: fbus-client-test fbus-startup-test
fbus-client-test: tests/test_fbus_identify.py tools/fbus_identify.py tools/fbus_startup.py
	@python3 tests/test_fbus_identify.py

# Requires local stock firmware, MU4 and a GUI build. Keep each handset
# in its own process and preserve a private, bounded wire capture per run.
fbus-startup-test: gui
	@set -e; for model in 5510 3310; do for backend in 1 0; do \
	  ./run $$model fbus cosim=$$backend --warm --repeat 2 --negative; \
	done; done

threaded-frontier-test: build/dct3_boot_trace tests/test_threaded_frontier.py
	@python3 tests/test_threaded_frontier.py

gsm-live-peer-audio-test: $(TEST_GSM_LIVE_PEER_AUDIO_BIN)
	@./$(TEST_GSM_LIVE_PEER_AUDIO_BIN)

gsm-link-ports-test: $(TEST_GSM_LINK_PORTS_BIN)
	@./$(TEST_GSM_LINK_PORTS_BIN)

build/dct3_test_gsm_link_playout_rtt: tests/test_gsm_link_playout_rtt.c src/gsm/bts/gsm_link_endpoint.c src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h src/gsm/bts/gsm_bts_tch_fs_ul.h src/gsm/l1/gsm_dl.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -pthread tests/test_gsm_link_playout_rtt.c src/gsm/bts/gsm_link_endpoint.c -o $@

.PHONY: gsm-link-playout-rtt-test
gsm-link-playout-rtt-test: build/dct3_test_gsm_link_playout_rtt
	@./build/dct3_test_gsm_link_playout_rtt
test: gsm-link-playout-rtt-test

gsm-live-peer-pcm-test: $(TEST_GSM_LIVE_PEER_PCM_BIN)
	@./$(TEST_GSM_LIVE_PEER_PCM_BIN)

gui-key-record-test: $(TEST_GUI_KEY_RECORD_BIN)
	@./$(TEST_GUI_KEY_RECORD_BIN)

gsm-call-p1-retry-test: $(TEST_GSM_CALL_P1_RETRY_BIN)
	@./$(TEST_GSM_CALL_P1_RETRY_BIN)

cosim-live-peer-actions-test: $(TEST_COSIM_LIVE_PEER_ACTIONS_BIN)
	@./$(TEST_COSIM_LIVE_PEER_ACTIONS_BIN)

cosim-live-peer-mo-prelude-test: $(TEST_COSIM_LIVE_PEER_MO_PRELUDE_BIN)
	@./$(TEST_COSIM_LIVE_PEER_MO_PRELUDE_BIN)

cosim-rf-monitor-test: $(TEST_COSIM_RF_MONITOR_BIN)
	@./$(TEST_COSIM_RF_MONITOR_BIN)

cosim-gui-rf-test: $(TEST_COSIM_GUI_RF_BIN)
	@./$(TEST_COSIM_GUI_RF_BIN)

cosim-rf-spectrum-test: $(TEST_COSIM_RF_SPECTRUM_BIN)
	@./$(TEST_COSIM_RF_SPECTRUM_BIN)

COSIM_MONITOR_C54X_BUILD ?= lean
COSIM_MONITOR_PROFILE ?= 6150
# A forced diagnostic rebuild must preserve the launcher's qualified GUI pair.
COSIM_MONITOR_BUILD_DIR := build/cosim-monitor/$(COSIM_MONITOR_C54X_BUILD)
COSIM_MONITOR_OFF_BIN ?= $(COSIM_MONITOR_BUILD_DIR)/dct3_boot_trace
COSIM_MONITOR_ON_BIN ?= $(COSIM_MONITOR_BUILD_DIR)/dct3_boot_trace_gui
cosim-monitor-determinism-test: tests/test_cosim_monitor_determinism.py
	@mkdir -p "$(dir $(COSIM_MONITOR_OFF_BIN))" "$(dir $(COSIM_MONITOR_ON_BIN))"
	@$(MAKE) --no-print-directory -B -j1 C54X_BUILD=$(COSIM_MONITOR_C54X_BUILD) \
		TRACE_OBJDIR="$(COSIM_MONITOR_BUILD_DIR)/obj" TRACE_BIN="$(COSIM_MONITOR_OFF_BIN)" "$(COSIM_MONITOR_OFF_BIN)"
	@$(MAKE) --no-print-directory -B -j1 C54X_BUILD=$(COSIM_MONITOR_C54X_BUILD) \
		GUI_BIN="$(COSIM_MONITOR_ON_BIN)" "$(COSIM_MONITOR_ON_BIN)"
	@COSIM_MONITOR_PROFILE="$(COSIM_MONITOR_PROFILE)" COSIM_MONITOR_OFF_BIN="$(COSIM_MONITOR_OFF_BIN)" \
		COSIM_MONITOR_ON_BIN="$(COSIM_MONITOR_ON_BIN)" ./tests/test_cosim_monitor_determinism.py

gsm-radio-fcch-detector-test: $(TEST_GSM_FCCH_DETECTOR_BIN)
	@./$(TEST_GSM_FCCH_DETECTOR_BIN)

cobba-rf-fcch-test: $(TEST_COBBA_RF_FCCH_BIN)
	@./$(TEST_COBBA_RF_FCCH_BIN)

cobba-rf-sch-test: $(TEST_COBBA_RF_SCH_BIN)
	@./$(TEST_COBBA_RF_SCH_BIN)

cobba-laurent-roundtrip-test: $(TEST_COBBA_LAURENT_ROUNDTRIP_BIN)
	@./$(TEST_COBBA_LAURENT_ROUNDTRIP_BIN)

dsp54-fcch-signal-observer-test: $(TEST_DSP54_FCCH_SIGNAL_OBSERVER_BIN)
	@./$(TEST_DSP54_FCCH_SIGNAL_OBSERVER_BIN)

cobba-rf-phase-contract-test: $(TEST_COBBA_RF_PHASE_CONTRACT_BIN)
	@./$(TEST_COBBA_RF_PHASE_CONTRACT_BIN)

$(TEST_GSM_MT_SMS_ADAPTER_BIN): $(GSM_MT_SMS_ADAPTER_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_MT_SMS_ADAPTER_TEST)) -o $@

$(TEST_GSM_MT_SMS_BIN): $(GSM_MT_SMS_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_MT_SMS_TEST)) -o $@

$(TEST_GSM_MO_SMS_BIN): $(GSM_MO_SMS_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_MO_SMS_TEST)) -o $@

$(TEST_GSM_MO_SMS_ADAPTER_BIN): $(GSM_MO_SMS_ADAPTER_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_MO_SMS_ADAPTER_TEST)) -o $@

$(TEST_GSM_SMS_LOOPBACK_BIN): $(GSM_SMS_LOOPBACK_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_SMS_LOOPBACK_TEST)) -o $@

$(TEST_GSM_MM_BIN): $(GSM_MM_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_MM_TEST)) -o $@

$(TEST_GSM_MIXED_CHAIN_BIN): $(GSM_MIXED_CHAIN_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_MIXED_CHAIN_TEST)) -o $@

$(TEST_REGISTRATION_OBSERVER_BIN): $(REGISTRATION_OBSERVER_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(REGISTRATION_OBSERVER_TEST)) -o $@

$(TEST_REGISTRATION_SOURCES_BIN): $(REGISTRATION_SOURCES_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(REGISTRATION_SOURCES_TEST)) -o $@

$(TEST_REGISTRATION_BTS_OBSERVER_BIN): $(REGISTRATION_BTS_OBSERVER_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(REGISTRATION_BTS_OBSERVER_TEST)) -o $@

$(TEST_REGISTRATION_BTS_TRACE_BIN): $(REGISTRATION_BTS_TRACE_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(REGISTRATION_BTS_TRACE_TEST)) -o $@

$(TEST_REGISTRATION_RUN_BIN): $(REGISTRATION_RUN_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(REGISTRATION_RUN_TEST)) -o $@

$(TEST_GSM_LIVE_PEER_AUDIO_BIN): $(GSM_LIVE_PEER_AUDIO_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_LIVE_PEER_AUDIO_TEST)) -o $@

$(TEST_GSM_LINK_PORTS_BIN): $(GSM_LINK_PORTS_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -pthread $(filter %.c,$(GSM_LINK_PORTS_TEST)) -o $@

$(TEST_GSM_LIVE_PEER_PCM_BIN): $(GSM_LIVE_PEER_PCM_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_LIVE_PEER_PCM_TEST)) -o $@

GUI_KEY_RECORD_TEST := tests/test_gui_key_record.c tools/gui_key_record.c tools/gui_key_record.h
$(TEST_GUI_KEY_RECORD_BIN): $(GUI_KEY_RECORD_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GUI_KEY_RECORD_TEST)) -o $@

$(TEST_COSIM_LIVE_PEER_ACTIONS_BIN): $(COSIM_LIVE_PEER_ACTIONS_TEST) tests/test_cosim_live_peer_audio.h tests/test_cosim_live_peer_actions_lifecycle.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -ffunction-sections -fdata-sections $(filter %.c,$(COSIM_LIVE_PEER_ACTIONS_TEST)) -Wl,--gc-sections -o $@

$(COSIM_LIVE_PEER_MO_PRELUDE_UA_STUB_OBJ): Makefile src/gsm/bts/gsm_bts_ports.h
	@mkdir -p build
	@printf '%s\n' \
	  '#include "mad2/cobba.h"' \
	  '#include "hw/cobba/cobba.h"' \
	  'void cobba_rf_ua_ledger(CobbaRfOwner *o, GsmBtsUa *out)' \
	  ' {' \
	  '    GsmBtsState *bts = o ? o->bts : NULL;' \
	  '    if (out) *out = bts ? bts->ua : (GsmBtsUa){0};' \
	  ' }' | $(CC) $(TEST_CFLAGS) -ffunction-sections -fdata-sections -x c -c -o $@ -

$(TEST_COSIM_LIVE_PEER_MO_PRELUDE_BIN): $(COSIM_LIVE_PEER_MO_PRELUDE_TEST) $(COSIM_LIVE_PEER_MO_PRELUDE_UA_STUB_OBJ)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -ffunction-sections -fdata-sections $(filter %.c,$(COSIM_LIVE_PEER_MO_PRELUDE_TEST)) $(COSIM_LIVE_PEER_MO_PRELUDE_UA_STUB_OBJ) -Wl,--gc-sections -o $@

$(TEST_GSM_LIVE_PEER_LINK_MT_BIN): $(GSM_LINK_MT_TEST) $(COSIM_LIVE_PEER_MO_PRELUDE_UA_STUB_OBJ)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -ffunction-sections -fdata-sections $(filter %.c,$(GSM_LINK_MT_TEST)) $(COSIM_LIVE_PEER_MO_PRELUDE_UA_STUB_OBJ) -Wl,--gc-sections -o $@

$(TEST_COSIM_RF_MONITOR_BIN): $(COSIM_RF_MONITOR_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(C54X_INC) -ffunction-sections -fdata-sections $(filter %.c,$(COSIM_RF_MONITOR_TEST)) -Wl,--gc-sections -o $@

$(TEST_COSIM_GUI_RF_BIN): $(COSIM_GUI_RF_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDCT3_SDL $(SDL_CFLAGS) -ffunction-sections -fdata-sections $(filter %.c,$(COSIM_GUI_RF_TEST)) -Wl,--gc-sections $(SDL_LIBS) -o $@

$(TEST_COSIM_RF_SPECTRUM_BIN): $(COSIM_RF_SPECTRUM_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -ffunction-sections -fdata-sections $(filter %.c,$(COSIM_RF_SPECTRUM_TEST)) -Wl,--gc-sections -lm -o $@

TEST_COBBA_RACH_BIN := build/dct3_test_cobba_rach
TEST_COBBA_P1_DONE_BIN := build/dct3_test_cobba_p1_done
TEST_COBBA_TX_BIN := build/dct3_test_cobba_tx_bridge
TEST_COBBA_UA_BIN := build/dct3_test_cobba_ua
# Include diagnostic-only scheduler fixtures under the selected build mode.
$(TEST_COBBA_UA_BIN): TEST_CFLAGS += $(C54X_DIAG_DEFS)
TEST_COBBA_TARGET_ARM_BIN := build/dct3_test_cobba_target_arm
TEST_COBBA_CAPTURE_POISON_BIN := build/dct3_test_cobba_capture_poison
TEST_COBBA_FACCH_DL_TARGET_ERA_BIN := build/dct3_test_cobba_facch_dl_target_era
TEST_COBBA_FCCH_FRAMING_BIN := build/dct3_test_cobba_fcch_framing
TEST_COBBA_HOLD_SCH_DECODE_BIN := build/dct3_test_cobba_hold_sch_decode
TEST_COBBA_BCCH_CATCHUP_BIN := build/dct3_test_cobba_bcch_catchup
TEST_COBBA_MO_DISC_BIN := build/dct3_test_cobba_mo_disc
TEST_COBBA_MO_DISC_LATE_BIN := build/dct3_test_cobba_mo_disc_late
TEST_COBBA_MO_DISC_DEFERRED_BIN := build/dct3_test_cobba_mo_disc_deferred
TEST_COBBA_CONTRACT_BIN := build/dct3_test_cobba_contract
TEST_COBBA_RF_OWNER_BIN := build/dct3_test_cobba_rf_owner
TEST_COBBA_SDCCH_DL_BIN := build/dct3_test_cobba_sdcch_dl
TEST_COBBA_FACCH_DL_SERVE_BIN := build/dct3_test_cobba_facch_dl_serve
TEST_COBBA_TCHFILL_SERVE_BIN := build/dct3_test_cobba_tchfill_serve
TEST_COBBA_TCH_SYNC_INHERIT_BIN := build/dct3_test_cobba_tch_sync_inherit
TEST_COBBA_TCH_RETUNE_READ_BIN := build/dct3_test_cobba_tch_retune_read
TEST_COBBA_TCH_SACCH_SERVE_BIN := build/dct3_test_cobba_tch_sacch_serve
TEST_BTS_OWNERSHIP_BIN := build/dct3_test_bts_config_ownership
TEST_C54X_RF_BIN := build/dct3_test_c54x_rf_transport
TEST_BRIDGE_CONTRACTS_BIN := build/dct3_test_dsp54_bridge_contracts
$(TEST_BRIDGE_CONTRACTS_BIN): tests/test_dsp54_port_observers.h tests/test_dsp54_receiver_scan.h
$(TEST_BRIDGE_CONTRACTS_BIN): tests/test_dsp54_bridge_clock_grants.h tests/test_dsp54_codec_audio.h src/hw/cobba/cobba_audio.h
TEST_A5_P0F_CONTRACT_BIN := build/dct3_test_dsp54_a5_p0f_contract
TEST_DSP54_DIAG_EDGE_IO_BIN := build/dct3_test_dsp54_diag_edge_io

# Capture geometry is a header-only contract included by native RF edge code
# and its direct test closures. Keep these as prerequisites only; compile
# recipes enumerate source inputs explicitly.
RF_CAPTURE_GEOMETRY_TEST_BINS := \
    $(TEST_COBBA_RACH_BIN) $(TEST_COBBA_P1_DONE_BIN) $(TEST_COBBA_TX_BIN) \
    $(TEST_COBBA_UA_BIN) $(TEST_COBBA_TARGET_ARM_BIN) $(TEST_COBBA_CAPTURE_POISON_BIN) \
    $(TEST_COBBA_FACCH_DL_TARGET_ERA_BIN) $(TEST_COBBA_FCCH_FRAMING_BIN) \
    $(TEST_COBBA_HOLD_SCH_DECODE_BIN) $(TEST_COBBA_BCCH_CATCHUP_BIN) $(TEST_COBBA_MO_DISC_BIN) \
    $(TEST_COBBA_MO_DISC_LATE_BIN) $(TEST_COBBA_MO_DISC_DEFERRED_BIN) \
    $(TEST_COBBA_CONTRACT_BIN) $(TEST_COBBA_SDCCH_DL_BIN) $(TEST_COBBA_FACCH_DL_SERVE_BIN) $(TEST_COBBA_TCHFILL_SERVE_BIN) $(TEST_COBBA_TCH_SYNC_INHERIT_BIN) \
    $(TEST_BTS_OWNERSHIP_BIN) $(TEST_C54X_RF_BIN) \
    $(TEST_BRIDGE_CONTRACTS_BIN) $(TEST_ROM4_ALLRSSI_BIN)
$(RF_CAPTURE_GEOMETRY_TEST_BINS): $(RF_CAPTURE_GEOMETRY_HEADERS)
$(TEST_COSIM_RF_MONITOR_BIN) $(TEST_COBBA_RF_SCH_BIN) $(TEST_COBBA_LAURENT_ROUNDTRIP_BIN) \
$(TEST_COBBA_TCH_RETUNE_READ_BIN) $(TEST_COBBA_TCH_SACCH_SERVE_BIN): src/hw/cobba/cobba_capture_internal.h

$(TEST_A5_P0F_CONTRACT_BIN): tests/test_dsp54_a5_p0f_contract.c $(C54X_A5_P0F_CONTRACT_SUPPORT)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -Isrc -I$(DSP_C54X_DIR) tests/test_dsp54_a5_p0f_contract.c $(C54X_A5_P0F_CONTRACT_SRC) -o $@

$(TEST_DSP54_DIAG_EDGE_IO_BIN): tests/test_dsp54_diag_edge_io.c src/harness/diagnostics/dsp54_diag_edge_io.c src/harness/diagnostics/dsp54_diag_edge_io.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -ffunction-sections -fdata-sections -Isrc \
		tests/test_dsp54_diag_edge_io.c src/harness/diagnostics/dsp54_diag_edge_io.c \
		-Wl,--gc-sections -o $@

TEST_ROM4_ALLRSSI_BIN := build/dct3_test_rom4_allrssi
TEST_DSP_BACKEND_SELECT_BIN := build/dct3_test_dsp_backend_select
TEST_DSP_DROM_SELECT_BIN := build/dct3_test_dsp_drom_select
TEST_DSP_IMAGE_SELECT_BIN := build/dct3_test_dsp_image_select
TEST_DSP_IMAGE_CATALOG_BIN := build/dct3_test_dsp_image_catalog
TEST_DSP54_RF_SYNTH_ROUTE_BIN := build/dct3_test_dsp54_rf_synth_route
TEST_DSP_MDI_TRACE_BIN := build/dct3_test_dsp_mdi_trace
TEST_DSP54_HPI_TRACE_BIN := build/dct3_test_dsp54_hpi_trace
TEST_DSP54_UPLOAD_TRACE_BIN := build/dct3_test_dsp54_upload_trace
TEST_DSP54_RESET_TRACE_BIN := build/dct3_test_dsp54_reset_trace
TEST_DSP54_LIFECYCLE_TRACE_BIN := build/dct3_test_dsp54_lifecycle_trace
TEST_DSP54_SYNTH_TRACE_BIN := build/dct3_test_dsp54_synth_trace
TEST_DSP54_RF_SCHEDULE_TRACE_BIN := build/dct3_test_dsp54_rf_schedule_trace
TEST_ROM6_CSD_TRACE_BIN := build/dct3_test_rom6_csd_trace
TEST_DSP54_HPI_REPORT_TRACE_BIN := build/dct3_test_dsp54_hpi_report_trace
TEST_MO_TCH_DIAG_BIN := build/dct3_test_mo_tch_diag
TEST_CTSI_SLOTTIMER_BIN := build/dct3_test_ctsi_slottimer
TEST_DSP54_TX_RAM_ORACLE_BIN := build/dct3_test_dsp54_diag_tx_ram_oracle
TEST_DSP54_RX_CONJUGATION_BIN := build/dct3_test_dsp54_diag_rx_conjugation
TEST_DSP54_RF_COUNTER_BIN := build/dct3_test_dsp54_rf_counter
TEST_DSP54_TIMED_OUTPUT_BIN := build/dct3_test_dsp54_timed_output
TEST_DSP_IMAGE_PAGE1_BIN := build/dct3_test_dsp_image_page1
TEST_RACH_RETRIGGER_BIN := build/dct3_test_rach_retrigger_gate
TEST_POSTMORTEM_BIN := build/dct3_test_postmortem
TEST_SNAPSHOT_SECTIONS_BIN := build/dct3_test_snapshot_sections
TEST_SIMLOCK_PROVISION_BIN := build/dct3_test_simlock_provision
TEST_SELFTEST_PROVISION_BIN := build/dct3_test_selftest_provision
TEST_ROM6_IDENTITY_BIN := build/dct3_test_rom6_identity
TEST_ROM6_AUDIO_BIN := build/dct3_test_rom6_audio_provision
TEST_ROM6_IDENTITY_2100_BIN := build/dct3_test_rom6_identity_2100
TEST_ROM6_IDENTITY_ORIGIMEI_BIN := build/dct3_test_rom6_identity_origimei
TEST_ROM6_IDENTITY_PROFILES_BIN := build/dct3_test_rom6_identity_profiles
TEST_ROM6_MANIFEST_BIN := build/dct3_test_rom6_manifest
TEST_BOOT_TRACE_IO_BIN := build/dct3_test_boot_trace_io
TEST_BOOT_TRACE_CONFIG_BIN := build/dct3_test_boot_trace_config
TEST_BOOT_TRACE_RELEASE_CONFIG_BIN := build/dct3_test_boot_trace_config_release
TEST_LINK_BOOTSTRAP_BIN := build/dct3_test_gsm_link_bootstrap
TEST_OBSERVATION_BIN := build/dct3_test_observation
TEST_DSP_TRANSPORT_BIN := build/dct3_test_dsp_transport
TEST_DSP_DOMAIN_WORKER_BIN := build/dct3_test_dsp_domain_worker
TEST_2100_KEYPAD_MATRIX_BIN := build/dct3_test_2100_keypad_matrix
TEST_KEYPAD_BOOT_HOLD_BIN := build/dct3_test_keypad_boot_hold
TEST_3610_MEMMAP_BIN := build/dct3_test_3610_memmap
DBGCON_BIN := build/dct3_dbgcon_selftest

TEST_TARGETS :=  $(TEST_BIN) $(TEST_WR_BIN) $(TEST_MAD2_BIN) $(TEST_MDI_BIN) $(TEST_MDI_GSM_STATE_BIN) $(TEST_MDI_QUEUE_BIN) $(TEST_GSM_DL_BIN) $(TEST_GSM_GMSK_BIN) $(TEST_GSM_RACH_BIN) $(TEST_GSM_AGCH_BIN) $(TEST_GSM_UL_BIN) $(TEST_GSM_UA_BIN) $(TEST_GSM_CLOCKS_BIN) $(TEST_GSM_BTS_BIN) $(TEST_GSM_BTS_SI_BIN) $(TEST_GSM_BTS_AIR_BIN) $(TEST_GSM_BTS_CLOCK_BIN) $(TEST_GSM_BTS_HLE_BIN) $(TEST_GSM_CALL_BIN) $(TEST_GSM_MT_CALL_BIN) $(TEST_GSM_CALL_ADAPTER_BIN) $(TEST_GSM_CALL_P1_RETRY_BIN) $(TEST_GSM_LIVE_PEER_AUDIO_BIN) $(TEST_GSM_LINK_PORTS_BIN) $(TEST_GSM_LIVE_PEER_PCM_BIN) $(TEST_GUI_KEY_RECORD_BIN) $(TEST_COSIM_LIVE_PEER_ACTIONS_BIN) $(TEST_COSIM_LIVE_PEER_MO_PRELUDE_BIN) $(TEST_GSM_LIVE_PEER_LINK_MT_BIN) $(TEST_COSIM_RF_MONITOR_BIN) $(TEST_COSIM_GUI_RF_BIN) $(TEST_COSIM_RF_SPECTRUM_BIN) cosim-monitor-determinism-test $(TEST_GSM_MO_CALL_BIN) $(TEST_GSM_MO_CALL_ADAPTER_BIN) $(TEST_GSM_LINK_WIRE_BIN) $(TEST_GSM_LINK_AGENT_BIN)    $(TEST_GSM_LINK_QUIC_BIN) $(TEST_GSM_LINK_WORKER_BIN)  $(TEST_GSM_SMS_BIN) $(TEST_GSM_MT_SMS_BIN) $(TEST_GSM_MT_SMS_ADAPTER_BIN) $(TEST_GSM_MO_SMS_BIN) $(TEST_GSM_MO_SMS_ADAPTER_BIN) $(TEST_GSM_SMS_LOOPBACK_BIN) $(TEST_GSM_MM_BIN) $(TEST_GSM_MIXED_CHAIN_BIN) build/test_gsm_sim $(TEST_NATIVE_D2M_BIN) $(TEST_NATIVE_D2M_ADAPTER_BIN) $(TEST_NSE1_CAPTURE_BIN) $(TEST_COBBA_RACH_BIN) $(TEST_COBBA_P1_DONE_BIN) $(TEST_COBBA_TX_BIN) $(TEST_COBBA_UA_BIN) $(TEST_COBBA_TARGET_ARM_BIN) $(TEST_COBBA_CAPTURE_POISON_BIN) $(TEST_COBBA_FACCH_DL_TARGET_ERA_BIN) $(TEST_COBBA_FCCH_FRAMING_BIN) $(TEST_COBBA_HOLD_SCH_DECODE_BIN) $(TEST_COBBA_BCCH_CATCHUP_BIN) $(TEST_COBBA_MO_DISC_BIN) $(TEST_COBBA_MO_DISC_LATE_BIN) $(TEST_COBBA_MO_DISC_DEFERRED_BIN) $(TEST_COBBA_CONTRACT_BIN) $(TEST_COBBA_RF_FCCH_BIN) $(TEST_COBBA_SDCCH_DL_BIN) $(TEST_COBBA_FACCH_DL_SERVE_BIN) $(TEST_COBBA_TCHFILL_SERVE_BIN) $(TEST_COBBA_TCH_SYNC_INHERIT_BIN) $(TEST_COBBA_TCH_RETUNE_READ_BIN) $(TEST_COBBA_TCH_SACCH_SERVE_BIN) $(TEST_BTS_OWNERSHIP_BIN) $(TEST_C54X_RF_BIN) $(TEST_COBBA_RF_PHASE_CONTRACT_BIN) $(TEST_BRIDGE_CONTRACTS_BIN) $(TEST_ROM4_ALLRSSI_BIN) $(TEST_DSP_BACKEND_SELECT_BIN) $(TEST_DSP_DROM_SELECT_BIN) $(TEST_DSP_IMAGE_SELECT_BIN) $(TEST_CTSI_SLOTTIMER_BIN) $(TEST_RACH_RETRIGGER_BIN) $(TEST_POSTMORTEM_BIN) $(TEST_SNAPSHOT_SECTIONS_BIN) $(TEST_SIMLOCK_PROVISION_BIN) $(TEST_ROM6_IDENTITY_BIN) $(TEST_ROM6_MANIFEST_BIN) $(TEST_BOOT_TRACE_CONFIG_BIN) $(TEST_LINK_BOOTSTRAP_BIN) $(TEST_OBSERVATION_BIN) $(TEST_DSP_TRANSPORT_BIN) $(TEST_DSP_DOMAIN_WORKER_BIN) $(TEST_PCM_LOOPBACK_BIN) $(TEST_PCM_INPUT_BIN) $(TEST_RF_INTERFERENCE_BIN) $(TEST_5510_DIGIT_BRIDGE_BIN) $(TEST_5510_SOFTKEY_WEDGE_BIN) $(TEST_5510_COMMS_LIVENESS_BIN) $(DBGCON_BIN) $(TEST_DSP54_TIMED_OUTPUT_BIN) $(TEST_DSP54_RX_CONJUGATION_BIN)
TEST_TARGETS += $(TEST_ROM6_IDENTITY_PROFILES_BIN) $(TEST_2100_KEYPAD_MATRIX_BIN) $(TEST_KEYPAD_BOOT_HOLD_BIN) $(TEST_3610_MEMMAP_BIN) build/test_sim_migration
TEST_TARGETS += $(TEST_MACHINE_WARM_RESET_BIN) $(TEST_GUEST_STEP_BIN)
TEST_TARGETS += $(TEST_GSM_SS_BIN)
TEST_TARGETS += $(TEST_COBBA_RF_SCH_BIN)
TEST_TARGETS += $(TEST_COBBA_RF_OWNER_BIN)
TEST_TARGETS += $(TEST_COBBA_LAURENT_ROUNDTRIP_BIN)
TEST_TARGETS += $(TEST_ROM6_IDENTITY_2100_BIN)
TEST_TARGETS += $(TEST_ROM6_IDENTITY_ORIGIMEI_BIN)
TEST_TARGETS += $(TEST_SELFTEST_PROVISION_BIN)
TEST_TARGETS += $(TEST_DSP54_DIAG_EDGE_IO_BIN)
TEST_TARGETS += $(TEST_REGISTRATION_OBSERVER_BIN)
TEST_TARGETS += $(TEST_REGISTRATION_SOURCES_BIN)
TEST_TARGETS += $(TEST_REGISTRATION_BTS_OBSERVER_BIN)
TEST_TARGETS += $(TEST_REGISTRATION_BTS_TRACE_BIN)
TEST_TARGETS += $(TEST_REGISTRATION_RUN_BIN)
TEST_TARGETS += $(TEST_FLASH_CATALOGUE_BIN)
TEST_TARGETS += $(TEST_FLASH_JEDEC_BIN)
TEST_TARGETS += $(TEST_FLASH_TIME_BIN)
TEST_TARGETS += $(TEST_FLASH_FETCH_BIN)
TEST_TARGETS += $(TEST_HANDSET_DUMP_BIN)
TEST_TARGETS += $(TEST_FLASH_LOCK_BIN)
TEST_TARGETS += $(TEST_FLASH_SHARP_BIN)
TEST_TARGETS += $(TEST_BOOT_TRACE_RELEASE_CONFIG_BIN) $(TEST_BOOT_TRACE_IO_BIN)
test: $(TEST_TARGETS)
test: c54-test
test: msp430-test
TEST_EXTRA_TARGETS := $(TEST_DSP_IMAGE_CATALOG_BIN) $(TEST_DSP_MDI_TRACE_BIN) $(TEST_DSP54_HPI_TRACE_BIN) $(TEST_DSP54_UPLOAD_TRACE_BIN) $(TEST_DSP54_RESET_TRACE_BIN) $(TEST_DSP54_LIFECYCLE_TRACE_BIN) $(TEST_DSP54_SYNTH_TRACE_BIN) $(TEST_DSP54_RF_SCHEDULE_TRACE_BIN) $(TEST_ROM6_CSD_TRACE_BIN) $(TEST_DSP54_HPI_REPORT_TRACE_BIN) $(TEST_MO_TCH_DIAG_BIN) $(TEST_DSP54_RF_SYNTH_ROUTE_BIN)
test: $(TEST_EXTRA_TARGETS)
test: $(TEST_DSP_IMAGE_PAGE1_BIN)
test: registration-setup-test fbus-client-test fiasco-test
test: threaded-frontier-test
test: cap-test
test: $(TEST_A5_P0F_CONTRACT_BIN)
test: $(TEST_DSP54_RF_COUNTER_BIN) $(TEST_DSP54_TX_RAM_ORACLE_BIN) $(TEST_DSP54_RX_CONJUGATION_BIN)
	@./$(TEST_BIN)
	@./$(TEST_A5_P0F_CONTRACT_BIN)
	@./$(TEST_DSP54_DIAG_EDGE_IO_BIN)
	@./$(TEST_WR_BIN)
	@./$(TEST_GUEST_STEP_BIN)
	@./$(TEST_MAD2_BIN)
	@./$(TEST_FLASH_CATALOGUE_BIN)
	@./$(TEST_FLASH_JEDEC_BIN)
	@./$(TEST_FLASH_TIME_BIN)
	@./$(TEST_FLASH_FETCH_BIN)
	@./$(TEST_HANDSET_DUMP_BIN)
	@./$(TEST_FLASH_LOCK_BIN)
	@./$(TEST_FLASH_SHARP_BIN)
	@./$(TEST_MACHINE_WARM_RESET_BIN)
	@./$(TEST_DSP_BACKEND_SELECT_BIN)
	@./$(TEST_DSP_DROM_SELECT_BIN)
	@./$(TEST_DSP_IMAGE_SELECT_BIN)
	@./$(TEST_DSP_IMAGE_CATALOG_BIN)
	@./$(TEST_DSP_MDI_TRACE_BIN)
	@./$(TEST_DSP54_HPI_TRACE_BIN)
	@./$(TEST_DSP54_UPLOAD_TRACE_BIN)
	@./$(TEST_DSP54_RESET_TRACE_BIN)
	@./$(TEST_DSP54_LIFECYCLE_TRACE_BIN)
	@./$(TEST_DSP54_SYNTH_TRACE_BIN)
	@./$(TEST_DSP54_RF_SCHEDULE_TRACE_BIN)
	@./$(TEST_ROM6_CSD_TRACE_BIN)
	@./$(TEST_DSP54_HPI_REPORT_TRACE_BIN)
	@./$(TEST_MO_TCH_DIAG_BIN)
	@./$(TEST_DSP54_RF_SYNTH_ROUTE_BIN)
	@./$(TEST_CTSI_SLOTTIMER_BIN)
	@./$(TEST_RACH_RETRIGGER_BIN)
	@./$(TEST_DSP54_RF_COUNTER_BIN)
	@./$(TEST_DSP54_TX_RAM_ORACLE_BIN)
	@./$(TEST_DSP54_RX_CONJUGATION_BIN)
	@./$(TEST_DSP54_TIMED_OUTPUT_BIN)
	@./$(TEST_DSP_IMAGE_PAGE1_BIN)
	@./$(TEST_SIMLOCK_PROVISION_BIN)
	@./$(TEST_SELFTEST_PROVISION_BIN)
	@./$(TEST_ROM6_IDENTITY_BIN)
	@./$(TEST_ROM6_IDENTITY_PROFILES_BIN)
	@./$(TEST_ROM6_IDENTITY_ORIGIMEI_BIN)
	@./$(TEST_ROM6_MANIFEST_BIN)
	@./$(TEST_BOOT_TRACE_CONFIG_BIN)
	@./$(TEST_BOOT_TRACE_IO_BIN)
	@./$(TEST_BOOT_TRACE_RELEASE_CONFIG_BIN)
	@./$(TEST_LINK_BOOTSTRAP_BIN)
	@./$(TEST_OBSERVATION_BIN)
	@./$(TEST_DSP_TRANSPORT_BIN)
	@./$(TEST_DSP_DOMAIN_WORKER_BIN)
	@./$(TEST_POSTMORTEM_BIN)
	@./$(TEST_SNAPSHOT_SECTIONS_BIN)
	@./$(TEST_MDI_BIN)
	@./$(TEST_MDI_GSM_STATE_BIN)
	@./$(TEST_MDI_QUEUE_BIN)
	@./$(TEST_GSM_DL_BIN)
	@./$(TEST_GSM_GMSK_BIN)
	@./$(TEST_GSM_RACH_BIN)
	@./$(TEST_GSM_AGCH_BIN)
	@./$(TEST_GSM_UL_BIN)
	@./$(TEST_GSM_UA_BIN)
	@./$(TEST_GSM_CLOCKS_BIN)
	@./$(TEST_GSM_BTS_BIN)
	@./$(TEST_GSM_BTS_SI_BIN)
	@./$(TEST_GSM_BTS_AIR_BIN)
	@./$(TEST_GSM_BTS_CLOCK_BIN)
	@./$(TEST_GSM_BTS_HLE_BIN)
	@./$(TEST_GSM_CALL_BIN)
	@./$(TEST_GSM_MT_CALL_BIN)
	@./$(TEST_GSM_CALL_ADAPTER_BIN)
	@./$(TEST_GSM_CALL_P1_RETRY_BIN)
	@./$(TEST_GSM_LIVE_PEER_AUDIO_BIN)
	@./$(TEST_GSM_LINK_PORTS_BIN)
	@./$(TEST_GSM_LIVE_PEER_PCM_BIN)
	@./$(TEST_GUI_KEY_RECORD_BIN)
	@$(MAKE) --no-print-directory gui-key-event-test
	@./$(TEST_COSIM_LIVE_PEER_ACTIONS_BIN)
	@./$(TEST_COSIM_LIVE_PEER_MO_PRELUDE_BIN)
	@./$(TEST_GSM_LIVE_PEER_LINK_MT_BIN)
	@./$(TEST_COSIM_RF_MONITOR_BIN)
	@./$(TEST_COSIM_GUI_RF_BIN)
	@./$(TEST_COSIM_RF_SPECTRUM_BIN)
	@./$(TEST_GSM_SS_BIN)
	@./$(TEST_GSM_MO_CALL_BIN)
	@./$(TEST_GSM_MO_CALL_ADAPTER_BIN)
	@./$(TEST_GSM_LINK_WIRE_BIN)
	@./$(TEST_GSM_LINK_AGENT_BIN)
	@python3 -m unittest discover -s tests -p test_gsm_link_profile.py
	@./$(TEST_GSM_LINK_QUIC_BIN)
	@./$(TEST_GSM_LINK_WORKER_BIN)
	@./$(TEST_GSM_SMS_BIN)
	@./$(TEST_GSM_MT_SMS_BIN)
	@./$(TEST_GSM_MT_SMS_ADAPTER_BIN)
	@./$(TEST_GSM_MO_SMS_BIN)
	@./$(TEST_GSM_MO_SMS_ADAPTER_BIN)
	@./$(TEST_GSM_SMS_LOOPBACK_BIN)
	@./$(TEST_GSM_MM_BIN)
	@./$(TEST_GSM_MIXED_CHAIN_BIN)
	@./$(TEST_REGISTRATION_OBSERVER_BIN)
	@./$(TEST_REGISTRATION_SOURCES_BIN)
	@./$(TEST_REGISTRATION_BTS_OBSERVER_BIN)
	@./$(TEST_REGISTRATION_BTS_TRACE_BIN)
	@./$(TEST_REGISTRATION_RUN_BIN)
	@./build/test_gsm_sim
	@./$(TEST_NATIVE_D2M_BIN)
	@./$(TEST_NATIVE_D2M_ADAPTER_BIN)
	@./$(TEST_NSE1_CAPTURE_BIN)
	@./$(TEST_COBBA_RACH_BIN)
	@./$(TEST_COBBA_P1_DONE_BIN)
	@./$(TEST_COBBA_TX_BIN)
	@./$(TEST_COBBA_UA_BIN)
	@./$(TEST_COBBA_TARGET_ARM_BIN)
	@./$(TEST_COBBA_CAPTURE_POISON_BIN)
	@./$(TEST_COBBA_FACCH_DL_TARGET_ERA_BIN)
	@./$(TEST_COBBA_FCCH_FRAMING_BIN)
	@./$(TEST_COBBA_HOLD_SCH_DECODE_BIN)
	@./$(TEST_COBBA_BCCH_CATCHUP_BIN)
	@./$(TEST_COBBA_MO_DISC_BIN)
	@./$(TEST_COBBA_MO_DISC_LATE_BIN)
	@./$(TEST_COBBA_MO_DISC_DEFERRED_BIN)
	@./$(TEST_COBBA_CONTRACT_BIN)
	@./$(TEST_COBBA_RF_OWNER_BIN)
	@./$(TEST_COBBA_SDCCH_DL_BIN)
	@./$(TEST_COBBA_FACCH_DL_SERVE_BIN)
	@./$(TEST_COBBA_TCHFILL_SERVE_BIN)
	@./$(TEST_COBBA_TCH_SYNC_INHERIT_BIN)
	@./$(TEST_COBBA_TCH_RETUNE_READ_BIN)
	@./$(TEST_COBBA_TCH_SACCH_SERVE_BIN)
	@./$(TEST_BTS_OWNERSHIP_BIN)
	@./$(TEST_C54X_RF_BIN)
	@./$(TEST_BRIDGE_CONTRACTS_BIN)
	@DSP54_P04_EDGE_TEST=1 ./$(TEST_BRIDGE_CONTRACTS_BIN)
	@DSP54_COSIM=1 ./$(TEST_BRIDGE_CONTRACTS_BIN) --message-ports
	@./$(TEST_ROM4_ALLRSSI_BIN)
	@./$(TEST_PCM_LOOPBACK_BIN)
	@./$(TEST_PCM_INPUT_BIN)
	@./$(TEST_RF_INTERFERENCE_BIN)
	@./$(TEST_5510_DIGIT_BRIDGE_BIN)
	@./$(TEST_5510_SOFTKEY_WEDGE_BIN)
	@./$(TEST_5510_COMMS_LIVENESS_BIN)
	@./$(TEST_2100_KEYPAD_MATRIX_BIN)
	@./$(TEST_KEYPAD_BOOT_HOLD_BIN)
	@./$(TEST_3610_MEMMAP_BIN)
	@./build/test_sim_migration
	@./$(DBGCON_BIN)

$(TEST_BOOT_TRACE_IO_BIN): tests/test_boot_trace_io.c tools/boot_trace_io.c tools/boot_trace_io.h $(NAT_FRONTEND_HEADERS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_boot_trace_io.c tools/boot_trace_io.c -o $@

# Exercise the shared runner configuration with both release policies.
$(TEST_BOOT_TRACE_RELEASE_CONFIG_BIN): private TEST_CFLAGS := $(TEST_BASE_CFLAGS) -DDCT3_RELEASE
$(TEST_BOOT_TRACE_CONFIG_BIN) $(TEST_BOOT_TRACE_RELEASE_CONFIG_BIN): Makefile tests/test_boot_trace_config.c tools/boot_trace_config.c tools/boot_trace_config.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_boot_trace_config.c tools/boot_trace_config.c -o $@

$(TEST_LINK_BOOTSTRAP_BIN): tests/test_gsm_link_bootstrap.c tests/link_test_tmpdir.h tools/gsm_link_bootstrap.c tools/gsm_link_bootstrap.h tools/boot_trace_config.h src/gsm/bts/gsm_link_sms_port.c src/gsm/bts/gsm_link_endpoint.c $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(LINK_NET_INC) tests/test_gsm_link_bootstrap.c tools/gsm_link_bootstrap.c src/gsm/bts/gsm_link_sms_port.c src/gsm/bts/gsm_link_endpoint.c -o $@

$(TEST_OBSERVATION_BIN): tests/test_observation_request.c src/harness/observation.c src/harness/observation.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_observation_request.c src/harness/observation.c -o $@

$(TEST_DSP_TRANSPORT_BIN): tests/test_dsp_transport.c src/machine/dsp_transport.c src/machine/dsp_transport.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -pthread tests/test_dsp_transport.c src/machine/dsp_transport.c -o $@

$(TEST_DSP_DOMAIN_WORKER_BIN): tests/test_dsp_domain_worker.c tests/test_dsp_sync_stats.h \
    tools/dsp_sync_stats.c tools/dsp_sync_stats.h src/machine/dsp_domain_worker.c \
    src/machine/dsp_event_worker.c src/machine/dsp_transport.c src/machine/dsp_sync_observer.c \
    src/machine/dsp_domain_worker.h src/machine/dsp_transport.h src/machine/dsp_sync_observer.h \
    src/dsp/hle/upload_verify.c src/dsp/hle/upload_verify.h src/dsp/host/dsp_hpi.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -Itools -pthread $(filter %.c,$^) -o $@

$(TEST_PCM_LOOPBACK_BIN): tests/test_pcm_loopback.c src/host/pcm_loopback.c src/host/pcm_loopback.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_pcm_loopback.c src/host/pcm_loopback.c -o $@

$(TEST_PCM_INPUT_BIN): tests/test_pcm_input.c src/host/pcm_input.c src/host/pcm_input.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_pcm_input.c src/host/pcm_input.c -lm -o $@

$(PCM_RESAMPLE_BIN): tools/pcm_resample.c src/host/pcm_input.c src/host/pcm_input.h
	@mkdir -p build
	tools/atomic_link.sh "$@" -- $(CC) -std=c11 -O2 -Wall -Wextra -Isrc tools/pcm_resample.c src/host/pcm_input.c -lm

.PHONY: pcm-resample take-to-fr-test
pcm-resample: $(PCM_RESAMPLE_BIN)
take-to-fr-test: $(PCM_RESAMPLE_BIN)
	python3 tests/test_take_to_fr.py
test: take-to-fr-test

$(TEST_RF_INTERFERENCE_BIN): tests/test_rf_interference.c src/host/rf_interference.c src/host/rf_interference.h src/host/rf_sideband_queue.c src/host/rf_sideband_queue.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_rf_interference.c src/host/rf_interference.c src/host/rf_sideband_queue.c -o $@

build/dct3_test_buzzer: tests/test_buzzer.c src/host/buzzer.c src/host/buzzer.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_buzzer.c src/host/buzzer.c -lm -o $@
.PHONY: buzzer-test
buzzer-test: build/dct3_test_buzzer
	@./build/dct3_test_buzzer
test: buzzer-test

build/dct3_test_gui_buzzer_playback: tests/test_gui_buzzer_playback.c tools/gui_buzzer_playback.c tools/gui_buzzer_playback.h src/host/buzzer.c src/host/buzzer.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_gui_buzzer_playback.c tools/gui_buzzer_playback.c src/host/buzzer.c -o $@
.PHONY: gui-buzzer-playback-test
gui-buzzer-playback-test: build/dct3_test_gui_buzzer_playback
	@./build/dct3_test_gui_buzzer_playback
test: gui-buzzer-playback-test

# Host playback tests need neither a live device nor a running emulator.
build/dct3_test_gui_audio_playback: tests/test_gui_audio_playback.c tools/gui_audio_playback.c tools/gui_audio_playback.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_gui_audio_playback.c tools/gui_audio_playback.c -lm -o $@

build/dct3_test_gui_audio_playback_timing: tests/test_gui_audio_playback_timing.c tools/gui_audio_playback.c tools/gui_audio_playback.h tests/fixtures/gsm-fr-audio/fish_dec.wav
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_gui_audio_playback_timing.c tools/gui_audio_playback.c -lm -o $@

build/dct3_test_gui_mic: tests/test_gui_mic.c tests/fixtures/gui_mic_sdl/SDL.h tools/gui_mic.c tools/gui_mic.h tools/gui.h tools/gui_audio_meter.h src/host/pcm_input.c src/host/pcm_input.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDCT3_SDL -Itests/fixtures/gui_mic_sdl tests/test_gui_mic.c tools/gui_mic.c src/host/pcm_input.c -lm -o $@

build/dct3_test_gui_pacing: tests/test_gui_pacing.c tools/gui_pacing.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -UNDEBUG -Itools $< -o $@

.PHONY: gui-audio-playback-test gui-mic-test gui-pacing-test
gui-pacing-test: build/dct3_test_gui_pacing
	@./build/dct3_test_gui_pacing

gui-audio-playback-test: build/dct3_test_gui_audio_playback build/dct3_test_gui_audio_playback_timing
	@./build/dct3_test_gui_audio_playback
	@./build/dct3_test_gui_audio_playback_timing

gui-mic-test: build/dct3_test_gui_mic
	@./build/dct3_test_gui_mic

build/dct3_test_gui_host_inputs: tests/test_gui_host_inputs.c tools/gui_host_inputs.c tools/gui_host_inputs.h tools/gui_host_wifi.h src/models/battery_pack.c src/models/battery_pack.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -UNDEBUG $(filter %.c,$^) -o $@

.PHONY: gui-host-inputs-test
gui-host-inputs-test: build/dct3_test_gui_host_inputs
	@./build/dct3_test_gui_host_inputs

test: gui-pacing-test gui-audio-playback-test gui-mic-test gui-host-inputs-test

$(TEST_5510_DIGIT_BRIDGE_BIN): tests/test_5510_digit_bridge.c src/hw/extui/extui.c src/hw/extui/extui.h src/models/5510/keymap.c src/models/5510/keymap.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_5510_digit_bridge.c src/hw/extui/extui.c src/models/5510/keymap.c -o $@

$(TEST_5510_SOFTKEY_WEDGE_BIN): tests/test_5510_softkey_wedge.c src/hw/extui/extui.c src/hw/extui/extui.h src/models/5510/keymap.c src/models/5510/keymap.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_5510_softkey_wedge.c src/hw/extui/extui.c src/models/5510/keymap.c -o $@

$(TEST_5510_COMMS_LIVENESS_BIN): tests/test_5510_comms_liveness.c src/hw/extui/extui.c src/hw/extui/extui.h src/models/5510/keymap.c src/models/5510/keymap.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_5510_comms_liveness.c src/hw/extui/extui.c src/models/5510/keymap.c -o $@

$(TEST_2100_KEYPAD_MATRIX_BIN): tests/test_2100_keypad_matrix.c src/models/2100/profile.c src/models/mad2_sigs.c
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_2100_keypad_matrix.c src/models/2100/profile.c src/models/mad2_sigs.c -o $@

$(TEST_KEYPAD_BOOT_HOLD_BIN): tests/test_keypad_boot_hold.c src/hw/keypad/keypad.c src/hw/keypad/keypad.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_keypad_boot_hold.c src/hw/keypad/keypad.c -o $@

$(TEST_3610_MEMMAP_BIN): tests/test_3610_memmap.c src/models/3610/profile.c src/models/mad2_sigs.c
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_3610_memmap.c src/models/3610/profile.c src/models/mad2_sigs.c -o $@

$(TEST_GSM_DL_BIN): $(GSM_DL_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_DL_TEST)) -o $@

$(TEST_GSM_GMSK_BIN): $(GSM_GMSK_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_GMSK_TEST)) -o $@

$(TEST_GSM_FCCH_DETECTOR_BIN): $(GSM_FCCH_DETECTOR_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_FCCH_DETECTOR_TEST)) -o $@

$(TEST_COBBA_RF_FCCH_BIN): $(COBBA_RF_FCCH_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(COBBA_RF_FCCH_TEST)) -o $@

$(TEST_COBBA_RF_SCH_BIN): $(COBBA_RF_SCH_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -ffunction-sections -fdata-sections \
		$(filter %.c,$(COBBA_RF_SCH_TEST)) -Wl,--gc-sections -o $@

$(TEST_COBBA_LAURENT_ROUNDTRIP_BIN): $(COBBA_LAURENT_ROUNDTRIP_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -ffunction-sections -fdata-sections \
		$(filter %.c,$(COBBA_LAURENT_ROUNDTRIP_TEST)) -Wl,--gc-sections -o $@

$(TEST_DSP54_FCCH_SIGNAL_OBSERVER_BIN): $(GSM_FCCH_SIGNAL_OBSERVER_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(C54X_INC) $(filter %.c,$(GSM_FCCH_SIGNAL_OBSERVER_TEST)) -o $@

$(TEST_COBBA_RF_PHASE_CONTRACT_BIN): $(COBBA_RF_PHASE_CONTRACT_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(COBBA_RF_PHASE_CONTRACT_TEST)) -o $@

$(TEST_GSM_RACH_BIN): $(GSM_RACH_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_RACH_TEST)) -o $@

$(TEST_GSM_AGCH_BIN): $(GSM_AGCH_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_AGCH_TEST)) -o $@

$(TEST_GSM_UL_BIN): $(GSM_UL_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_UL_TEST)) -o $@

$(TEST_GSM_UA_BIN): $(GSM_UA_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_UA_TEST)) -o $@

$(TEST_GSM_CLOCKS_BIN): $(GSM_CLOCKS_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_CLOCKS_TEST)) -o $@

$(TEST_GSM_BTS_BIN): $(GSM_BTS_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_BTS_TEST)) -o $@

$(TEST_GSM_BTS_SI_BIN): $(GSM_BTS_SI_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_BTS_SI_TEST)) -o $@

$(TEST_GSM_BTS_AIR_BIN): $(GSM_BTS_AIR_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_BTS_AIR_TEST)) -o $@
$(TEST_GSM_BTS_CLOCK_BIN): $(GSM_BTS_CLOCK_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_BTS_CLOCK_TEST)) -o $@
$(TEST_GSM_BTS_HLE_BIN): $(GSM_BTS_HLE_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_BTS_HLE_TEST)) -o $@

$(TEST_GSM_CALL_BIN): $(GSM_CALL_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_CALL_TEST)) -o $@

$(TEST_GSM_MT_CALL_BIN): $(GSM_MT_CALL_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_MT_CALL_TEST)) -o $@

$(TEST_GSM_CALL_ADAPTER_BIN): $(GSM_CALL_ADAPTER_TEST) tests/test_gsm_call_early_reject.h tests/test_gsm_call_release_timer.h tests/test_gsm_call_cc_timer.h tests/test_gsm_call_seeds.h tests/test_gsm_call_epoch.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_CALL_ADAPTER_TEST)) -o $@

$(TEST_GSM_CALL_P1_RETRY_BIN): $(GSM_CALL_P1_RETRY_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_CALL_P1_RETRY_TEST)) -o $@

$(TEST_GSM_SS_BIN): $(GSM_SS_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_SS_TEST)) -o $@

$(TEST_GSM_MO_CALL_BIN): $(GSM_MO_CALL_TEST) src/gsm/l3/gsm_mo_call_lapdm.h tests/test_gsm_mo_call_held_clear.h tests/test_gsm_mo_call_assignment_repost.h tests/test_gsm_mo_call_csd.h tests/test_gsm_mo_call_emergency.h tests/test_gsm_mo_call_ss.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_MO_CALL_TEST)) -o $@

$(TEST_GSM_MO_CALL_ADAPTER_BIN): $(GSM_MO_CALL_ADAPTER_TEST) src/gsm/l3/gsm_mo_call_lapdm.h tests/test_gsm_mo_call_retry_clock.h tests/test_gsm_mo_call_answer_order.h tests/test_gsm_mo_call_connect_repost.h tests/test_gsm_mo_call_observer_invariance.h tests/test_gsm_mo_call_release_timer.h tests/test_gsm_mo_call_cc_timer.h tests/test_gsm_call_epoch.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_MO_CALL_ADAPTER_TEST)) -o $@

$(TEST_GSM_LINK_WIRE_BIN): $(GSM_LINK_WIRE_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -Ithird_party/jsmn $(filter %.c,$(GSM_LINK_WIRE_TEST)) -o $@


$(TEST_GSM_LINK_AGENT_BIN): $(GSM_LINK_AGENT_TEST) $(LINK_NET_DEPS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -Ithird_party/jsmn $(LINK_CRYPTO_INC) $(filter %.c,$(GSM_LINK_AGENT_TEST)) -o $@ $(LINK_CRYPTO_LIBS)




GSM_LINK_PEER_BIN := build/dct3_link_peer
GSM_LINK_PEER_SRCS := tools/gsm_link_peer.c src/gsm/bts/gsm_link_endpoint.c src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h src/gsm/bts/gsm_bts.h src/net/gsm_link_worker.c src/net/gsm_link_worker.h src/net/gsm_link_owner.c src/net/gsm_link_owner.h src/net/gsm_link_quic.c src/net/gsm_link_quic.h src/net/gsm_link_agent.c src/net/gsm_link_agent_stream.c src/net/gsm_link_agent_sms.c src/net/gsm_link_agent.h src/net/gsm_link_agent_internal.h src/net/gsm_link_agent_sms.h src/net/gsm_link_crypto.c src/net/gsm_link_crypto.h src/net/gsm_link_wire.c src/net/gsm_link_wire_sms.c src/net/gsm_link_wire.h src/net/gsm_link_wire_internal.h third_party/jsmn/jsmn.h third_party/klib/khash.h third_party/quicly/lib/bplus_ranges.c third_party/quicly/lib/cc-cubic.c third_party/quicly/lib/cc-pico.c third_party/quicly/lib/defaults.c third_party/quicly/lib/frame.c third_party/quicly/lib/local_cid.c third_party/quicly/lib/loss.c third_party/quicly/lib/quicly.c third_party/quicly/lib/ranges.c third_party/quicly/lib/rate.c third_party/quicly/lib/recvstate.c third_party/quicly/lib/remote_cid.c third_party/quicly/lib/sendstate.c third_party/quicly/lib/sentmap.c third_party/quicly/lib/streambuf.c third_party/picotls/lib/asn1.c third_party/picotls/lib/hpke.c third_party/picotls/lib/openssl.c third_party/picotls/lib/pembase64.c third_party/picotls/lib/picotls.c
GSM_LINK_PEER_SRCS := $(filter-out $(LINK_SMS_CLIENT_COMMON),$(GSM_LINK_PEER_SRCS)) $(LINK_SMS_CLIENT_COMMON)
$(GSM_LINK_PEER_BIN): $(GSM_LINK_PEER_SRCS) $(LINK_NET_DEPS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -pthread -Ithird_party/jsmn -Ithird_party/quicly/include -Ithird_party/picotls/include -Ithird_party/klib $(LINK_CRYPTO_INC) $(filter %.c,$(GSM_LINK_PEER_SRCS)) -o $@ $(LINK_NET_LIBS)

# Deployment builders consume the expanded list, including appended sources.
# This target only prints code inputs; it builds or reads no firmware.



$(TEST_GSM_LINK_QUIC_BIN): $(GSM_LINK_QUIC_TEST) $(LINK_NET_DEPS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -Ithird_party/jsmn -Ithird_party/quicly/include -Ithird_party/picotls/include -Ithird_party/klib $(LINK_CRYPTO_INC) $(filter %.c,$(GSM_LINK_QUIC_TEST)) -o $@ $(LINK_NET_LIBS)

$(TEST_GSM_LINK_WORKER_BIN): $(GSM_LINK_WORKER_TEST) tests/link_test_tmpdir.h $(LINK_NET_DEPS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -pthread -Ithird_party/jsmn -Ithird_party/quicly/include -Ithird_party/picotls/include -Ithird_party/klib $(LINK_CRYPTO_INC) $(filter %.c,$(GSM_LINK_WORKER_TEST)) -o $@ $(LINK_NET_LIBS)


$(TEST_GSM_SMS_BIN): $(GSM_SMS_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_SMS_TEST)) -o $@

# Every SMS codec consumer shares the private user-data packing declarations.
$(TEST_GSM_SMS_BIN) $(TEST_GSM_MT_SMS_BIN) $(TEST_GSM_MO_SMS_BIN): src/gsm/l3/gsm_sms_internal.h

build/dct3_test_gsm_sms_status_report: tests/test_gsm_sms_status_report.c src/gsm/l3/gsm_sms_status_report.c src/gsm/l3/gsm_sms.c src/gsm/l3/gsm_sms.h src/gsm/l3/gsm_sms_internal.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$^) -o $@
.PHONY: gsm-sms-status-report-test
gsm-sms-status-report-test: build/dct3_test_gsm_sms_status_report
	@./build/dct3_test_gsm_sms_status_report
test: gsm-sms-status-report-test

$(TEST_NATIVE_D2M_BIN): tests/test_native_d2m.c src/harness/d2m_observe.c src/harness/d2m_observe.h src/hw/mad2/mad2.h src/mad2/cobba.h src/dsp/mdi/mdi.h src/hw/cobba/cobba_rf_owner.c
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_native_d2m.c src/harness/d2m_observe.c -o $@ src/hw/cobba/cobba_rf_owner.c

# These standalone fixtures compile the L1 decoders directly.
$(TEST_NATIVE_D2M_ADAPTER_BIN) $(TEST_COBBA_SDCCH_DL_BIN) \
    $(TEST_COBBA_FACCH_DL_SERVE_BIN) $(TEST_COBBA_TCHFILL_SERVE_BIN) \
    $(TEST_COBBA_TCH_SYNC_INHERIT_BIN) $(TEST_COBBA_TCH_SACCH_SERVE_BIN) \
    $(TEST_COBBA_TCH_RETUNE_READ_BIN) $(TEST_BTS_OWNERSHIP_BIN): src/gsm/l1/gsm_softbit.h

$(TEST_NATIVE_D2M_ADAPTER_BIN): tests/test_native_d2m_adapter.c src/harness/scenarios/gsm_call_adapter.c src/harness/scenarios/gsm_call_lifecycle.c src/harness/scenarios/gsm_call_target_adapter.c src/harness/scenarios/gsm_call_adapter.h src/harness/scenarios/gsm_call_caller_id.c src/harness/scenarios/gsm_call_caller_id.h src/harness/d2m_observe.h src/gsm/l3/gsm_call.c src/gsm/l3/gsm_mt_call.c src/gsm/l3/gsm_mt_call_timeout.c src/gsm/l3/gsm_mt_call_link.c src/gsm/l3/gsm_mt_call.h src/gsm/l2/gsm_ua.c src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_dl.h src/hw/cobba/cobba_rf_owner.c src/harness/scenarios/gsm_p1_assignment.h src/gsm/radio/clocks.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_native_d2m_adapter.c src/harness/scenarios/gsm_call_adapter.c src/harness/scenarios/gsm_call_lifecycle.c src/harness/scenarios/gsm_call_target_adapter.c src/harness/scenarios/gsm_call_caller_id.c src/gsm/l3/gsm_call.c src/gsm/l3/gsm_mt_call.c src/gsm/l3/gsm_mt_call_timeout.c src/gsm/l3/gsm_mt_call_link.c src/gsm/l2/gsm_ua.c src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_dl.c -o $@ src/hw/cobba/cobba_rf_owner.c

$(TEST_NSE1_CAPTURE_BIN): tests/test_nse1_capture.c src/harness/nse1_capture.c src/harness/nse1_capture.h src/harness/d2m_observe.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_nse1_capture.c src/harness/nse1_capture.c -o $@

$(TEST_COBBA_RACH_BIN): $(COBBA_RACH_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(COBBA_RACH_TEST)) -o $@

$(TEST_COBBA_P1_DONE_BIN): $(COBBA_P1_DONE_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(COBBA_P1_DONE_TEST)) -o $@

$(TEST_COBBA_TX_BIN): $(COBBA_TX_TEST) tests/test_cobba_tx_clock_only.h \
                      tests/test_cobba_tx_bridge_facch_deadlines.h \
                      tests/test_cobba_tx_bridge_sdcch_lane.h tests/test_cobba_tx_bridge_tch_diagonal.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(COBBA_TX_TEST)) -o $@

COBBA_UA_CAPTURE_TEST_SRC := tests/test_cobba_ua_capture.c
$(TEST_COBBA_UA_BIN): $(COBBA_UA_TEST) $(COBBA_UA_CAPTURE_TEST_SRC)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(COBBA_UA_TEST)) $(COBBA_UA_CAPTURE_TEST_SRC) -o $@

$(TEST_COBBA_TARGET_ARM_BIN): $(COBBA_TARGET_ARM_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(COBBA_TARGET_ARM_TEST)) -o $@

$(TEST_COBBA_CAPTURE_POISON_BIN): $(COBBA_CAPTURE_POISON_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(COBBA_CAPTURE_POISON_TEST)) -o $@

$(TEST_COBBA_FACCH_DL_TARGET_ERA_BIN): $(COBBA_FACCH_DL_TARGET_ERA_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(COBBA_FACCH_DL_TARGET_ERA_TEST)) -o $@

$(TEST_COBBA_FCCH_FRAMING_BIN): $(COBBA_FCCH_FRAMING_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(COBBA_FCCH_FRAMING_TEST)) -o $@

$(TEST_COBBA_HOLD_SCH_DECODE_BIN): $(COBBA_HOLD_SCH_DECODE_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(COBBA_HOLD_SCH_DECODE_TEST)) -o $@

$(TEST_COBBA_BCCH_CATCHUP_BIN): $(COBBA_BCCH_CATCHUP_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(COBBA_BCCH_CATCHUP_TEST)) -o $@

$(TEST_COBBA_MO_DISC_BIN): tests/test_cobba_mo_disc.c $(COBBA_MO_DISC_TEST) $(COBBA_UA_CAPTURE_TEST_SRC)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_cobba_mo_disc.c $(COBBA_UA_CAPTURE_TEST_SRC) $(filter-out tests/test_cobba_ua.c,$(filter %.c,$(COBBA_MO_DISC_TEST))) -o $@

$(TEST_COBBA_MO_DISC_LATE_BIN): tests/test_cobba_mo_disc_late.c $(COBBA_MO_DISC_LATE_TEST) $(COBBA_UA_CAPTURE_TEST_SRC)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_cobba_mo_disc_late.c $(COBBA_UA_CAPTURE_TEST_SRC) $(filter-out tests/test_cobba_ua.c,$(filter %.c,$(COBBA_MO_DISC_LATE_TEST))) -o $@

$(TEST_COBBA_MO_DISC_DEFERRED_BIN): tests/test_cobba_mo_disc_deferred.c $(COBBA_MO_DISC_DEFERRED_TEST) $(COBBA_UA_CAPTURE_TEST_SRC)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_cobba_mo_disc_deferred.c $(COBBA_UA_CAPTURE_TEST_SRC) $(filter-out tests/test_cobba_ua.c,$(filter %.c,$(COBBA_MO_DISC_DEFERRED_TEST))) -o $@

$(TEST_COBBA_RF_OWNER_BIN): tests/test_cobba_rf_owner.c src/hw/cobba/cobba_rf_owner.c \
                           src/mad2/cobba.h src/gsm/radio/radio_owner.h \
                           src/hw/cobba/cobba.h src/gsm/radio/radio.h \
                           src/dsp/host/dsp_services.h src/dsp/host/dsp_radio.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -pthread $(filter %.c,$^) -o $@

$(TEST_COBBA_CONTRACT_BIN): $(COBBA_CONTRACT_TEST) tests/test_cobba_gain_contract.h src/dsp/host/dsp_radio.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(COBBA_CONTRACT_TEST)) $(NATIVE_COBBA_EDGE_LDFLAGS) -o $@

$(TEST_COBBA_SDCCH_DL_BIN): tests/test_cobba_sdcch_dl.c tests/test_cobba_sms_withdraw.h src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/mad2/cobba.h src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts.h src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_dl.h src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_ul.h src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_rach.h src/gsm/l1/gsm_agch.c src/gsm/l1/gsm_agch.h src/gsm/l2/gsm_ua.c src/gsm/l2/gsm_ua.h src/gsm/l1/gsm_pch.c src/gsm/l1/gsm_pch.h src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/bts/gsm_bts_si.h src/harness/rf_trace.c src/dsp/c54x/dsp54_rf_synth.c
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_cobba_sdcch_dl.c src/dsp/c54x/dsp54_rf_synth.c src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_agch.c src/gsm/l2/gsm_ua.c src/gsm/l1/gsm_pch.c src/harness/rf_trace.c -o $@

$(TEST_COBBA_FACCH_DL_SERVE_BIN): tests/test_cobba_facch_dl_serve.c src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/mad2/cobba.h src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts.h src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_dl.h src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_ul.h src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_rach.h src/gsm/l1/gsm_agch.c src/gsm/l1/gsm_agch.h src/gsm/l2/gsm_ua.c src/gsm/l2/gsm_ua.h src/gsm/l1/gsm_pch.c src/gsm/l1/gsm_pch.h src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/bts/gsm_bts_si.h src/harness/rf_trace.c
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_cobba_facch_dl_serve.c src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_agch.c src/gsm/l2/gsm_ua.c src/gsm/l1/gsm_pch.c src/harness/rf_trace.c -o $@

$(TEST_COBBA_TCHFILL_SERVE_BIN): tests/test_cobba_tchfill_serve.c src/gsm/bts/gsm_link_endpoint.c src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/mad2/cobba.h src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts.h src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_dl.h src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_ul.h src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_rach.h src/gsm/l1/gsm_agch.c src/gsm/l1/gsm_agch.h src/gsm/l2/gsm_ua.c src/gsm/l2/gsm_ua.h src/gsm/l1/gsm_pch.c src/gsm/l1/gsm_pch.h src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/bts/gsm_bts_si.h src/harness/rf_trace.c
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_cobba_tchfill_serve.c src/gsm/bts/gsm_link_endpoint.c src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_agch.c src/gsm/l2/gsm_ua.c src/gsm/l1/gsm_pch.c src/harness/rf_trace.c -o $@
$(TEST_COBBA_TCH_SYNC_INHERIT_BIN): tests/test_cobba_tch_sync_inherit.c src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/mad2/cobba.h src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts.h src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_dl.h src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_ul.h src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_rach.h src/gsm/l1/gsm_agch.c src/gsm/l1/gsm_agch.h src/gsm/l2/gsm_ua.c src/gsm/l2/gsm_ua.h src/gsm/l1/gsm_pch.c src/gsm/l1/gsm_pch.h src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/bts/gsm_bts_si.h src/harness/rf_trace.c
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_cobba_tch_sync_inherit.c src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_agch.c src/gsm/l2/gsm_ua.c src/gsm/l1/gsm_pch.c src/harness/rf_trace.c -o $@
$(TEST_COBBA_TCH_SACCH_SERVE_BIN): tests/test_cobba_tch_sacch_serve.c src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/mad2/cobba.h src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts.h src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_dl.h src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_ul.h src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_rach.h src/gsm/l1/gsm_agch.c src/gsm/l1/gsm_agch.h src/gsm/l2/gsm_ua.c src/gsm/l2/gsm_ua.h src/gsm/l1/gsm_pch.c src/gsm/l1/gsm_pch.h src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/bts/gsm_bts_si.h src/harness/rf_trace.c
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_cobba_tch_sacch_serve.c src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_agch.c src/gsm/l2/gsm_ua.c src/gsm/l1/gsm_pch.c src/harness/rf_trace.c -o $@
$(TEST_COBBA_TCH_RETUNE_READ_BIN): tests/test_cobba_tch_retune_read.c src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/mad2/cobba.h src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts.h src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_dl.h src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_ul.h src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_rach.h src/gsm/l1/gsm_agch.c src/gsm/l1/gsm_agch.h src/gsm/l2/gsm_ua.c src/gsm/l2/gsm_ua.h src/gsm/l1/gsm_pch.c src/gsm/l1/gsm_pch.h src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/bts/gsm_bts_si.h src/harness/rf_trace.c
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_cobba_tch_retune_read.c src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_agch.c src/gsm/l2/gsm_ua.c src/gsm/l1/gsm_pch.c src/harness/rf_trace.c -o $@

$(TEST_BTS_OWNERSHIP_BIN): tests/test_bts_config_ownership.c src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/mad2/cobba.h src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts.h src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/bts/gsm_bts_si.h src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_dl.h src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_ul.h src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_rach.h src/gsm/l1/gsm_agch.c src/gsm/l1/gsm_agch.h src/gsm/l2/gsm_ua.c src/gsm/l2/gsm_ua.h src/gsm/l1/gsm_pch.c src/gsm/l1/gsm_pch.h src/harness/rf_trace.c
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_bts_config_ownership.c src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_agch.c src/gsm/l2/gsm_ua.c src/gsm/l1/gsm_pch.c src/harness/rf_trace.c -o $@

.PHONY: cobba-sdcch-dl-test
cobba-sdcch-dl-test: $(TEST_COBBA_SDCCH_DL_BIN)
	@./$(TEST_COBBA_SDCCH_DL_BIN)

# These COBBA tests link the radio directly, outside the handset.
COBBA_RADIO_TESTS := \
    $(TEST_COBBA_SDCCH_DL_BIN) $(TEST_BTS_OWNERSHIP_BIN) \
    $(TEST_COBBA_FACCH_DL_SERVE_BIN) $(TEST_COBBA_TCHFILL_SERVE_BIN) \
    $(TEST_COBBA_TCH_SYNC_INHERIT_BIN) $(TEST_COBBA_TCH_RETUNE_READ_BIN) \
    $(TEST_COBBA_TCH_SACCH_SERVE_BIN)
GSM_RADIO_TX_IQ_SRCS := $(filter %.c,$(GSM_RADIO_TX_IQ_SUPPORT))
$(COBBA_RADIO_TESTS): TEST_CFLAGS += $(GSM_RADIO_TX_MONITOR_SRCS) $(GSM_RADIO_TCH_AUDIO_SRCS) \
    $(GSM_RADIO_ASSIGNED_IDLE_SUPPORT) $(GSM_RADIO_TX_IQ_SRCS) \
    $(filter %.c,$(COBBA_RF_FCCH_SUPPORT))
$(COBBA_RADIO_TESTS): $(GSM_RADIO_TX_MONITOR_SUPPORT) $(GSM_RADIO_TCH_AUDIO_SUPPORT) \
    $(GSM_RADIO_ASSIGNED_IDLE_SUPPORT) \
    $(GSM_RADIO_TX_IQ_SUPPORT) $(COBBA_RF_FCCH_SUPPORT) \
    src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h

# Handset tests use the same MAD2 device, radio and single C54 engine
# as the native build. Keep test sources out of the compiler flags.
$(TEST_CTSI_SLOTTIMER_BIN) $(TEST_MAD2_BIN) $(TEST_BRIDGE_CONTRACTS_BIN): tests/dsp54_test_device.h

DSP_HANDSET_TEST_SRCS := $(NAT_MAD2) $(NAT_MAD2_DSP) $(GSM_L1) $(GSM_L2) \
    $(GSM_L3) $(GSM_BTS) $(NAT_MODELS) $(NAT_SERVICES) $(NAT_MACHINE) \
    tools/sim_bridge.c src/harness/rf_trace.c src/harness/diagnostics/diag.c \
    $(DSP_TRACE_FORMATTER_SRCS) src/harness/diagnostics/tx_event_monitor.c \
    $(C54X_SRCS)

DSP_BRIDGE_TEST_SRCS := tests/test_dsp54_bridge_contracts.c \
    tests/test_dsp54_rf_edge_faults.c tests/test_dsp54_bridge_typed_fixtures.c \
    tests/test_cobba_serial_contracts.c tests/test_dsp54_snapshot_observer.c \
    $(DSP54_BRIDGE_CONTRACT_TEST_SRCS)
# The bridge suite also exercises the optional host trace sinks.
$(TEST_BRIDGE_CONTRACTS_BIN): C54X_INC := -I$(DSP_C54X_DIR) -DC54X_DIAGNOSTIC_BUILD=1
$(TEST_BRIDGE_CONTRACTS_BIN): $(DSP_BRIDGE_TEST_SRCS) $(DSP_HANDSET_TEST_SRCS) $(APP_HDRS) \
    tests/dsp54_bridge_test_common.h $(wildcard tests/test_dsp54_bridge_*.h) tests/test_dsp_sync_observer.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) -Itools \
	    $(DSP_BRIDGE_TEST_SRCS) $(DSP_HANDSET_TEST_SRCS) $(NAT_MAD2_LIBS) -o $@

# Share one handset link across the HLE radio fixtures. The ROM4
# fixture includes its engine directly to exercise the static peer.
HLE_RADIO_TEST_SRCS := tests/test_rom4_allrssi.c tests/test_rom6_bcch.c tests/test_hle_incoming.c
$(TEST_ROM4_ALLRSSI_BIN): $(HLE_RADIO_TEST_SRCS) $(DSP_HANDSET_TEST_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) -Itools \
	    $(HLE_RADIO_TEST_SRCS) $(filter-out src/dsp/hle/rom4.c,$(DSP_HANDSET_TEST_SRCS)) $(NAT_MAD2_LIBS) -o $@

DSP_RF_TEST_SRCS := tests/test_c54x_rf_transport.c tests/test_c54x_fcch_lifecycle.c
$(TEST_C54X_RF_BIN): $(DSP_RF_TEST_SRCS) tests/test_c54x_rf_transport_cipher.h \
    $(DSP_HANDSET_TEST_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) \
	    $(DSP_RF_TEST_SRCS) $(DSP_HANDSET_TEST_SRCS) $(NAT_MAD2_LIBS) -o $@

# Shared MDI ring/frame helpers (src/dsp/mdi/mdi.h) — pure, header-only, no Mad2 dep.
$(TEST_MDI_BIN): tests/test_mdi.c src/dsp/mdi/mdi.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_mdi.c -o $@

# Shared MDI producer queues: acceptance is observable so protocol side effects
# cannot be installed for records which overflow both transport queues.
$(TEST_MDI_QUEUE_BIN): tests/test_mdi_queue.c src/dsp/mdi/mdi_queue.c src/dsp/mdi/mdi_queue.h src/dsp/mdi/mdi.h src/hw/mad2/mad2.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_mdi_queue.c src/dsp/mdi/mdi_queue.c -o $@

# dbgcon client-lib selftest: the freestanding tools/dbgcon/dbgcon.h driven against the
# REAL emulator port (mad2 device model, no ARM core), proving the emu-vs-real gate.
DBGCON_SRCS := tools/dbgcon/dbgcon_selftest.c tools/dbgcon/dbgcon_stripcheck.c $(NAT_MAD2) $(NAT_MAD2_DSP) $(GSM_L1) $(GSM_L2) $(GSM_L3) $(GSM_BTS) $(NAT_MODELS) $(NAT_SERVICES) $(NAT_MACHINE) tools/sim_bridge.c src/harness/rf_trace.c src/harness/diagnostics/diag.c $(DSP_TRACE_FORMATTER_SRCS) src/harness/diagnostics/tx_event_monitor.c $(C54X_SRCS)
$(DBGCON_BIN): $(DBGCON_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(C54X_INC) -Itools $(DBGCON_SRCS) $(NAT_MAD2_LIBS) -o $@
dbgcon-selftest: $(DBGCON_BIN)
	@./$(DBGCON_BIN)

# Regression gate: stock registration and audio checks, paired native service
# replays, and unit suites. Pinned inputs live in tools/check_guardrails.sh and
# tools/guards/check_native_four_leg.py.
# Architecture guard (docs/architecture/architecture-guard-and-debt-plan.md,
# Unit 4): firmware-independent, no build tree. `archcheck` runs only the
# checker (manifest schema validation is inside it); `archcheck-test` runs the
# checker's negative-fixture self-tests (also firmware-free, seconds).
# Every build recipe waits for this check through the order-only prerequisites
# below. Guard scripts and recursive builds also check their own entry points.
archcheck:
	@python3 tools/check_architecture.py --public-tree
# Public-tree mode: same manifests, same structural rules, debt-count engine
# skipped (baselines are monorepo measurements over files the publish
# transform may not ship). Used by public CI and publish.sh §5b.
archcheck-public:
	@python3 tools/check_architecture.py --public-tree
archcheck-test:
	@python3 tests/architecture/run.py

guard: build/dct3_boot_trace gui $(TEST_BIN) $(TEST_WR_BIN) $(TEST_MAD2_BIN)
	@GATES="sizecheck test 3310cosim 5110cosim keyedreg 5130cosim 6130cosim 6110cosim 6150boot hotpath native84rom callaudio nativefourleg hlequiet rfbts replay snapshot gsmpurity mad2manifest" tools/check_guardrails.sh

# Optional 3310-only scope for threaded DSP/BTS investigations.
# The common suite's monitor A/B must use the same 3310 scope. Export to
# the recursive `make test` launched by check_guardrails.sh as well.
guard-3310: export COSIM_MONITOR_PROFILE := 3310
guard-3310: build/dct3_boot_trace $(TEST_BIN) $(TEST_WR_BIN) $(TEST_MAD2_BIN)
	@GATES="sizecheck test 3310cosim" tools/check_guardrails.sh

# Run once for the revision going to main or publication. This includes
# the default guard checks and make test. Local commits use focused checks.
guard-full: build/dct3_boot_trace gui $(TEST_BIN) $(TEST_WR_BIN) $(TEST_MAD2_BIN)
	@GATES="sizecheck test 3310cosim 5110cosim keyedreg 6110cosim 5130cosim 6130cosim 6150cosim 7110cosim 8810cosim 6150boot hotpath native84rom callaudio nativefourleg hlequiet rfbts replay snapshot gsmpurity mad2manifest sigresolve" tools/check_guardrails.sh

# Backend-family profiles: one selector per DSP path. The firmware-free gates
# (archcheck, fwpurity, bridge-hygiene, private-observations, tx-provenance)
# run unconditionally inside the script regardless of profile.
guard-rom4: build/dct3_boot_trace	# cosim ROM4 hold pins + handshake
	@GATES="5110cosim keyedreg 6110cosim 5130cosim 6130cosim 6150cosim 7110cosim 8810cosim 6150boot" tools/check_guardrails.sh
ROM5_RUNTIME := firmware/dsp/rom5/program.be16 firmware/dsp/rom5/drom.txt
guard-rom5: build/dct3_boot_trace $(ROM5_RUNTIME)	# native ROM5 upload and registration
	@GATES="8210upload 8210rom5 8290rom5 8850rom5 8890rom5 3390rom5" tools/check_guardrails.sh
guard-3210-rom6: build/dct3_boot_trace
	@GATES="3210rom6" tools/check_guardrails.sh
guard-rom6: build/dct3_boot_trace	# cosim ROM6 hold pins
	@GATES="3310cosim 3210rom6 3310reg 3330reg 3350reg 3390reg 3395reg 3410reg 5510reg 5210reg 2100reg 8210reg 8250reg 8290reg 8850reg 8855reg 8890reg 6210reg 6250reg" tools/check_guardrails.sh
.PHONY: guard guard-3310 guard-full guard-rom4 guard-rom5 guard-3210-rom6 guard-rom6 archcheck archcheck-public archcheck-test

# Web boot regression test: build the wasm, then boot it headlessly (cycle-paced, like
# the browser) under node and assert the 3310 reaches a LIVE boot — catches a blank/stuck
# boot from a stale wasm. Needs emcc (build) + node. See tools/web_boot_test.mjs.
webtest: $(OUT_JS)
	@node tools/web_boot_test.mjs "$(abspath $(OUT_DIR))"

# Source-size ratchet (refactor Phase 3): new files respect per-class
# warn/fail thresholds; existing monoliths may not grow past the baselines
# in mk/sizecheck.json. Regenerate proposals with
# `python3 tools/check_source_size.py --regen` (review before adopting).
sizecheck:
	@python3 tools/check_source_size.py

# Only rebuilding the project reset page requires GNU Arm binutils.
.PHONY: mad-reset mad-reset-check mad-bootrom-test
mad-reset:
	@python3 src/core/build_mad_reset.py
mad-reset-check:
	@python3 src/core/build_mad_reset.py --check
mad-bootrom-test: $(TEST_BIN)
	@./$(TEST_BIN) --boot

TEST_GUEST_STEP_SRCS := tests/test_guest_step.c $(filter-out tests/test_core.c,$(TEST_SRCS))
$(TEST_GUEST_STEP_BIN): $(TEST_GUEST_STEP_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(TEST_GUEST_STEP_SRCS) -o $@

$(TEST_BIN): $(TEST_SRCS) $(ARM_FETCH_HDRS) src/core/dct3_core.h src/core/dct3_bus.h src/core/dct3_clock.h src/core/mad_arm_boot.h src/harness/arm_boot_image.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(TEST_SRCS) -o $@

# Phase 9 Wave-0 instrument-regression checks (WR-01/WR-02/WR-04). The test TU
# #include's src/harness/{heap_shadow,telemetry}.c directly (to read the instrument
# file-statics). The harness classifier only reads device state.
TEST_WR_SRCS := tests/test_harness_wr.c src/harness/fault.c
$(TEST_WR_BIN): $(TEST_WR_SRCS) $(HARNESS_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(TEST_WR_SRCS) -o $@

# MAD2 device-model unit tests. Links the per-subsystem mad2 TUs (the mad2.c split
# made these directly drivable) + the model profiles + the SIM-bridge stub, but NOT
# the mGBA core: the tests poke device registers directly, no firmware execution.
# Component lists from mk/components/native.mk (defined at the top of this file).
TEST_MAD2_SRCS := tests/test_mad2.c src/harness/observation.c src/harness/bus_observe.c $(NAT_MAD2) $(NAT_MAD2_DSP) $(GSM_L1) $(GSM_L2) $(GSM_L3) $(GSM_BTS) $(NAT_MODELS) $(NAT_SERVICES) $(NAT_MACHINE) tools/sim_bridge.c src/harness/rf_trace.c src/harness/diagnostics/diag.c $(DSP_TRACE_FORMATTER_SRCS) src/harness/diagnostics/tx_event_monitor.c $(C54X_SRCS)
TEST_MACHINE_WARM_RESET_SRCS := tests/test_machine_warm_reset.c $(NAT_CORE) $(CORE_SRCS) $(filter-out tests/test_mad2.c,$(TEST_MAD2_SRCS)) $(NAT_MACHINE_CPU)
# Legacy GSM-bridge cell-state ownership (refactor Phase 6): same full
# closure as test_mad2 (bridge reads SIM + MDI ring + FIQ lines).
TEST_MDI_GSM_STATE_SRCS := tests/test_mdi_gsm_state.c $(NAT_MAD2) $(NAT_MAD2_DSP) $(GSM_L1) $(GSM_L2) $(GSM_L3) $(GSM_BTS) $(NAT_MODELS) $(NAT_SERVICES) $(NAT_MACHINE) tools/sim_bridge.c src/harness/rf_trace.c src/harness/diagnostics/diag.c $(DSP_TRACE_FORMATTER_SRCS) src/harness/diagnostics/tx_event_monitor.c $(C54X_SRCS)
$(TEST_MDI_GSM_STATE_BIN): $(TEST_MDI_GSM_STATE_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_MDI_GSM_STATE_SRCS) $(NAT_MAD2_LIBS) -o $@

$(TEST_MAD2_BIN): $(TEST_MAD2_SRCS) $(APP_HDRS) tests/test_mad2_accessory.h tests/test_mad2_audio.h tests/test_mad2_charger.h tests/test_mad2_factory.h tests/test_mad2_timer0.h tests/test_mad2_gensio.h tests/test_mad2_ccont.h tests/test_mad2_deadlines.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_MAD2_SRCS) $(NAT_MAD2_LIBS) -o $@

$(TEST_FLASH_JEDEC_BIN): tests/test_flash_jedec.c $(FLASH_DEVICE_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_flash_jedec.c $(FLASH_DEVICE_SRCS) -o $@

$(TEST_FLASH_CATALOGUE_BIN): tests/test_flash_catalogue.c $(FLASH_DEVICE_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_flash_catalogue.c $(FLASH_DEVICE_SRCS) -o $@

$(TEST_FLASH_TIME_BIN): tests/test_flash_time.c $(FLASH_DEVICE_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_flash_time.c $(FLASH_DEVICE_SRCS) -o $@

TEST_HANDSET_DUMP_SRCS := tests/test_handset_dump.c src/harness/handset_dump.c src/harness/staged_file.c
$(TEST_HANDSET_DUMP_BIN): $(TEST_HANDSET_DUMP_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -UNDEBUG $(TEST_HANDSET_DUMP_SRCS) -o $@

$(TEST_FLASH_LOCK_BIN): tests/test_flash_lock.c $(FLASH_DEVICE_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_flash_lock.c $(FLASH_DEVICE_SRCS) -o $@

$(TEST_FLASH_SHARP_BIN): tests/test_flash_sharp.c $(FLASH_DEVICE_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_flash_sharp.c $(FLASH_DEVICE_SRCS) -o $@

$(TEST_FLASH_FETCH_BIN): tests/test_flash_fetch.c src/core/dct3_core.c src/core/dct3_debug_stub.c $(FLASH_DEVICE_SRCS) $(CORE_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_flash_fetch.c src/core/dct3_core.c src/core/dct3_debug_stub.c $(FLASH_DEVICE_SRCS) $(CORE_SRCS) -o $@

# Optional service integration fixture. tests/flash_writers.py compiles
# the guest ARM payloads into a private directory and drives this bench.
build/dct3_test_flash_writer: tests/test_flash_writer.c src/core/dct3_core.c src/core/dct3_debug_stub.c $(FLASH_DEVICE_SRCS) $(CORE_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$^) -lz -o $@

$(TEST_MACHINE_WARM_RESET_BIN): $(TEST_MACHINE_WARM_RESET_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_MACHINE_WARM_RESET_SRCS) $(NAT_MAD2_LIBS) -o $@

# DSP backend-selection precedence (refactor Phase 2 characterization): same
# link closure as test_mad2 (device model + profiles, no ARM core).
TEST_DSP_BACKEND_SELECT_SRCS := tests/test_dsp_backend_select.c $(DSP_HANDSET_TEST_SRCS)
# Snapshot section contracts (refactor Phase 4): same full closure as
# test_mad2 (the helpers live in the snapshot service TU).
TEST_SNAPSHOT_SECTIONS_SRCS := tests/test_snapshot_sections.c tests/test_snapshot_integrity.c tests/test_sim_handset.c tools/sim_host.c tools/sim_store.c $(NAT_CORE) $(CORE_SRCS) $(NAT_MAD2) $(NAT_MAD2_DSP) $(GSM_L1) $(GSM_L2) $(GSM_L3) $(GSM_BTS) $(NAT_MODELS) $(NAT_SERVICES) $(NAT_MACHINE) $(NAT_HARNESS) tools/sim_bridge.c $(C54X_SRCS)
$(TEST_SNAPSHOT_SECTIONS_BIN): $(TEST_SNAPSHOT_SECTIONS_SRCS) $(APP_HDRS) tests/test_snapshot_machine.h
	@mkdir -p build
	$(CC) $(NATIVE_TRACE_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_SNAPSHOT_SECTIONS_SRCS) $(NAT_MAD2_LIBS) -o $@ $(NATIVE_TIMELINE_LDFLAGS)
$(TEST_DSP_BACKEND_SELECT_BIN): $(TEST_DSP_BACKEND_SELECT_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_DSP_BACKEND_SELECT_SRCS) $(NAT_MAD2_LIBS) -o $@
TEST_DSP_IMAGE_PAGE1_SRCS := tests/test_dsp_image_page1.c $(C54_BASEBAND_SRCS) \
    $(C54_SRCS) $(DSP_C54X_DIR)/dsp54_bridge_image.c src/models/sha1.c
$(TEST_DSP_IMAGE_PAGE1_BIN): $(TEST_DSP_IMAGE_PAGE1_SRCS) $(APP_HDRS) $(C54_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(C54X_INC) $(TEST_DSP_IMAGE_PAGE1_SRCS) -o $@

# Load the model-selected DROM and check replacement of a live device.
TEST_DSP_DROM_SELECT_SRCS := tests/test_dsp_drom_select.c src/harness/dsp_image_request.c $(DSP_HANDSET_TEST_SRCS)
$(TEST_DSP_DROM_SELECT_BIN): $(TEST_DSP_DROM_SELECT_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_DSP_DROM_SELECT_SRCS) $(NAT_MAD2_LIBS) -o $@
# Supply complete runtime DSP images for image-dependent tests.
ROM4_RUNTIME := firmware/dsp/rom4/program.be16
ROM6_RUNTIME := firmware/dsp/rom6/program.be16
ROM6_LEGACY := build/rom6_full_stitched.bin
ROM6_RUNTIME_DEPS := $(ROM4_RUNTIME) $(ROM6_RUNTIME) $(ROM6_LEGACY)
# The ROM5 pair is opt-in at runtime. The image tests exercise it explicitly.
$(TEST_DSP_IMAGE_SELECT_BIN) $(TEST_DSP_IMAGE_CATALOG_BIN) $(TEST_DSP_DROM_SELECT_BIN): $(ROM5_RUNTIME)
$(ROM6_LEGACY): $(ROM6_RUNTIME)
	@mkdir -p $(dir $@)
	@ln -sfn ../firmware/dsp/rom6/program.be16 $@
TEST_DSP_IMAGE_SELECT_SRCS := tests/test_dsp_image_select.c $(DSP_HANDSET_TEST_SRCS)
TEST_DSP_IMAGE_SELECT_SRCS += src/harness/dsp_image_request.c
$(TEST_DSP_IMAGE_SELECT_BIN): $(TEST_DSP_IMAGE_SELECT_SRCS) $(APP_HDRS) $(ROM6_RUNTIME_DEPS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_DSP_IMAGE_SELECT_SRCS) $(NAT_MAD2_LIBS) -o $@
# Typed DSP image catalog (no machine/bridge closure; protocol identity and
# image geometry are checked before runtime dispatch wiring).
TEST_DSP_IMAGE_CATALOG_SRCS := tests/test_dsp_image_catalog.c src/models/dsp_image_catalog.c src/models/sha1.c src/harness/dsp_image_request.c
$(TEST_DSP_IMAGE_CATALOG_BIN): $(TEST_DSP_IMAGE_CATALOG_SRCS) $(APP_HDRS) $(ROM6_RUNTIME_DEPS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(TEST_DSP_IMAGE_CATALOG_SRCS) -o $@
dsp-image-catalog-test: $(TEST_DSP_IMAGE_CATALOG_BIN)
	@./$(TEST_DSP_IMAGE_CATALOG_BIN)

# Pure RF synth routes/actions: selected protocol plus scalar command inputs;
# bridge state and board effects stay outside this focused target.
TEST_DSP54_RF_SYNTH_ROUTE_SRCS := \
    tests/test_dsp54_rf_synth_route.c src/dsp/c54x/dsp54_rf_synth.c
$(TEST_DSP54_RF_SYNTH_ROUTE_BIN): $(TEST_DSP54_RF_SYNTH_ROUTE_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(C54X_INC) $(TEST_DSP54_RF_SYNTH_ROUTE_SRCS) -o $@
dsp54-rf-synth-route-test: $(TEST_DSP54_RF_SYNTH_ROUTE_BIN)
	@./$(TEST_DSP54_RF_SYNTH_ROUTE_BIN)

$(TEST_DSP_MDI_TRACE_BIN): tests/test_dsp_mdi_trace.c \
    src/harness/diagnostics/dsp_mdi_trace.c src/dsp/host/dsp_mdi_trace.h \
    src/dsp/mdi/mdi_trace.c src/dsp/mdi/mdi_trace.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_dsp_mdi_trace.c \
    src/harness/diagnostics/dsp_mdi_trace.c src/dsp/mdi/mdi_trace.c -o $@

$(TEST_DSP54_HPI_TRACE_BIN): tests/test_dsp54_hpi_trace.c \
    src/harness/diagnostics/dsp54_hpi_trace.c src/dsp/host/dsp_hpi_trace.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_dsp54_hpi_trace.c \
	    src/harness/diagnostics/dsp54_hpi_trace.c -o $@

$(TEST_DSP54_UPLOAD_TRACE_BIN): tests/test_dsp54_upload_trace.c \
    src/harness/diagnostics/dsp54_upload_trace.c src/dsp/host/dsp54_upload_trace.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_dsp54_upload_trace.c \
	    src/harness/diagnostics/dsp54_upload_trace.c -o $@

$(TEST_DSP54_RESET_TRACE_BIN): tests/test_dsp54_reset_trace.c \
    src/harness/diagnostics/dsp54_reset_trace.c src/dsp/host/dsp54_reset_trace.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_dsp54_reset_trace.c \
	    src/harness/diagnostics/dsp54_reset_trace.c -o $@

$(TEST_DSP54_LIFECYCLE_TRACE_BIN): tests/test_dsp54_lifecycle_trace.c \
    src/harness/diagnostics/dsp54_lifecycle_trace.c \
    src/dsp/host/dsp54_lifecycle_trace.h src/dsp/host/dsp54_drom_contract.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_dsp54_lifecycle_trace.c \
	    src/harness/diagnostics/dsp54_lifecycle_trace.c -o $@

$(TEST_DSP54_SYNTH_TRACE_BIN): tests/test_dsp54_synth_trace.c \
    src/harness/diagnostics/dsp54_synth_trace.c src/dsp/host/dsp54_synth_trace.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_dsp54_synth_trace.c \
	    src/harness/diagnostics/dsp54_synth_trace.c -o $@

$(TEST_DSP54_RF_SCHEDULE_TRACE_BIN): tests/test_dsp54_rf_schedule_trace.c \
    src/harness/diagnostics/dsp54_rf_schedule_trace.c \
    src/harness/diagnostics/dsp54_rf_trace_config.h \
    src/harness/diagnostics/dsp54_rf_counter_trace.c \
    src/dsp/host/dsp54_rf_schedule_trace.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_dsp54_rf_schedule_trace.c \
	    src/harness/diagnostics/dsp54_rf_schedule_trace.c \
	    src/harness/diagnostics/dsp54_rf_counter_trace.c -o $@

.PHONY: dsp54-rf-schedule-trace-test

safe-run-test: tests/test_safe_run.sh tools/safe_run.sh
	@./tests/test_safe_run.sh
.PHONY: safe-run-test

cap-test: tests/test_cap.py tools/cap.sh
	@python3 tests/test_cap.py
.PHONY: cap-test
run-fw-test: tests/test_run_fw_passthrough.sh run
	@./tests/test_run_fw_passthrough.sh
.PHONY: run-fw-test
ifneq ($(wildcard tools/dsp/disasm_dump.py),)
.PHONY: dsp-snapshot-overlay-test
dsp-snapshot-overlay-test: tests/test_dsp_snapshot_overlay.py tools/dsp/disasm_dump.py
	@python3 -m unittest discover -s tests -p test_dsp_snapshot_overlay.py
test: dsp-snapshot-overlay-test
endif

.PHONY: mu4-demo-test
mu4-demo-test: tests/test_mu4_demo.py tools/dsp/mu4_demo.py tools/dsp/extract_5510_mu4.py
	@python3 tests/test_mu4_demo.py
test: mu4-demo-test

# These tests require local service assets. Playback also uses libmp3lame.
MU4_TEST_DIR ?= firmware/5510/NPM-5/dsp/mu4/R061
MU4_PLAYBACK_SRCS := tests/test_mu4_playback.c $(C54X_MU4_SRCS)
build/dct3_test_mu4_playback: $(MU4_PLAYBACK_SRCS) $(APP_HDRS) Makefile
	@mkdir -p build
	$(GUI_CC) -std=gnu11 -O2 -Wall -Isrc -UNDEBUG $(MU4_PLAYBACK_SRCS) -lm -o $@
.PHONY: mu4-resident-test mu4-stereo-test mu4-playback-test
mu4-resident-test: build/dct3_test_mu4_playback
	$< "$(MU4_TEST_DIR)/ResidentBoot.bin" "$(MU4_TEST_DIR)/FactoryNAND.pages.bin" --resident

mu4-stereo-test: MU4_PLAYBACK_FLAGS := --stereo
mu4-stereo-test mu4-playback-test: build/dct3_test_mu4_playback
	@set -eu; dir=$$(mktemp -d); trap 'rm -f -- "$$dir/demo.pages"; rmdir -- "$$dir"' EXIT; \
	    python3 tools/dsp/mu4_demo.py "$(MU4_TEST_DIR)" "$$dir/demo.pages"; \
	    $< "$(MU4_TEST_DIR)/ResidentBoot.bin" "$$dir/demo.pages" $(MU4_PLAYBACK_FLAGS)

gui-pgo-selection-test: tests/test_gui_pgo_selection.py tools/perf/gui_binary.py tools/perf/call_phase.py tools/perf/pgo_qualification.py tests/test_perf_call_phase.py tests/fixtures/perf_bts_mt_active.json tests/test_perf_pgo_qualification.py tools/perf/accounted_process.py tests/test_perf_accounted_process.py tools/perf/networked_gui.py tests/test_perf_networked_gui.py tools/perf/profile_bundle.py tests/test_perf_profile_bundle.py tools/perf/shared_gui_profiles.py tests/test_perf_shared_gui_profiles.py
	@python3 tests/test_gui_pgo_selection.py
	@python3 tests/test_perf_call_phase.py
	@python3 tests/test_perf_pgo_qualification.py
	@python3 tests/test_perf_accounted_process.py
	@python3 tests/test_perf_networked_gui.py
	@python3 tests/test_perf_profile_corpus.py
	@python3 tests/test_perf_profile_bundle.py
	@python3 tests/test_perf_shared_gui_profiles.py
	@python3 tests/test_perf_profile_identity.py
gui-pgo-selection-test: tests/test_perf_profile_identity.py
gui-pgo-selection-test: tools/perf/profile_corpus.py tests/test_perf_profile_corpus.py
.PHONY: gui-pgo-selection-test
test: gui-pgo-selection-test

gsm-link-profile-test: tests/test_gsm_link_profile.py tools/gsm_link.py
	@python3 tests/test_gsm_link_profile.py
.PHONY: gsm-link-profile-test
test: gsm-link-profile-test

link-firmware-pack-test: tests/test_package_link_firmware.py tools/package_link_firmware.py
	@python3 tests/test_package_link_firmware.py
.PHONY: link-firmware-pack-test
test: link-firmware-pack-test

build/dct3_test_gsm_link_storage: tests/test_gsm_link_storage.c src/net/gsm_link_storage.c src/net/gsm_link_storage_json.c src/net/gsm_link_storage.h third_party/jsmn/jsmn.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -Ithird_party/jsmn $(filter %.c,$^) -o $@

gsm-link-storage-test: build/dct3_test_gsm_link_storage tools/gsm_link_storage_worker.py tools/gsm_link_sms_store.py tools/gsm_link_sms_reports.py tools/gsm_link_sms_journal.py tests/test_gsm_link_sms_store.py tests/test_gsm_link_sms_reports.py tests/test_gsm_link_sms_journal.py tests/test_gsm_link_storage_worker.py
	@python3 tests/test_gsm_link_sms_store.py
	@python3 tests/test_gsm_link_sms_journal.py
	@python3 tests/test_gsm_link_sms_reports.py
	@python3 tests/test_gsm_link_storage_worker.py
	@./build/dct3_test_gsm_link_storage
.PHONY: gsm-link-storage-test
test: gsm-link-storage-test

build/dct3_test_gsm_live_peer_gui_queue: tests/test_gsm_live_peer_gui_queue.c tools/gsm_live_peer_gui_queue.h tools/gui.h
	$(CC) $(TEST_CFLAGS) -Itools -pthread $< -o $@
.PHONY: gsm-live-peer-gui-queue-test
gsm-live-peer-gui-queue-test: build/dct3_test_gsm_live_peer_gui_queue
	@./build/dct3_test_gsm_live_peer_gui_queue
test: gsm-live-peer-gui-queue-test

.PHONY: threaded-gui-boundary-test
threaded-gui-boundary-test: build/dct3_boot_trace_gui tests/test_threaded_gui_boundary.py tests/fixtures/gui_threaded_reboot.c
	@python3 tests/test_threaded_gui_boundary.py --gui $(GUI_BIN) --cc "$(CC)"
safe-run-live-test: tests/test_safe_run_live.sh tools/safe_run.sh
	@./tests/test_safe_run_live.sh
.PHONY: safe-run-live-test
dsp54-rf-schedule-trace-test: $(TEST_DSP54_RF_SCHEDULE_TRACE_BIN)
	@./$(TEST_DSP54_RF_SCHEDULE_TRACE_BIN)

$(TEST_ROM6_CSD_TRACE_BIN): tests/test_dsp_rom6_csd_trace.c \
    src/harness/diagnostics/dsp_rom6_csd_trace.c src/dsp/host/dsp_rom6_csd_trace.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_dsp_rom6_csd_trace.c \
	    src/harness/diagnostics/dsp_rom6_csd_trace.c -o $@

$(TEST_DSP54_HPI_REPORT_TRACE_BIN): tests/test_dsp54_hpi_report_trace.c \
    src/harness/diagnostics/dsp54_hpi_report_trace.c src/dsp/host/dsp54_hpi_report_trace.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_dsp54_hpi_report_trace.c \
	    src/harness/diagnostics/dsp54_hpi_report_trace.c -o $@

$(TEST_MO_TCH_DIAG_BIN): tests/test_mo_tch_diag.c \
    src/harness/diagnostics/tx_trace.c src/gsm/radio/radio_ports.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -ffunction-sections -fdata-sections \
	    tests/test_mo_tch_diag.c src/harness/diagnostics/tx_trace.c \
	    -Wl,--gc-sections -o $@

# CTSI slottimer P0E-periodic contract: same full closure as backend_select
# (machine_init + live bridge + C54x core, no firmware image).
TEST_CTSI_SLOTTIMER_SRCS := tests/test_ctsi_slottimer.c $(DSP_HANDSET_TEST_SRCS)
$(TEST_CTSI_SLOTTIMER_BIN): $(TEST_CTSI_SLOTTIMER_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_CTSI_SLOTTIMER_SRCS) $(NAT_MAD2_LIBS) -o $@

# The transmit port owns request edges without a running handset.
TEST_RACH_RETRIGGER_SRCS := tests/test_dsp54_rach_retrigger_gate.c $(DSP_C54X_DIR)/dsp54_tx_port.c
$(TEST_RACH_RETRIGGER_BIN): $(TEST_RACH_RETRIGGER_SRCS) $(DSP_C54X_DIR)/dsp54_tx_port.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(C54X_INC) $(TEST_RACH_RETRIGGER_SRCS) -o $@

# Finite diagnostic collector + independent standard encoder; no C54 core.
TEST_DSP54_TX_RAM_ORACLE_SRCS := tests/test_dsp54_diag_tx_ram_oracle.c $(DSP_C54X_DIR)/dsp54_diag_tx_ram_oracle.c $(C54X_CODED_XCCH_TX_SRC) src/gsm/l1/gsm_dl.c
$(TEST_DSP54_TX_RAM_ORACLE_BIN): $(TEST_DSP54_TX_RAM_ORACLE_SRCS) $(DSP_C54X_DIR)/dsp54_diag_tx_ram_oracle.h $(DSP_C54X_DIR)/dsp54_coded_xcch_tx.h src/gsm/l1/gsm_dl.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(C54X_INC) $(TEST_DSP54_TX_RAM_ORACLE_SRCS) -o $@

TEST_DSP54_RX_CONJUGATION_SRCS := tests/test_dsp54_diag_rx_conjugation.c $(C54X_RX_CONJUGATION_SRC)
$(TEST_DSP54_RX_CONJUGATION_BIN): $(TEST_DSP54_RX_CONJUGATION_SRCS) $(DSP_C54X_DIR)/dsp54_diag_rx_conjugation.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(C54X_INC) $(TEST_DSP54_RX_CONJUGATION_SRCS) -o $@

$(TEST_DSP54_RF_COUNTER_BIN): tests/test_dsp54_rf_counter.c $(DSP_C54X_DIR)/dsp54_rf_counter.c $(DSP_C54X_DIR)/dsp54_rf_counter.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(C54X_INC) tests/test_dsp54_rf_counter.c $(DSP_C54X_DIR)/dsp54_rf_counter.c -o $@

$(TEST_DSP54_TIMED_OUTPUT_BIN): tests/test_dsp54_timed_output.c $(DSP_C54X_DIR)/dsp54_bridge_timed_output.c $(DSP_C54X_DIR)/dsp54_bridge_timed_output.h $(DSP_C54X_DIR)/dsp54_rf_counter.c $(DSP_C54X_DIR)/dsp54_rf_counter.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(C54X_INC) tests/test_dsp54_timed_output.c $(DSP_C54X_DIR)/dsp54_bridge_timed_output.c $(DSP_C54X_DIR)/dsp54_rf_counter.c -o $@

# Keep the full 16-bit packed decimal sweep out of the default test run.
.PHONY: msp430-test msp430-exhaustive
msp430-test: build/dct3_test_msp430_cpu build/dct3_test_msp430_arithmetic build/dct3_test_msp430_f135
	@build/dct3_test_msp430_cpu
	@build/dct3_test_msp430_arithmetic
	@build/dct3_test_msp430_f135

build/dct3_test_msp430_f135: tests/msp430/test_f135.c $(F135_SRCS) $(F135_HDRS) Makefile
	@mkdir -p "$(@D)"
	$(CC) -std=c11 -O2 -Wall -Wextra -Werror -Isrc -UNDEBUG $< $(F135_SRCS) -o "$@"

msp430-exhaustive: build/dct3_test_msp430_arithmetic
	@$< --exhaustive

build/dct3_test_msp430_%: tests/msp430/test_%.c tests/msp430/fixture.h $(MSP430_SRCS) $(MSP430_HDRS) Makefile
	@mkdir -p "$(@D)"
	$(CC) -std=c11 -O2 -Wall -Wextra -Werror -Isrc -UNDEBUG $< $(MSP430_SRCS) -o "$@"

# The outer make invocation owns the build resource guard.
.PHONY: c54-test c54x-wait-clock-test
c54-test:
	@mkdir -p build
	@TMPDIR="$${TMPDIR:-$(abspath build)}" CC="$(CC)" sh tests/c54/run.sh

build/dct3_test_c54_wait: tests/c54/test_poll.c $(C54_SRCS) $(C54_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -Isrc/lib/c54 -UNDEBUG tests/c54/test_poll.c $(C54_SRCS) -o $@

c54x-wait-clock-test: build/dct3_test_c54_wait
	@./$<

MU4_INSTALL_SRCS := tools/dsp/mu4_factory_nand.c $(DSP_C54X_DIR)/mu4/nand.c \
    $(C54_SRCS) $(VC5416_SRCS)

build/mu4_factory_nand: $(MU4_INSTALL_SRCS) $(APP_HDRS) Makefile
	@mkdir -p build
	$(GUI_CC) -std=c11 -O2 -Wall -Isrc $(MU4_INSTALL_SRCS) -o $@

# Existing arithmetic entry points share the portable ISA suite.
.PHONY: dsp-adds-saturation-test c54x-ovm-test c54x-conditional-store-test
dsp-adds-saturation-test c54x-ovm-test c54x-conditional-store-test: c54-test

# Post-mortem rendering characterization (refactor Phase 2): minimal closure
# (test + harness/diagnostics/diag.c; the symbol table is a static header).
TEST_POSTMORTEM_SRCS := tests/test_postmortem.c src/harness/diagnostics/diag.c
$(TEST_POSTMORTEM_BIN): $(TEST_POSTMORTEM_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(TEST_POSTMORTEM_SRCS) -o $@

# Standalone handset checks. No firmware or service bridge is needed.
build/dct3_test_6090_mbus: tests/test_6090_mbus.c src/hw/mbus/mbus.c src/hw/mbus/rte2hj.c src/hw/mbus/mbus.h src/hw/mbus/rte2hj.h src/hw/mad2/irq.h $(GSM_SIM_SRCS) $(GSM_SIM_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$^) -o $@

build/dct3_test_6090_lcd: tests/test_6090_lcd.c src/hw/display/display.c $(NME3_DISPLAY_SRCS) src/hw/display/display.h src/hw/display/rte2hj_internal.h src/models/mcu_id.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$^) -o $@

build/dct3_test_6090_inbox: tests/test_6090_inbox.c build/libgsm_sim.a
	$(CC) $(GSM_SIM_CFLAGS) $^ -o $@

build/dct3_test_fax_bcs: tests/test_fax_bcs.c src/host/fax_bcs.c src/host/fax_bcs.h src/host/hdlc.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$^) -o $@

build/dct3_test_fax_page: tests/test_fax_page.c src/host/fax_page.c src/host/fax_page.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$^) -o $@

build/dct3_test_v110: tests/test_v110.c src/host/v110.c src/host/v110.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$^) -o $@

.PHONY: 6090-test 6090-mbus-test
test: 6090-test
6090-mbus-test: build/dct3_test_6090_mbus
	./$<
6090-test: 6090-mbus-test build/dct3_test_6090_lcd $(TEST_BOOT_TRACE_CONFIG_BIN) build/dct3_test_v110 build/dct3_test_fax_page build/dct3_test_fax_bcs
	./build/dct3_test_fax_bcs
	./build/dct3_test_fax_page
	./build/dct3_test_v110
	./build/dct3_test_6090_lcd
	./$(TEST_BOOT_TRACE_CONFIG_BIN)
	python3 -B tests/test_6090_prepare.py

# The final UI exchange is independent of firmware images and physical links.
build/dct3_test_mbus_settings: tests/test_mbus_settings.c src/services/identity_provision.c src/hw/mbus/mbus.c src/services/dct3_calcul.c $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(C54X_INC) $< src/hw/mbus/mbus.c src/services/dct3_calcul.c -o $@

.PHONY: mbus-settings-test
mbus-settings-test: build/dct3_test_mbus_settings
	./$<

test: mbus-settings-test

# SIMlock family provisioning (services-only closure: no machine/DSP linkage).
TEST_SIMLOCK_PROVISION_SRCS := tests/test_simlock_provision.c src/services/eeprom_provision.c src/services/dct3_calcul.c src/services/cobba_serial.c src/hw/eeprom/ext_eeprom.c src/hw/eeprom/eeprom.c
$(TEST_SIMLOCK_PROVISION_BIN): $(TEST_SIMLOCK_PROVISION_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(TEST_SIMLOCK_PROVISION_SRCS) -o $@
# Slot-13 chunk reseal (services-only closure: no machine/DSP linkage).
TEST_SELFTEST_PROVISION_SRCS := tests/test_selftest_provision.c src/services/selftest_provision.c
$(TEST_SELFTEST_PROVISION_BIN): $(TEST_SELFTEST_PROVISION_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(TEST_SELFTEST_PROVISION_SRCS) -o $@

# ROM6 pre-boot identity KAT (services-only closure: no machine/DSP linkage).
TEST_ROM6_IDENTITY_SRCS := tests/test_rom6_identity.c src/services/rom6_identity.c src/services/rom6_identity_refresh.c src/services/dct3_calcul.c src/services/cobba_serial.c

$(TEST_ROM6_AUDIO_BIN): tests/test_rom6_audio_provision.c src/services/rom6_audio_provision.c src/services/rom6_audio_provision.h src/services/rom6_store_a.h src/models/model_eeprom.h
	@mkdir -p $(dir $@)
	$(CC) -std=gnu11 -O2 -Wall -Wextra -Isrc $(filter %.c,$^) -o $@

.PHONY: rom6-audio-provision-test
rom6-audio-provision-test: $(TEST_ROM6_AUDIO_BIN)
	$(abspath $(TEST_ROM6_AUDIO_BIN))

test: rom6-audio-provision-test
$(TEST_ROM6_IDENTITY_BIN): $(TEST_ROM6_IDENTITY_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(TEST_ROM6_IDENTITY_SRCS) -o $@

# ROM6 identity journal behavior at the curated 2100 store-A geometry.
TEST_ROM6_IDENTITY_2100_SRCS := tests/test_rom6_identity_2100.c src/services/rom6_identity.c src/services/rom6_identity_refresh.c src/services/dct3_calcul.c src/services/cobba_serial.c
$(TEST_ROM6_IDENTITY_2100_BIN): $(TEST_ROM6_IDENTITY_2100_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(TEST_ROM6_IDENTITY_2100_SRCS) -o $@

# ROM6 OrigIMEI slot rule (profile-driven slot, XOR-0x65 BCD, pre-reseal order).
TEST_ROM6_IDENTITY_ORIGIMEI_SRCS := tests/test_rom6_identity_origimei.c src/services/rom6_identity.c src/services/rom6_identity_refresh.c src/services/dct3_calcul.c src/services/cobba_serial.c
$(TEST_ROM6_IDENTITY_ORIGIMEI_BIN): $(TEST_ROM6_IDENTITY_ORIGIMEI_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(TEST_ROM6_IDENTITY_ORIGIMEI_SRCS) -o $@

# ROM6 identity profile opt-in (descriptor-only: no registry, no DSP engine).
TEST_ROM6_IDENTITY_PROFILES_SRCS := tests/test_rom6_identity_profiles.c src/models/3310/profile.c src/models/8210/profile.c src/models/8850/profile.c src/models/3330/profile.c src/models/3350/profile.c src/models/3390/profile.c src/models/3395/profile.c src/models/3410/profile.c src/models/5210/profile.c src/models/5510/profile.c src/models/8250/profile.c src/models/8855/profile.c src/models/6210/profile.c src/models/6250/profile.c src/models/8890/profile.c src/models/8290/profile.c src/models/2100/profile.c src/models/5130/profile.c src/models/6130/profile.c src/models/6190/profile.c src/models/5110/profile.c src/models/5110i/profile.c src/models/eeprom_blobs.c src/models/mad2_sigs.c src/services/dct3_calcul.c src/services/cobba_serial.c
$(TEST_ROM6_IDENTITY_PROFILES_BIN): $(TEST_ROM6_IDENTITY_PROFILES_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(TEST_ROM6_IDENTITY_PROFILES_SRCS) -o $@

# ROM6 identity manifest cache (edge file layer + service first-try closure).
TEST_ROM6_MANIFEST_SRCS := tests/test_rom6_identity_manifest.c tools/rom6_identity_manifest.c src/services/rom6_identity.c src/services/rom6_identity_refresh.c src/services/dct3_calcul.c src/services/cobba_serial.c
$(TEST_ROM6_MANIFEST_BIN): $(TEST_ROM6_MANIFEST_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(TEST_ROM6_MANIFEST_SRCS) -o $@

# --- Phase 2 boot-trace harness (native) ---
# Override the image with:  make trace FW="flash/Nokia 3310 ....bin"
# Model profiles + registry/resolver (the web build picks these up via the manifest).
MODEL_SRCS := $(NAT_MODELS)
# Shared harness layer (Phase 8 H0): fault-detect + reset-recovery orchestration,
# consumed by BOTH the native drivers (explicit list below) and the wasm build (the
# manifest). New files must join mk/components/{web,native}.mk AND the explicit
# native lists.
HARNESS_SRCS := $(NAT_HARNESS)
# Composition root (refactor Phase 10.5): Dct3Machine wrapper, adopted one
# shell per slice (boot_trace first).
MACHINE_SRCS := $(NAT_MACHINE) $(NAT_MACHINE_CPU)
# Device model (top-level + dsp/ subdir via NAT_MAD2_DSP) + GSM L1 protocol
# package (moved to src/gsm/l1 in Phase 5; still linked everywhere the old
# recursive src/mad2 glob reached).
MAD2_SRCS := $(NAT_MAD2) $(NAT_MAD2_DSP) $(GSM_L1) $(GSM_L2) $(GSM_L3) $(GSM_BTS)
# Internet handset-link worker (opt-in at runtime; native only, never web).
LINK_NET_SRCS := src/net/gsm_link_worker.c src/net/gsm_link_owner.c src/net/gsm_link_quic.c src/net/gsm_link_agent.c src/net/gsm_link_agent_stream.c src/net/gsm_link_agent_sms.c src/net/gsm_link_wire.c src/net/gsm_link_wire_sms.c src/net/gsm_link_crypto.c
LINK_NET_SRCS += $(filter-out %.h src/gsm/bts/gsm_link_sms_port.c,$(LINK_SMS_CLIENT_COMMON))
LINK_QUIC_SRCS := third_party/quicly/lib/bplus_ranges.c third_party/quicly/lib/cc-cubic.c third_party/quicly/lib/cc-pico.c third_party/quicly/lib/defaults.c third_party/quicly/lib/frame.c third_party/quicly/lib/local_cid.c third_party/quicly/lib/loss.c third_party/quicly/lib/quicly.c third_party/quicly/lib/ranges.c third_party/quicly/lib/rate.c third_party/quicly/lib/recvstate.c third_party/quicly/lib/remote_cid.c third_party/quicly/lib/sendstate.c third_party/quicly/lib/sentmap.c third_party/quicly/lib/streambuf.c third_party/picotls/lib/asn1.c third_party/picotls/lib/hpke.c third_party/picotls/lib/openssl.c third_party/picotls/lib/pembase64.c third_party/picotls/lib/picotls.c
# Standalone services (src/services) — invoked by the platform but not part of it.
SERVICES_SRCS := $(NAT_SERVICES)

TRACE_BIN  := build/dct3_boot_trace
# The machine, board services and native runner stay in sync across all
# frontends. Only development binaries link the Internet client and flasher.
# Keep the interpreter and device objects ahead of the CLI and GUI
# driver. Splitting or adding driver modules can otherwise move every
# hot function in a non-LTO build, even with unchanged core objects.
NATIVE_RUNNER_SRCS := tools/sim_store.c tools/sim_host.c \
    tools/rom6_identity_manifest.c tools/gsm_live_peer_pcm.c tools/dsp_sync_stats.c \
    $(NAT_COSIM_CONSOLE) $(NAT_LIVE_PEER_SCRIPT) $(NAT_MU4_FRONTEND) \
    src/core/dct3_core.c src/core/dct3_debug_stub.c $(MAD2_SRCS) $(SERVICES_SRCS) \
    tools/sim_bridge.c tools/mbus_bridge.c tools/fbus_bridge.c tools/irda_bridge.c \
    $(HARNESS_SRCS) $(MACHINE_SRCS) $(CORE_SRCS) $(C54X_SRCS) $(NAT_BOOT_TRACE)
TRACE_SRCS := $(NATIVE_RUNNER_SRCS) $(MODEL_SRCS) tools/gsm_link_bootstrap.c \
    $(LINK_NET_SRCS) $(LINK_QUIC_SRCS) tools/flasher_bus.c tools/flasher_port.c
FW         ?=

NATIVE_BASE_CFLAGS := -std=gnu11 -O2 $(NATIVE_LTO) $(NATIVE_PLATFORM_CFLAGS) -g -Wall $(APP_INC) -Itools $(DEFS) $(LINK_NET_INC)

NATIVE_TRACE_CFLAGS := $(NATIVE_BASE_CFLAGS) $(NATIVE_MODEL_DEFS)

# Older scripts can use the original targets. They build the same native
# executables as every other phone. The trace alias must not start a run.
.PHONY: 6090 6090-trace 6090-gui
6090: 6090-trace 6090-gui
6090-trace: $(TRACE_BIN)
6090-gui: gui

# Use Clang for the native GUI's lean C54x clock-budget interpreter.
# An explicit CC applies to the GUI too, unless GUI_CC is set separately.
ifeq ($(origin CC),default)
GUI_CC ?= $(or $(shell command -v clang || command -v clang-22 || command -v clang-21 || command -v clang-20),clang)
else
GUI_CC ?= $(CC)
endif

# Keep the native boot-trace translation units incremental without allowing lean
# and diagnostic C54X configurations to share objects.  The source path is part
# of each object name, so identical basenames in different trees cannot collide.
TRACE_OBJDIR := build/trace/$(C54X_BUILD)/obj
NAT_FRONTEND_HEADERS += tools/flasher_bus.h tools/flasher_port.h
TRACE_NATIVE_SRCS := $(TRACE_SRCS)
TRACE_NATIVE_OBJS := $(patsubst %.c,$(TRACE_OBJDIR)/%.o,$(TRACE_NATIVE_SRCS))
TRACE_NATIVE_DEPS := $(TRACE_NATIVE_OBJS:.o=.d)
-include $(TRACE_NATIVE_DEPS)

trace: $(TRACE_BIN)
	@./$(TRACE_BIN) $(if $(FW),"$(FW)")

$(TRACE_OBJDIR)/%.o: %.c Makefile mk/components/native.mk | $(LINK_NET_DEPS)
	@mkdir -p $(dir $@)
	$(CC) $(NATIVE_TRACE_CFLAGS) $(C54X_INC) -MMD -MP -MF "$(@:.o=.d)" -c $< -o $@

$(TRACE_BIN): Makefile mk/components/native.mk $(TRACE_NATIVE_OBJS) $(TRACE_SRCS) $(NAT_FRONTEND_HEADERS) $(LINK_NET_DEPS)
	@mkdir -p build
	tools/atomic_link.sh "$@" -- $(CC) $(NATIVE_TRACE_CFLAGS) $(C54X_INC) $(TRACE_NATIVE_OBJS) $(LINK_NET_LIBS) $(NATIVE_TIMELINE_LDFLAGS)

# Optional stock NOR replay. GNU ld wraps the two MMIO hooks for observation only.
build/dct3_test_flash_stock: tests/flash_stock_trace.c $(TRACE_NATIVE_OBJS) $(NAT_FRONTEND_HEADERS) $(ROM6_RUNTIME_DEPS) $(LINK_NET_DEPS)
	@mkdir -p build
	tools/atomic_link.sh "$@" -- $(CC) $(NATIVE_TRACE_CFLAGS) $(C54X_INC) $< $(TRACE_NATIVE_OBJS) $(LINK_NET_LIBS) $(NATIVE_TIMELINE_LDFLAGS) -Wl,--wrap=mad2_read,--wrap=mad2_write

# The stop fixture wraps harness outcomes at the runner boundary. Keep
# just these call sites visible to GNU ld even in an optimized trace build.
NATIVE_STOP_RUNNER := $(TRACE_OBJDIR)/tests/native_stop_loop.o
NATIVE_STOP_OBJS := $(filter-out $(TRACE_OBJDIR)/tools/boot_trace_loop.o,$(TRACE_NATIVE_OBJS)) $(NATIVE_STOP_RUNNER)
-include $(NATIVE_STOP_RUNNER:.o=.d)
$(NATIVE_STOP_RUNNER): tools/boot_trace_loop.c Makefile mk/components/native.mk | $(LINK_NET_DEPS)
	@mkdir -p $(dir $@)
	$(CC) $(NATIVE_TRACE_CFLAGS) $(C54X_INC) -fno-lto -MMD -MP -c $< -o $@

build/dct3_test_native_stops: tests/native_stop_trace.c $(NATIVE_STOP_OBJS) $(NAT_FRONTEND_HEADERS) $(ROM6_RUNTIME_DEPS) $(LINK_NET_DEPS)
	@mkdir -p build
	tools/atomic_link.sh "$@" -- $(CC) $(NATIVE_TRACE_CFLAGS) $(C54X_INC) $< $(NATIVE_STOP_OBJS) $(LINK_NET_LIBS) $(NATIVE_TIMELINE_LDFLAGS) \
	    -Wl,--wrap=harness_observe,--wrap=harness_fault_report,--wrap=machine_warm_reset

.PHONY: native-stops-test
native-stops-test: build/dct3_test_native_stops
	@python3 tests/native_stops.py

# --- Opt-in native PGO builds --------------------------------------------------
#
# The ordinary trace/gui recipes intentionally remain single-invocation builds.  The
# opt-in PGO recipes below compile one mirrored object per translation unit instead:
#
#   build/pgo/trace/lean/obj/src/models/3310/profile.o
#   build/pgo/profile/trace/lean/#…#obj#src#models#3310#profile.gcda
#
# GCC's profile filename is derived from the object pathname.  Mirroring the source
# tree therefore keeps duplicate basenames (notably the model profile.c files) in
# distinct profile slots and avoids libgcov checksum-overwrite collisions.  The
# object pathname and profile root are identical for generation and use; only the
# target-specific PGO_MODE changes.  Objects are deliberately FORCE'd because make
# does not otherwise know that -fprofile-generate and -fprofile-use are different
# compile modes.  This is an explicit workflow, so rebuilding its object graph is
# preferable to silently mixing modes.
#
# Defaults are lean C54x and O2+LTO, exactly like trace/gui.  Override
# PGO_PROFILE_DIR=/some/disposable/location when training outside build/.  Profile
# data is never a normal build input and `pgo-clean` removes only build/pgo.
PGO_PROFILE_DIR ?= build/pgo/profile
PGO_VARIANT     := $(C54X_BUILD)
PGO_TRACE_ROOT  := build/pgo/trace/$(PGO_VARIANT)
PGO_GUI_ROOT    := build/pgo/gui/$(PGO_VARIANT)
# Normalize PGO roots to absolute paths.  The profile runtime records
# slash-preserved absolute object paths under the profile dir, while a
# relative -o makes -fprofile-use look up a hash-mangled name instead —
# silently discarding every profile (verified: universal
# -Wmissing-profile, zero PGO effect).  Absolute object paths keep
# generation and use in agreement (the kernel collapses the doubled
# slash at the join).
override PGO_PROFILE_DIR := $(abspath $(PGO_PROFILE_DIR))
override PGO_TRACE_ROOT := $(abspath $(PGO_TRACE_ROOT))
override PGO_GUI_ROOT := $(abspath $(PGO_GUI_ROOT))
PGO_TRACE_OBJDIR := $(PGO_TRACE_ROOT)/obj
PGO_GUI_OBJDIR   := $(PGO_GUI_ROOT)/obj
PGO_TRACE_PROFDIR := $(PGO_PROFILE_DIR)/trace/$(PGO_VARIANT)
PGO_GUI_PROFDIR   := $(PGO_PROFILE_DIR)/gui/$(PGO_VARIANT)
PGO_TRACE_GEN_BIN := $(PGO_TRACE_ROOT)/dct3_boot_trace_pgo_gen
PGO_TRACE_USE_BIN := $(PGO_TRACE_ROOT)/dct3_boot_trace_pgo_use
PGO_GUI_GEN_BIN   := $(PGO_GUI_ROOT)/dct3_boot_trace_gui_pgo_gen
PGO_GUI_USE_BIN   := $(PGO_GUI_ROOT)/dct3_boot_trace_gui_pgo_use
PGO_TRACE_OBJS    := $(patsubst %.c,$(PGO_TRACE_OBJDIR)/%.o,$(TRACE_SRCS))
include mk/mu4.mk
GUI_SRCS          := $(TRACE_SRCS) $(NAT_GUI_FRONTEND) $(MU4_WORKER_SRC)
PGO_GUI_SRCS      := $(GUI_SRCS)
PGO_GUI_OBJS      := $(patsubst %.c,$(PGO_GUI_OBJDIR)/%.o,$(PGO_GUI_SRCS))
# Make normally deletes object prerequisites it considers intermediate after linking;
# retain these graphs so profiles can be audited and the subsequent use build can
# prove it is consuming the same mirrored identities.
.SECONDARY: $(PGO_TRACE_OBJS) $(PGO_GUI_OBJS)

# Target-specific PGO_MODE is inherited by all object/link prerequisites.  Keep this
# recursive so the value is selected when make is executing the target, not while the
# Makefile is parsed.
# Frontend and DSP worker may execute the same instrumented helpers. Profile
# counters must be atomic even when the native link does not pass -pthread.
PGO_TRACE_FLAGS = $(if $(filter generate,$(PGO_MODE)),-fprofile-generate=$(PGO_TRACE_PROFDIR) -fprofile-update=atomic,-fprofile-use=$(PGO_TRACE_PROFDIR) -fprofile-correction)
PGO_GUI_CLANG := $(findstring clang,$(shell $(CC) --version 2>/dev/null | head -n 1))
PGO_GUI_LAYOUT := $(if $(PGO_GUI_CLANG),,$(strip $(THREADED_PGO)))
ifneq ($(PGO_GUI_CLANG),)
ifeq ($(HOST_OS),Darwin)
LLVM_PROFDATA ?= xcrun llvm-profdata
else
LLVM_PROFDATA ?= $(or $(patsubst clang-%,llvm-profdata-%,$(filter clang-%,$(notdir $(CC)))),llvm-profdata)
endif
PGO_GUI_PROFILE := $(PGO_GUI_PROFDIR)/gui.profdata
PGO_GUI_FLAGS = $(PGO_GUI_TARGET_FLAGS) $(if $(filter generate,$(PGO_MODE)),-fprofile-generate="$(PGO_GUI_PROFDIR)" -fprofile-update=atomic,-fprofile-use="$(PGO_GUI_PROFILE)" -Werror=profile-instr-out-of-date)
else
PGO_GUI_OBJECT_FLAGS = -dumpdir '' -dumpbase '$*' -fprofile-prefix-path='$(CURDIR)'
PGO_GUI_FLAGS   = $(if $(filter generate,$(PGO_MODE)),-fprofile-generate=$(PGO_GUI_PROFDIR) -fprofile-update=atomic,-fprofile-use=$(PGO_GUI_PROFDIR) -fprofile-correction)

# Every imported/executed count must actually be consumed. Intentionally
# unexecuted TUs may lack counts, but a CFG mismatch is always an error.
PGO_GUI_FLAGS += $(if $(filter use,$(PGO_MODE)),-Werror=coverage-mismatch)
ifneq ($(strip $(PGO_REQUIRE_PROFILES)),)
$(addprefix $(PGO_GUI_OBJDIR)/,$(PGO_REQUIRE_PROFILES)): private PGO_GUI_FLAGS += -Werror=missing-profile
endif
endif

# Expanded build identity for portable count compatibility. Export values
# directly rather than interpolating compiler flags into shell or JSON text.
.PHONY: pgo-gui-config pgo-gui-shared
pgo-gui-config: export PGO_CONFIG_CC := $(CC)
pgo-gui-config: export PGO_CONFIG_VARIANT := $(C54X_BUILD)
pgo-gui-config: export PGO_CONFIG_CFLAGS = $(NATIVE_TRACE_CFLAGS) $(C54X_INC) -DDCT3_SDL $(SDL_CFLAGS) $(MU4_GUI_FLAGS)
pgo-gui-config: export PGO_CONFIG_LIBS = $(MU4_GUI_FLAGS) $(SDL_LIBS) $(LINK_NET_LIBS) $(NATIVE_TIMELINE_LDFLAGS)
pgo-gui-config: export PGO_CONFIG_SOURCES = $(PGO_GUI_SRCS)
pgo-gui-config: export PGO_CONFIG_DSP_FLAGS = $(if $(PGO_GUI_LAYOUT),-O3 $(NATIVE_LAYOUT_FLAGS))
pgo-gui-config: export PGO_CONFIG_TICK_FLAGS = $(if $(PGO_GUI_LAYOUT),$(NATIVE_LAYOUT_FLAGS))
pgo-gui-config: export PGO_CONFIG_IDENTITY := canonical-relative-aux-v1
pgo-gui-config: export PGO_CONFIG_LLVM_PROFDATA = $(if $(PGO_GUI_CLANG),$(LLVM_PROFDATA))
pgo-gui-config: export PGO_CONFIG_TARGET_FLAGS = $(PGO_GUI_TARGET_FLAGS)
pgo-gui-config:
	@python3 tools/perf/shared_gui_profiles.py config

pgo-gui-shared:
	tools/safe_run.sh --kind build --runtime 90m -- env -i HOME="$$HOME" PATH="$$PATH" LC_ALL=C TMPDIR="$$TMPDIR" CC="$(CC)" python3 tools/perf/shared_gui_profiles.py build

FORCE:

# Generation builds only; run the resulting binary with a deterministic FW/step
# script to train it.  SDL_VIDEODRIVER=dummy makes the GUI binary usable headlessly
# when SDL supports its dummy backend, while an interactive GUI run is also valid.
pgo-trace-gen: PGO_MODE := generate
pgo-trace-gen: $(PGO_TRACE_GEN_BIN)
	@echo "[pgo] trace generator: $(PGO_TRACE_GEN_BIN)"
	@echo "[pgo] train with: ./$(PGO_TRACE_GEN_BIN) \"$(or $(FW),firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls)\" <steps>"

pgo-trace-use: PGO_MODE := use
pgo-trace-use: $(PGO_TRACE_USE_BIN)
	@echo "[pgo] trace use binary: $(PGO_TRACE_USE_BIN)"

# Build the candidate in a private graph; publication happens only after call validation.
.PHONY: pgo-gui-promote
# Keep the selected GUI compiler ahead of command-line overrides inherited by child make.
pgo-gui-promote: private MAKEOVERRIDES :=
pgo-gui-promote:
	tools/safe_run.sh --kind build --runtime 6h -- env PATH="$(PATH)" TMPDIR="$(TMPDIR)" \
	  $(if $(DCT3_PGO_RELAY_BIN),DCT3_PGO_RELAY_BIN="$(DCT3_PGO_RELAY_BIN)") \
	  $(if $(DCT3_PGO_RELAY_WORKER),DCT3_PGO_RELAY_WORKER="$(DCT3_PGO_RELAY_WORKER)") \
	  CC="$(GUI_CC)" PGO_GUI_TARGET_FLAGS="$(if $(GUI_PGO_CLANG),$(GUI_PGO_TUNE))" \
	  python3 tools/perf/train_threaded_gui.py $(PGO_PROMOTE_ARGS)

ifneq ($(PGO_GUI_LAYOUT),)
$(PGO_GUI_OBJDIR)/src/lib/c54/run.o: private PGO_GUI_FLAGS += -O3 $(NATIVE_LAYOUT_FLAGS)
# Keep the frequently visited bridge paths together while retaining all counts.
# Paired ordinary calls improve; file-fed calls preserve exact PCM/media.
$(PGO_GUI_OBJDIR)/src/dsp/c54x/dsp54_bridge_tick.o: private PGO_GUI_FLAGS += $(NATIVE_LAYOUT_FLAGS)
endif

pgo-gui-gen: PGO_MODE := generate
pgo-gui-gen: $(PGO_GUI_GEN_BIN)
	@echo "[pgo] GUI generator: $(PGO_GUI_GEN_BIN)"
	@echo "[pgo] train with: GUI=1 GUIQUITAT=120000000 \"$(PGO_GUI_GEN_BIN)\" \"$(or $(FW),firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls)\""

pgo-gui-use: PGO_MODE := use
pgo-gui-use: $(PGO_GUI_USE_BIN)
	@echo "[pgo] GUI use binary: $(PGO_GUI_USE_BIN)"

# The local Clang build can use the CPU it is training and running on.
GUI_PGO_TUNE ?= $(if $(filter Linux-x86_64,$(HOST_OS)-$(shell uname -m)),-march=native)
GUI_PGO_CLANG := $(findstring clang,$(shell $(GUI_CC) --version 2>/dev/null | head -n 1))
.PHONY: gui-pgo gui-pgo-gen
gui-pgo-gen:
	$(MAKE) CC="$(GUI_CC)" PGO_GUI_TARGET_FLAGS="$(GUI_PGO_TUNE)" pgo-gui-gen

ifneq ($(GUI_PGO_CLANG),)
gui-pgo:
	$(MAKE) CC="$(GUI_CC)" PGO_GUI_TARGET_FLAGS="$(GUI_PGO_TUNE)" pgo-gui-use
else
gui-pgo:
	env CC="$(GUI_CC)" python3 tools/perf/train_threaded_gui.py --no-export
endif

# A deliberately narrow layout check.  It validates the mirrored object graph and
# reports the number of distinct gcda paths after training; missing profiles remain
# visible as GCC -fprofile-use warnings and are allowed for deliberately untrained
# TUs.  The checker is read-only and never touches build output.
pgo-trace-check: tools/perf/check_pgo_layout.py
	@python3 tools/perf/check_pgo_layout.py --obj-root "$(PGO_TRACE_OBJDIR)" --profile-root "$(PGO_TRACE_PROFDIR)"

ifneq ($(PGO_GUI_CLANG),)
pgo-gui-check: $(PGO_GUI_PROFILE)
	$(LLVM_PROFDATA) show "$(PGO_GUI_PROFILE)"

$(PGO_GUI_PROFILE): $(wildcard $(PGO_GUI_PROFDIR)/*.profraw)
	@test -n "$^" || { echo 'Build with make gui-pgo-gen and run the generator to collect LLVM profiles first.' >&2; exit 1; }
	$(LLVM_PROFDATA) merge -output="$@" $^

else
pgo-gui-check: tools/perf/check_pgo_layout.py
	@python3 tools/perf/check_pgo_layout.py --identity canonical --obj-root "$(PGO_GUI_OBJDIR)" --profile-root "$(PGO_GUI_PROFDIR)"
endif

pgo-check: pgo-trace-check pgo-gui-check

pgo-clean:
	@rm -rf build/pgo
	@echo "[pgo] removed build/pgo (profile/object graphs only)"

$(PGO_TRACE_GEN_BIN): FORCE $(PGO_TRACE_OBJS) $(TRACE_SRCS) $(LINK_NET_DEPS)
	@mkdir -p $(dir $@) "$(PGO_TRACE_PROFDIR)"
	tools/atomic_link.sh "$@" -- $(CC) $(NATIVE_TRACE_CFLAGS) $(C54X_INC) $(PGO_TRACE_FLAGS) $(PGO_TRACE_OBJS) $(LINK_NET_LIBS) $(NATIVE_TIMELINE_LDFLAGS)

$(PGO_TRACE_USE_BIN): FORCE $(PGO_TRACE_OBJS) $(TRACE_SRCS) $(LINK_NET_DEPS)
	@mkdir -p $(dir $@) "$(PGO_TRACE_PROFDIR)"
	tools/atomic_link.sh "$@" -- $(CC) $(NATIVE_TRACE_CFLAGS) $(C54X_INC) $(PGO_TRACE_FLAGS) $(PGO_TRACE_OBJS) $(LINK_NET_LIBS) $(NATIVE_TIMELINE_LDFLAGS)

$(PGO_GUI_GEN_BIN): FORCE $(PGO_GUI_OBJS) $(PGO_GUI_SRCS) $(LINK_NET_DEPS)
	@mkdir -p $(dir $@) "$(PGO_GUI_PROFDIR)"
	tools/atomic_link.sh "$@" -- $(CC) $(NATIVE_TRACE_CFLAGS) $(C54X_INC) -DDCT3_SDL $(SDL_CFLAGS) $(PGO_GUI_FLAGS) $(PGO_GUI_OBJS) $(MU4_GUI_FLAGS) $(SDL_LIBS) $(LINK_NET_LIBS) $(NATIVE_TIMELINE_LDFLAGS)

$(PGO_GUI_USE_BIN): FORCE $(PGO_GUI_OBJS) $(PGO_GUI_SRCS) $(LINK_NET_DEPS)
	@mkdir -p $(dir $@) "$(PGO_GUI_PROFDIR)"
	tools/atomic_link.sh "$@" -- $(CC) $(NATIVE_TRACE_CFLAGS) $(C54X_INC) -DDCT3_SDL $(SDL_CFLAGS) $(PGO_GUI_FLAGS) $(PGO_GUI_OBJS) $(MU4_GUI_FLAGS) $(SDL_LIBS) $(LINK_NET_LIBS) $(NATIVE_TIMELINE_LDFLAGS)

$(PGO_TRACE_OBJDIR)/%.o: %.c | $(LINK_NET_DEPS)
	@mkdir -p $(dir $@) "$(PGO_TRACE_PROFDIR)"
	$(CC) $(NATIVE_TRACE_CFLAGS) $(C54X_INC) $(PGO_TRACE_FLAGS) -c $< -o $@

# All use-mode compiles need the merged profile before they can start.
.SECONDEXPANSION:
$(PGO_GUI_OBJDIR)/%.o: %.c $(NATIVE_PLATFORM_HEADERS) $$(if $$(filter use,$$(PGO_MODE)),$$(PGO_GUI_PROFILE)) | $(LINK_NET_DEPS)
	@mkdir -p $(dir $@) "$(PGO_GUI_PROFDIR)"
	$(CC) $(NATIVE_TRACE_CFLAGS) $(C54X_INC) -DDCT3_SDL $(SDL_CFLAGS) $(PGO_GUI_FLAGS) $(PGO_GUI_OBJECT_FLAGS) $(MU4_GUI_FLAGS) -c $< -o $@

# Force each PGO object to follow the mode selected by pgo-*-gen/use.  The normal
# pattern rules above remain untouched, so ordinary builds never gain profiling.
$(PGO_TRACE_OBJS): FORCE
$(PGO_GUI_OBJS): FORCE

# --- Native SDL2 GUI overlay (compile-gated) ------------------------------------
# SAME source set as the headless boot_trace PLUS tools/gui_sdl.c, compiled with
# -DDCT3_SDL so the gui.h overlay is live (the headless target above is built WITHOUT
# -DDCT3_SDL and links no SDL — it must still build on an SDL-less box). All SDL code
# lives in tools/gui_sdl.c; the shared core/mad2/harness/models are reused verbatim.
GUI_BIN     := build/dct3_boot_trace_gui
GUI_COMPILER_STAMP := $(GUI_BIN).compiler
$(GUI_BIN): | $(PCM_RESAMPLE_BIN)
SDL_CFLAGS  := $(shell sdl2-config --cflags)
# gui_sdl.c owns the optional FFT/spectrum view and uses libm (cos, sin,
# log10). Keep the math dependency with the common SDL link bundle so the
# developer GUI, PGO GUI, and 3310 release GUI all resolve it consistently.
SDL_LIBS    := $(shell sdl2-config --libs) -lm
gui: $(GUI_BIN)

# A compiler change invalidates the binary even when the sources are unchanged.
$(GUI_COMPILER_STAMP): export GUI_COMPILER_COMMAND := $(GUI_CC)
$(GUI_COMPILER_STAMP): FORCE
	@mkdir -p "$(@D)"
	@set -e; stamp=$$(mktemp "$@.XXXXXX"); trap 'rm -f -- "$$stamp"' EXIT; \
	  { printf '%s\n' "$$GUI_COMPILER_COMMAND"; $(GUI_CC) --version; } > "$$stamp"; \
	  if ! cmp -s "$$stamp" "$@"; then mv -f -- "$$stamp" "$@"; fi

# Paired A5/0 MT call, MO call, MO SMS and MT SMS on both keypad families.
.PHONY: native-four-leg-test
native-four-leg-test: gui
	@out=$$(mktemp -d "$(CURDIR)/build/native-four-leg.XXXXXXXX") && \
	python3 tools/guards/check_native_four_leg.py --binary "$(GUI_BIN)" --out "$$out"
# The GUI links the same in-process software SIM as the headless boot trace.
# This target compiles all sources in one link, without per-object .d files.
# Include source headers so device-layout edits cannot leave a stale GUI.
$(GUI_BIN): $(GUI_COMPILER_STAMP) Makefile mk/components/native.mk mk/native_platform.mk $(GUI_SRCS) $(APP_HDRS) $(NAT_FRONTEND_HEADERS) $(NATIVE_PLATFORM_HEADERS) tools/gui_audio_timeline.h tools/gui_audio_playback.h tools/gui_audio_meter.h tools/gui_mic.h tools/gui_key_record.h $(LINK_NET_DEPS)
	@mkdir -p build
	tools/atomic_link.sh "$@" -- $(GUI_CC) $(NATIVE_TRACE_CFLAGS) $(C54X_INC) -DDCT3_SDL $(SDL_CFLAGS) $(MU4_GUI_FLAGS) $(GUI_SRCS) $(SDL_LIBS) $(LINK_NET_LIBS) $(NATIVE_TIMELINE_LDFLAGS)

# Offline beta GUI. DCT3_MODEL_3310_ONLY keeps the
# registry at one model. The shared EXT-UI device needs the 5510 board
# constants, as in the single-model Android build. DCT3_RELEASE limits
# runner settings to the allowlist and disables the flash cable.
GUIREL_BIN   := build/dct3-emu
GUIREL_MODELS := $(filter-out %/profile.c,$(MODEL_SRCS)) \
    src/models/3310/profile.c src/models/5510/profile.c
GUIREL_SRCS  := $(filter-out $(NME3_HW_SRCS),$(NATIVE_RUNNER_SRCS)) $(GUIREL_MODELS) \
    $(filter-out tools/gui_audio_timeline.c,$(NAT_GUI_FRONTEND))
# DCT3_ATTRIB → appended to the SDL window title (attribution on the shared build).
# GUIREL_SCRUB → -g0 drops debug info and -ffile-prefix-map rewrites the source paths
# baked into __FILE__ strings (assert/error text), so the shared binary carries no
# checkout build path. Override the attribution:  make gui-release DCT3_ATTRIB='...'
DCT3_ATTRIB   ?= By Dan Richardson <djrichardson747@gmail.com>
GUIREL_SCRUB  := -g0 -ffile-prefix-map=$(CURDIR)=dct3-emu -ffile-prefix-map=$(HOME)=~
gui-release: $(GUIREL_BIN)
$(GUIREL_BIN): Makefile mk/components/native.mk mk/native_platform.mk $(GUIREL_SRCS) $(APP_HDRS) $(NAT_FRONTEND_HEADERS) $(NATIVE_PLATFORM_HEADERS) tools/gui_key_record.h tools/gui_audio_playback.h tools/gui_audio_meter.h tools/gui_mic.h
	@mkdir -p build
	tools/atomic_link.sh "$@" -- $(CC) $(NATIVE_BASE_CFLAGS) $(GUIREL_SCRUB) $(C54X_INC) -DDCT3_SDL -DDCT3_MODEL_3310_ONLY -DDCT3_RELEASE \
	      '-DDCT3_ATTRIB="$(DCT3_ATTRIB)"'  \
	      $(SDL_CFLAGS) $(GUIREL_SRCS) $(SDL_LIBS)
	@echo "  [gui-release] $(GUIREL_BIN) — 3310-only, offline, restricted settings, path-scrubbed"

# --- .deb installer for the beta GUI --------------------------------------------
# Assembles a Debian package around the gui-release binary + wrapper + desktop entry
# + README. No firmware is bundled (copyrighted). Uses dpkg-deb --root-owner-group so
# no fakeroot/root is needed. Override version/maintainer:  make deb DEB_VERSION=1.1.0
DEB_VERSION    ?= 1.0.0
DEB_ARCH       ?= $(shell dpkg --print-architecture 2>/dev/null || echo amd64)
DEB_MAINTAINER ?= Dan Richardson <djrichardson747@gmail.com>
DEB_PKG        := build/dct3-emu_$(DEB_VERSION)_$(DEB_ARCH).deb
DEB_ROOT       := build/debpkg
deb: $(GUIREL_BIN)
	@echo "  [deb] staging $(DEB_ROOT)"
	@rm -rf $(DEB_ROOT)
	@install -Dm0755 $(GUIREL_BIN)                 $(DEB_ROOT)/usr/lib/dct3-emu/dct3-emu
	@install -d $(DEB_ROOT)/usr/lib/dct3-emu/web/shells/3310
	@install -m0644 web/shells/3310/body.png web/shells/3310/legends.png web/shells/3310/glass.png $(DEB_ROOT)/usr/lib/dct3-emu/web/shells/3310/
	@strip --strip-unneeded $(DEB_ROOT)/usr/lib/dct3-emu/dct3-emu 2>/dev/null || true
	@install -Dm0755 packaging/deb/wrapper.sh       $(DEB_ROOT)/usr/bin/dct3-emu
	@install -Dm0644 packaging/deb/dct3-emu.desktop $(DEB_ROOT)/usr/share/applications/dct3-emu.desktop
	@install -Dm0644 /dev/null                      $(DEB_ROOT)/usr/share/doc/dct3-emu/README.md
	@install -Dm0644 /dev/null                      $(DEB_ROOT)/usr/share/doc/dct3-emu/copyright
	@install -Dm0644 packaging/deb/README.md  $(DEB_ROOT)/usr/share/doc/dct3-emu/README.md
	@install -Dm0644 packaging/deb/copyright  $(DEB_ROOT)/usr/share/doc/dct3-emu/copyright
	@ISIZE=$$(du -k -s $(DEB_ROOT)/usr | cut -f1); \
	  mkdir -p $(DEB_ROOT)/DEBIAN; \
	  sed -e 's/@VERSION@/$(DEB_VERSION)/' -e 's/@ARCH@/$(DEB_ARCH)/' \
	      -e 's|@MAINTAINER@|$(DEB_MAINTAINER)|' -e "s/@ISIZE@/$$ISIZE/" \
	      packaging/deb/control.in > $(DEB_ROOT)/DEBIAN/control
	@dpkg-deb --root-owner-group --build $(DEB_ROOT) $(DEB_PKG)
	@echo "  [deb] built $(DEB_PKG)"
	@dpkg-deb --info $(DEB_PKG) | sed -n '1,4p;/Depends/p;/Description/p'

# --- Standalone firmware disassembler (native): ./build/disfw <flash> <addr> [n] [arm]
DISFW_BIN  := build/disfw
DISFW_SRCS := tools/disfw.c src/core/dct3_core.c src/core/dct3_debug_stub.c $(CORE_SRCS)
disfw: $(DISFW_BIN)
$(DISFW_BIN): $(DISFW_SRCS) src/models/mcu_id.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(DISFW_SRCS) -o $@

# --- Real-SIM bridge bring-up CLI (native): ./build/simprobe <dev> <cmd>
# Host-side ISO-7816 T=0 driver over POSIX serial (termios); talks to the ESP32
# thin SIM reader in esp32/simbridge/. Pure serial I/O — does NOT link the
# emulator core or mad2, so it can never affect `make test`. See
# docs/sim-bridge-protocol.md.
SIMPROBE_BIN := build/simprobe
simprobe: $(SIMPROBE_BIN)
$(SIMPROBE_BIN): tools/simprobe.c tools/sim_bridge.c tools/sim_bridge.h
	@mkdir -p build
	$(CC) -std=c99 -O2 -Wall -Wextra tools/simprobe.c tools/sim_bridge.c -o $@

# Firmware inventory for the web UI's left column: scans firmware/ + flash/,
# parses each dump's filename, symlinks them under web/fw/, and writes
# web/firmware-manifest.json. Both outputs are gitignored (copyrighted dumps).
# Regenerated on every `make serve` so newly-dropped firmware shows up.
fw-manifest:
	@node tools/gen_fw_manifest.mjs

# The firmware inventory links local backups under web/fw/. Keep both
# servers on loopback. The static build omits the optional WAP gateway.
serve: all fw-manifest
	@echo "Serving on http://localhost:8000  (Ctrl-C to stop)"
ifneq ($(wildcard tools/webserve.mjs),)
	@node tools/webserve.mjs 8000 127.0.0.1
else
	@python3 -m http.server 8000 --bind 127.0.0.1 --directory "$(OUT_DIR)"
endif

clean:
	rm -f $(APP_OBJS) $(CORE_OBJS) $(OUT_JS) $(OUT_DIR)/dct3.wasm $(OUT_DIR)/dct3.wasm.map $(OUT_DIR)/dct3.data
	rm -f $(OUT_DIR)/asset-manifest.json $(OUT_DIR)/dct3.*.wasm $(OUT_DIR)/dct3.*.js $(OUT_DIR)/dct3.*.data $(OUT_DIR)/main.*.js $(OUT_DIR)/sim-cards.*.js
	rm -f $(foreach name,port peer ui,$(OUT_DIR)/irda-$(name).????????????.js)
	rm -f $(OUT_DIR)/firmware-manifest.json
	rm -rf $(OUT_DIR)/fw build

# One architecture preflight per make process, including parallel and direct
# binary targets. Order-only edges do not force relinks. Guard scripts and
# recursive makes check independently so every entry remains fail-closed.
all check-core test trace gui gui-release webtest guard guard-full: | archcheck
$(WASM_OBJS) $(OUT_JS) $(TEST_TARGETS) $(TEST_EXTRA_TARGETS) \
    $(COSIM_LIVE_PEER_MO_PRELUDE_UA_STUB_OBJ) $(TRACE_BIN) $(GUI_BIN) $(GUIREL_BIN) \
    $(PGO_TRACE_OBJS) $(PGO_GUI_OBJS) \
    $(PGO_TRACE_GEN_BIN) $(PGO_TRACE_USE_BIN) $(PGO_GUI_GEN_BIN) $(PGO_GUI_USE_BIN) \
    $(DISFW_BIN) $(EEPROM_TOOL_BIN) $(SIMPROBE_BIN) \
    dsp-frame-test: | archcheck

# Finite UNFAITHFULL descriptor-input controller: pure, no core/native IO.
build/dct3_test_dsp54_descriptor_oracle: tests/test_dsp54_descriptor_oracle.c $(DSP_C54X_DIR)/dsp54_descriptor_oracle.c $(C54X_ORACLE_HEADERS) | archcheck
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_dsp54_descriptor_oracle.c $(DSP_C54X_DIR)/dsp54_descriptor_oracle.c -o $@

$(TEST_BRIDGE_CONTRACTS_BIN) $(TEST_SNAPSHOT_SECTIONS_BIN): $(C54X_ORACLE_HEADERS)

# Offline reference input fixture; no emulator/receiver state is linked.
build/gsm_iq_fixture_export: tools/gsm_iq_fixture_export.c src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_dl.h src/gsm/l1/gsm_gmsk.c src/gsm/l1/gsm_gmsk.h | archcheck
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tools/gsm_iq_fixture_export.c src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_gmsk.c -o $@

# Keep the published executable runnable while a replacement is linked.
$(TRACE_BIN) $(GUI_BIN) $(GUIREL_BIN) $(PGO_TRACE_GEN_BIN) $(PGO_TRACE_USE_BIN) \
    $(PGO_GUI_GEN_BIN) $(PGO_GUI_USE_BIN): tools/atomic_link.sh

.PHONY: atomic-link-test
atomic-link-test: tools/atomic_link.sh tests/test_atomic_link.py
	@python3 tests/test_atomic_link.py

test: atomic-link-test

# Run after the test prerequisites (including GUI determinism captures) finish.
.PHONY: gui-key-event-test
gui-key-event-test: $(GUI_BIN) tests/test_gui_key_event_delivery.py tests/fixtures/gui_key_event_batch.c gui-sim-test
	@python3 tests/test_gui_key_event_delivery.py --gui "$(GUI_BIN)" --cc "$(CC)"

.PHONY: gui-sim-test
gui-sim-test: $(GUI_BIN) build/sim_card tests/test_gui_sim_picker.py tests/fixtures/gui_sim_picker.c
	@python3 tests/test_gui_sim_picker.py --gui "$(GUI_BIN)" --cc "$(CC)"

# Real storage subprocess + authenticated relay integration (no RF/private state).

# Typed live SMS channels, monotonic validity and independent reliable stream.
build/dct3_test_gsm_link_sms_port: tests/test_gsm_link_sms_port.c src/gsm/bts/gsm_link_sms_port.c src/gsm/bts/gsm_link_sms_port.h src/gsm/bts/gsm_link_endpoint.c src/gsm/bts/gsm_link_endpoint.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -pthread $(filter %.c,$^) -o $@
build/dct3_test_gsm_link_sms_budget: tests/test_gsm_link_sms_budget.c src/net/gsm_link_sms_budget.c src/net/gsm_link_sms_budget.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$^) -o $@
GSM_LINK_AGENT_SMS_TEST := $(filter-out tests/test_gsm_link_agent.c,$(GSM_LINK_AGENT_TEST)) tests/test_gsm_link_agent_sms.c
build/dct3_test_gsm_link_agent_sms: $(GSM_LINK_AGENT_SMS_TEST) $(LINK_NET_DEPS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -Ithird_party/jsmn $(LINK_CRYPTO_INC) $(filter %.c,$(GSM_LINK_AGENT_SMS_TEST)) -o $@ $(LINK_CRYPTO_LIBS)
gsm-link-sms-port-test: build/dct3_test_gsm_link_sms_port
	build/dct3_test_gsm_link_sms_port
gsm-link-sms-budget-test: build/dct3_test_gsm_link_sms_budget
	build/dct3_test_gsm_link_sms_budget
gsm-link-agent-sms-test: build/dct3_test_gsm_link_agent_sms
	build/dct3_test_gsm_link_agent_sms
.PHONY: gsm-link-sms-port-test gsm-link-sms-budget-test gsm-link-agent-sms-test
test: gsm-link-sms-port-test gsm-link-sms-budget-test gsm-link-agent-sms-test

GSM_LINK_SMS_CLIENT_TEST := $(filter-out tests/test_gsm_link_agent.c,$(GSM_LINK_AGENT_TEST)) tests/test_gsm_link_sms_client.c $(LINK_SMS_CLIENT_COMMON)
build/dct3_test_gsm_link_sms_client: $(GSM_LINK_SMS_CLIENT_TEST) tests/link_test_tmpdir.h $(LINK_NET_DEPS) tools/gsm_link_sms_journal.py tools/gsm_link_storage_worker.py
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -Ithird_party/jsmn $(LINK_CRYPTO_INC) $(filter %.c,$(GSM_LINK_SMS_CLIENT_TEST)) -o $@ $(LINK_CRYPTO_LIBS)
gsm-link-sms-client-test: build/dct3_test_gsm_link_sms_client
	build/dct3_test_gsm_link_sms_client
.PHONY: gsm-link-sms-client-test
test: gsm-link-sms-client-test

# Fast harness safety/oracle checks; real firmware acceptance is an explicit run.
.PHONY: link-sms-acceptance-test
link-sms-acceptance-test: build/sim_card tools/link_sms_acceptance.py tools/link_sms_acceptance_support.py tools/link_sms_fixtures.py tests/test_link_sms_acceptance.py tools/link_sms_voice_recovery.py tools/link_sms_voice_coexistence.py tests/test_link_sms_voice_recovery.py
	@python3 tests/test_link_sms_acceptance.py
	@python3 tests/test_link_sms_voice_recovery.py
test: link-sms-acceptance-test

# Automated SMS second party shares the production worker/client stack.
GSM_LINK_SMS_PEER_SRCS := $(filter-out tools/gsm_link_peer.c,$(GSM_LINK_PEER_SRCS)) tools/gsm_link_sms_peer.c src/gsm/l3/gsm_sms.c src/gsm/l3/gsm_sms.h src/gsm/l3/gsm_sms_rp_result.c src/gsm/l3/gsm_sms_status_report.c
build/dct3_link_sms_peer: $(GSM_LINK_SMS_PEER_SRCS) $(LINK_NET_DEPS) tools/gsm_link_storage_worker.py tools/gsm_link_sms_journal.py | archcheck
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -pthread -Ithird_party/jsmn -Ithird_party/quicly/include -Ithird_party/picotls/include -Ithird_party/klib $(LINK_CRYPTO_INC) $(filter %.c,$(GSM_LINK_SMS_PEER_SRCS)) -o $@ $(LINK_NET_LIBS)




# Generic self-hosted enrollment; no cloud account or firmware service needed.

.PHONY:  link-acceptance-config-test generated-audio-test
generated-audio-test:
	@python3 -m unittest discover -s tests -p test_generated_audio.py
link-acceptance-config-test:
	@python3 -m unittest discover -s tests -p test_link_acceptance_config.py
test:  link-acceptance-config-test generated-audio-test

.PHONY: quic-address-format-test
quic-address-format-test:
	@python3 -m unittest discover -s tests -p test_quic_address_format.py
test: quic-address-format-test

# Read-only metadata for the PGO selector; $(info) avoids shell-expanding flags.
.PHONY: native-crypto-info
native-crypto-info:
	$(info mode=$(NATIVE_OPENSSL_MODE))
	$(info include=$(NATIVE_OPENSSL_INCLUDE_ROOT))
	$(info library=$(NATIVE_OPENSSL_LIBRARY_ROOT))
	@:
