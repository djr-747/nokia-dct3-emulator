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

# Toolchain scratch (cc/ld @files, LTO objects, mktemp defaults) honors
# $TMPDIR. The surrounding tmpfs is quota-capped and flakes big links with
# EDQUOT/ENOSPC, so every build below runs with TMPDIR in repo tmp/ (roomy,
# gitignored). Production code does not read TMPDIR (DEBT-DIAG-001), so this
# changes only where the toolchain parks temp files.
export TMPDIR ?= $(CURDIR)/tmp
$(shell mkdir -p $(CURDIR)/tmp)

CORE_INC := -Ithird_party/mgba-arm/include
APP_INC  := -Isrc $(CORE_INC)
DEFS     := -DENABLE_DEBUGGERS          # compile in the vendored disassembler

# Real C54x interpreter and device bridge shared by native and opt-in web builds.
C54X_DIR  := third_party/c54x
C54X_IRQ_CONTRACT_HDR := $(C54X_DIR)/calypso_c54x_irq_contract.h
DSP_C54X_DIR := src/dsp/c54x
C54X_IRQ_TRACE_SRC := $(C54X_DIR)/calypso_c54x_irq_trace.c
C54X_COREPCWHEN_DIAG_SRC := $(C54X_DIR)/calypso_c54x_corepcwhen_diag.c
C54X_IRQ_CONTRACT_SRC := $(C54X_DIR)/calypso_c54x_irq_contract.c
C54X_CORE_SUPPORT_SRCS := $(C54X_IRQ_TRACE_SRC) $(C54X_COREPCWHEN_DIAG_SRC) $(C54X_IRQ_CONTRACT_SRC) $(C54X_DIR)/calypso_c54x_jit.c $(C54X_DIR)/calypso_c54x_native.c $(C54X_DIR)/calypso_c54x_native_x64.c
C54X_DIAGNOSTIC_COMPAT_SRCS := $(DSP_C54X_DIR)/dsp54_diag_tx_ram_oracle.c
C54X_POINTER_OBSERVER_SRC := src/dsp/c54x/dsp54_core_pointer_observer.c
C54X_BRIDGE_DIAG_SRCS := $(DSP_C54X_DIR)/dsp54_bridge_diag.c $(C54X_POINTER_OBSERVER_SRC)
C54X_BRIDGE_REQUESTS_SRC := $(DSP_C54X_DIR)/dsp54_bridge_requests.c
C54X_CODED_XCCH_TX_SRC := $(DSP_C54X_DIR)/dsp54_coded_xcch_tx.c
C54X_PRODUCTION_RF_SRCS := $(C54X_CODED_XCCH_TX_SRC)
C54X_PRODUCTION_RF_HEADERS := $(DSP_C54X_DIR)/dsp54_coded_xcch_tx.h
C54X_RX_CONJUGATION_SRC := $(DSP_C54X_DIR)/dsp54_diag_rx_conjugation.c
C54X_TX_RAM_ORACLE_OBSERVER_SRC := src/harness/diagnostics/dsp54_tx_ram_oracle_observer.c
C54X_ORACLE_SRCS := $(C54X_RX_CONJUGATION_SRC) $(C54X_TX_RAM_ORACLE_OBSERVER_SRC) src/harness/diagnostics/dsp54_rx_conjugation_control.c $(DSP_C54X_DIR)/dsp54_descriptor_oracle.c $(DSP_C54X_DIR)/dsp54_descriptor_oracle_bridge.c src/harness/diagnostics/dsp54_descriptor_oracle.c
C54X_ORACLE_HEADERS := src/dsp/host/dsp54_tx_ram_oracle_observer.h src/dsp/host/dsp54_rx_conjugation_control.h $(DSP_C54X_DIR)/dsp54_diag_rx_conjugation.h $(DSP_C54X_DIR)/dsp54_descriptor_oracle.h $(DSP_C54X_DIR)/dsp54_rom6_request_symbols.h src/dsp/host/dsp54_descriptor_oracle.h
C54X_BRIDGE_TICK_PA09_SRCS := \
	$(DSP_C54X_DIR)/dsp54_bridge_tick_rf_producer.c \
	$(DSP_C54X_DIR)/dsp54_bridge_tick_pa09_trace.c \
	$(DSP_C54X_DIR)/dsp54_bridge_tick_pa09_window.c \
	$(DSP_C54X_DIR)/dsp54_bridge_tick_pa09_capture.c \
	$(DSP_C54X_DIR)/dsp54_bridge_tick_pa09_recover.c \
	$(DSP_C54X_DIR)/dsp54_bridge_tick_pa09_live_edge.c \
	$(DSP_C54X_DIR)/dsp54_bridge_tick_pa09_service.c
C54X_BRIDGE_SUPPORT_SRCS := $(C54X_BRIDGE_DIAG_SRCS) $(C54X_BRIDGE_REQUESTS_SRC) $(C54X_PRODUCTION_RF_SRCS) $(C54X_ORACLE_SRCS) $(C54X_BRIDGE_TICK_PA09_SRCS)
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
C54X_TRACE_EDGE_SRCS += src/harness/diagnostics/dsp54_rf_schedule_trace.c
C54X_TRACE_EDGE_SRCS += src/harness/diagnostics/dsp54_rf_counter_trace.c
C54X_AUX_SRCS := $(DSP_C54X_DIR)/dsp54_rssi_sweep_trace.c $(DSP_C54X_DIR)/dsp54_pay5110.c $(DSP_C54X_DIR)/dsp54_rf_refill_trace.c $(DSP_C54X_DIR)/dsp54_voice_trace.c $(DSP_C54X_DIR)/dsp54_bridge_port_trace.c $(DSP_C54X_DIR)/dsp54_rf_signal_join_bridge.c src/harness/diagnostics/dsp54_fcch_signal_observer.c src/harness/diagnostics/dsp54_rf_signal_join.c $(DSP_C54X_DIR)/dsp54_rf_schedule_trace.c $(C54X_TRACE_EDGE_SRCS)
C54X_RF_MONITOR_SRCS := $(DSP_C54X_DIR)/dsp54_rf_monitor_bridge.c
C54X_RF_MONITOR_SUPPORT := $(C54X_RF_MONITOR_SRCS) $(DSP_C54X_DIR)/dsp54_rf_monitor_bridge.h
C54X_TX_MONITOR_SRCS := $(DSP_C54X_DIR)/dsp54_bridge_tx_monitor.c
C54X_TX_MONITOR_SUPPORT := $(C54X_TX_MONITOR_SRCS) $(DSP_C54X_DIR)/dsp54_bridge_tx_monitor.h
C54X_SYNC_PROBE_SRC := $(DSP_C54X_DIR)/dsp54_sync_probe.c
C54X_SYNC_PROBE_HOST_SRC := src/harness/diagnostics/dsp54_sync_probe.c
C54X_DIAG_SUPPORT_SRCS := $(C54X_AUX_SRCS) $(C54X_SYNC_PROBE_SRC) $(C54X_SYNC_PROBE_HOST_SRC)
C54X_SRCS := $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c $(DSP_C54X_DIR)/dct3_dsp54.c $(DSP_C54X_DIR)/dsp54_hpi_observer.c $(DSP_C54X_DIR)/dsp54_drom_loader.c $(C54X_BRIDGE_SUPPORT_SRCS) $(C54X_AUX_SRCS) $(DSP_C54X_DIR)/dsp54_bridge_ctsi.c $(DSP_C54X_DIR)/dsp54_ctsi_p0f.c $(DSP_C54X_DIR)/dsp54_bridge_tick.c $(C54X_SYNC_PROBE_SRC) $(DSP_C54X_DIR)/dsp54_bridge_cobba.c $(DSP_C54X_DIR)/dsp54_bridge_ports.c $(C54X_RF_MONITOR_SRCS) $(C54X_TX_MONITOR_SRCS) $(DSP_C54X_DIR)/dsp54_bridge_image.c $(DSP_C54X_DIR)/dsp54_bridge_startup_diag.c $(DSP_C54X_DIR)/dsp54_bridge_lifecycle.c $(DSP_C54X_DIR)/dsp54_bridge_hpi.c $(DSP_C54X_DIR)/dsp54_rf_synth.c $(DSP_C54X_DIR)/dsp54_bridge_synth.c $(DSP_C54X_DIR)/dsp54_bridge_timed_output.c $(DSP_C54X_DIR)/dsp54_bridge_txlanes.c $(DSP_C54X_DIR)/mad2_dsp_c54x.c $(DSP_C54X_DIR)/tick_pump.c
C54X_SRCS += $(C54X_RF_EDGE_SRCS)
C54X_SRCS += $(C54X_A5_P0F_CONTRACT_SRC)
C54X_RF_COUNTER_SRCS := $(DSP_C54X_DIR)/dsp54_rf_counter.c $(DSP_C54X_DIR)/dsp54_bridge_rf_counter.c
C54X_SRCS += $(C54X_RF_COUNTER_SRCS)
C54X_SLOTTIMER_SRC := $(DSP_C54X_DIR)/dsp54_bridge_slottimer.c
C54X_MDISND_INJECT_SRC := $(DSP_C54X_DIR)/dsp54_mdisnd_inject.c
C54X_SRCS += $(C54X_SLOTTIMER_SRC) $(C54X_MDISND_INJECT_SRC)
C54X_BRIDGE_SNAPSHOT_SRC := $(DSP_C54X_DIR)/dsp54_bridge_snapshot.c
DSP54_BRIDGE_CONTRACT_TEST_SRCS := \
	tests/test_dsp54_bridge_descriptor_oracle.c \
	tests/test_dsp54_bridge_rom6_output.c \
	tests/test_dsp54_bridge_rom6_request.c \
	tests/test_dsp54_bridge_synth_p0f.c \
	tests/test_dsp54_bridge_synth_decode.c
C54X_SRCS += $(C54X_BRIDGE_SNAPSHOT_SRC)
C54X_SRCS += $(DSP_C54X_DIR)/dsp54_bridge_reset.c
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
C54X_INC  := -I$(C54X_DIR) -I$(C54X_DIR)/inc -I$(DSP_C54X_DIR) $(C54X_DIAG_DEFS)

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
    src/harness/provenance/provenance.c \
    src/harness/mixed_chain_runner.c \
    src/harness/provenance/replay_runner.c \
    src/dsp/c54x/dct3_dsp54.c \
    src/dsp/c54x/dsp54_hpi_observer.c \
    src/dsp/c54x/dsp54_drom_loader.c \
    src/dsp/c54x/dsp54_bridge_snapshot.c \
    src/dsp/c54x/dsp54_bridge_cobba.c \
    src/dsp/c54x/dsp54_bridge_ctsi.c \
    src/dsp/c54x/dsp54_ctsi_p0f.c \
    src/dsp/c54x/dsp54_rf_refill_trace.c \
    src/dsp/c54x/dsp54_voice_trace.c \
    src/dsp/c54x/dsp54_bridge_port_trace.c \
    src/dsp/c54x/dsp54_rf_signal_join_bridge.c \
    src/harness/diagnostics/dsp54_fcch_signal_observer.c \
    src/dsp/c54x/dsp54_bridge_slottimer.c \
    src/dsp/c54x/dsp54_mdisnd_inject.c \
    src/dsp/c54x/dsp54_bridge_diag.c \
    src/dsp/c54x/dsp54_coded_xcch_tx.c \
    src/dsp/c54x/dsp54_diag_rx_conjugation.c \
    src/harness/diagnostics/dsp54_rx_conjugation_control.c \
    src/harness/diagnostics/dsp54_tx_ram_oracle_observer.c \
    src/dsp/c54x/dsp54_core_pointer_observer.c \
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
    src/harness/diagnostics/dsp54_rf_schedule_trace.c \
    src/harness/diagnostics/dsp54_descriptor_oracle.c \
    src/dsp/c54x/dsp54_rf_counter.c \
    src/dsp/c54x/dsp54_bridge_rf_counter.c \
    src/dsp/c54x/dsp54_bridge_requests.c \
    src/dsp/c54x/dsp54_descriptor_oracle.c \
    src/dsp/c54x/dsp54_descriptor_oracle_bridge.c \
    src/dsp/c54x/dsp54_bridge_timed_output.c \
    src/dsp/c54x/dsp54_sync_probe.c \
    src/dsp/c54x/dsp54_rssi_sweep_trace.c \
    src/dsp/c54x/dsp54_pay5110.c \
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
    src/dsp/c54x/dsp54_bridge_tick.c \
    $(C54X_BRIDGE_TICK_PA09_SRCS) \
    src/dsp/c54x/dsp54_bridge_txlanes.c \
    src/dsp/c54x/mad2_dsp_c54x.c \
    src/dsp/c54x/stubs.c \
    src/dsp/c54x/tick_pump.c \
    src/dsp/c54x/dsp54_tape.c
NATIVE_ONLY_SRCS += src/dsp/c54x/dsp54_bridge_reset.c
# Internet-handset link wire codec: native-only (worker + tests), never in the web bundle.
NATIVE_ONLY_SRCS += src/net/gsm_link_wire.c src/net/gsm_link_wire_sms.c
NATIVE_ONLY_SRCS += src/net/gsm_link_agent.c src/net/gsm_link_agent_stream.c src/net/gsm_link_agent_sms.c
NATIVE_ONLY_SRCS += src/net/gsm_link_crypto.c src/net/gsm_link_sms_budget.c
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
ifeq ($(WEB_COSIM),1)
WEB_COSIM_DIR := cosim
ifeq ($(WEB_THREADS),1)
WEB_COSIM_DIR := cosim-threaded
WEB_THREAD_FLAGS := -pthread
endif
OBJDIR := build/web-$(WEB_COSIM_DIR)/obj
APP_SRCS := $(sort $(APP_SRCS) $(C54X_SRCS))
APP_INC += $(C54X_INC) -DDCT3_WEB_COSIM=1
endif
APP_OBJS  := $(patsubst %.c,$(OBJDIR)/%.o,$(APP_SRCS))
# Explicit native composition (refactor Phase 3): same components as the web
# manifest, minus src/web. Drift-checked like the web list.
include mk/components/native.mk
NAT_FRONTEND_HEADERS += $(DSP_C54X_DIR)/dsp54_bridge_rf_edge.h \
    $(DSP_C54X_DIR)/dsp54_machine_stamp.h src/gsm/bts/gsm_bts_ports.h \
    $(C54X_RF_SCHEDULE_TRACE_SUPPORT)
NAT_FRONTEND_HEADERS += src/harness/diagnostics/dsp54_a5_p0f_contract.h $(C54X_ORACLE_HEADERS)
RF_CAPTURE_GEOMETRY_HEADERS := $(DSP_C54X_DIR)/dsp54_rf_edge_contract.h src/gsm/radio/clocks.h
NAT_FRONTEND_HEADERS += $(RF_CAPTURE_GEOMETRY_HEADERS)
include mk/components/gsm_tests.mk
_NAT_GLOB := $(sort $(shell find src/mad2 src/models src/services src/harness src/core src/gsm src/hw src/machine src/host src/dsp/hle src/dsp/mdi src/hw/mbus src/hw/keypad src/hw/flash src/hw/display src/hw/ccont -name '*.c' 2>/dev/null))
ifneq ($(sort $(NAT_ALL)),$(_NAT_GLOB))
$(error NAT_ALL drifted from src globs — update mk/components/native.mk; diff: $(filter-out $(sort $(NAT_ALL)),$(_NAT_GLOB)) missing from manifest / $(filter-out $(_NAT_GLOB),$(sort $(NAT_ALL))) removed from tree)
endif
APP_HDRS  := $(shell find src -name '*.h' 2>/dev/null)
APP_HDRS += third_party/mgba-arm/include/mgba/internal/arm/arm.h third_party/mgba-arm/include/mgba/internal/arm/isa-inlines.h
APP_HDRS += $(C54X_IRQ_CONTRACT_HDR) $(C54X_DIR)/calypso_c54x_inspect.h $(C54X_DIR)/calypso_c54x.h $(C54X_DIR)/calypso_c54x_program_map.h
APP_HDRS += $(C54X_DIR)/calypso_c54x_alu.h
APP_HDRS += $(C54X_DIR)/calypso_c54x_jit.h $(C54X_DIR)/calypso_c54x_native.h $(C54X_DIR)/calypso_c54x_native_guard.h $(C54X_DIR)/calypso_c54x_records.h
C54X_DISPATCH_INCLUDES := $(C54X_DIR)/calypso_c54x_dispatch_table.inc $(C54X_DIR)/calypso_c54x_dispatch_handlers.inc
APP_HDRS += $(C54X_DISPATCH_INCLUDES)
NAT_FRONTEND_HEADERS += $(C54X_IRQ_CONTRACT_HDR) $(C54X_DISPATCH_INCLUDES)
NAT_FRONTEND_HEADERS += $(C54X_DIR)/calypso_c54x_alu.h
CORE_SRCS := $(shell find third_party/mgba-arm/src -name '*.c' 2>/dev/null)
CORE_OBJS := $(patsubst %.c,$(OBJDIR)/%.o,$(CORE_SRCS))

# swSIM software-SIM sources — shared by the native trace/gui targets AND the wasm/web
# build (see the SWSIM sections below for the wiring rationale). Defined up here, ABOVE
# the $(OUT_JS) rule, so SWSIM_WASM_OBJS is non-empty when that rule's prerequisites are
# expanded (make expands prereqs when the rule is read). net.c (socket transport) excluded.
SWSIM_INC       := -Ithird_party/swicc/include -Ithird_party/swicc/src -Ithird_party/swsim/include
SWSIM_SRCS      := $(filter-out third_party/swicc/src/net.c,$(wildcard third_party/swicc/src/*.c) $(wildcard third_party/swicc/src/fs/*.c) $(wildcard third_party/swicc/src/dbg/*.c)) $(wildcard third_party/swsim/src/*.c) third_party/swsim/sim_swsim.c
SWSIM_WASM_OBJS := $(patsubst %.c,$(OBJDIR)/%.o,$(SWSIM_SRCS))

# The header-dependency rule below is the FIRST explicit rule in the file, which
# would silently become make's default goal ("make" = build one .o, not the wasm
# the header comment promises). Pin the documented default.
.DEFAULT_GOAL := all

# Header dependency via compiler depfiles (refactor Phase 3): each wasm object
# records its own .h closure (-MMD -MP in the %.o rules below); make includes
# them here. This replaces the old every-object-depends-on-every-header rule,
# so a struct change rebuilds only its real dependents. (Caught by `make webtest`.)
WASM_OBJS := $(APP_OBJS) $(CORE_OBJS) $(SWSIM_WASM_OBJS)
WASM_DEPS := $(WASM_OBJS:.o=.d)
-include $(WASM_DEPS)

OUT_DIR := web
ifeq ($(WEB_COSIM),1)
OUT_DIR := web/$(WEB_COSIM_DIR)
endif
OUT_JS  := $(OUT_DIR)/dct3.js

CFLAGS      := -std=gnu11 -O2 -flto -Wall -Wextra $(APP_INC) $(SWSIM_INC) $(DEFS) -DSWSIM_BUILD   # -DSWSIM_BUILD: activate the hw/sim/sim.c swSIM intercept in the wasm build (web default SIM)
CORE_CFLAGS := -std=c99 -O2 -flto -Wall $(CORE_INC) $(DEFS)   # -O2 (was -Os): faster ARM core

# C functions exposed to JS: boot + run loop + framebuffer + keypad.
EXPORTS := _malloc,_free,_dct3_version,_dct3_web_setenv,_dct3_web_boot,_dct3_web_run,_dct3_web_run_cycles,_dct3_web_cycles,_dct3_web_fb,_dct3_web_step,_dct3_web_powered_off,_dct3_web_reset_request,_dct3_web_reset_last_reason,_dct3_web_reset_total,_dct3_web_reset_recovered,_dct3_web_reset_count,_dct3_web_reset_last_pc,_dct3_web_reset_last_cpsr,_dct3_web_warm_reset,_dct3_web_reg,_dct3_web_lcd_writes,_dct3_web_lcd_mode,_dct3_web_leds,_dct3_web_led_rgb,_dct3_web_buzzer_on,_dct3_web_buzzer_div,_dct3_web_buzzer_vol,_dct3_web_buzzer_chirp,_dct3_web_pcm_read,_dct3_web_pcm_ptr,_dct3_web_pcm_rate,_dct3_web_tone_hz,_dct3_web_tone_hz2,_dct3_web_tone_amp,_dct3_web_vibra_on,_dct3_web_set_battery,_dct3_web_get_battery,_dct3_web_set_charger,_dct3_web_get_charger,_dct3_web_set_sim,_dct3_web_get_sim,_dct3_web_sim_apdus,_dct3_web_incoming_call,_dct3_web_incoming_sms,_dct3_web_set_sim_pin_enabled,_dct3_web_set_sim_pin,_dct3_web_set_sim_puk,_dct3_web_sim_pin_state,_dct3_web_ccont_mask,_dct3_web_ccont_lines,_dct3_web_rtc_now,_dct3_web_rtc_min_edges,_dct3_web_rtc_writes,_dct3_web_rtc_raw,_dct3_web_rtc_wr_pc,_dct3_web_getstr_on,_dct3_web_getstr_dump,_dct3_web_key,_dct3_web_key_logical,_dct3_web_key_logical_raw,_dct3_web_power,_dct3_web_pc,_dct3_web_t0_ticks,_dct3_web_t1_edges,_dct3_web_fiq8_ticks,_dct3_web_t0_counter,_dct3_web_t1_counter,_dct3_web_fiqs,_dct3_web_irqs,_dct3_web_ram,_dct3_web_kbd,_dct3_web_key_raw,_dct3_web_dbg_watch,_dct3_web_dbg_count,_dct3_web_set_key_hold,_dct3_web_get_key_hold,_dct3_web_msglog_pc,_dct3_web_msglog_buf,_dct3_web_msglog_size,_dct3_web_msglog_w,_dct3_web_ram_ptr,_dct3_web_msglog_lrbuf,_dct3_web_stub_add,_dct3_web_stub_clear,_dct3_web_stub_hits,_dct3_web_wrwatch_on,_dct3_web_wrwatch_npc,_dct3_web_wrwatch_pc,_dct3_web_wrwatch_net,_dct3_web_wrwatch_cnt,_dct3_web_wrwatch_lr,_dct3_web_wrwatch_szn,_dct3_web_wrwatch_sz,_dct3_web_wrwatch_sza,_dct3_web_wrwatch_szf,_dct3_web_acall_window,_dct3_web_acall_n,_dct3_web_acall_lr,_dct3_web_acall_cnt,_dct3_web_acall_egsz,_dct3_web_call,_dct3_web_call_count,_dct3_web_call_result,_dct3_web_seccode_reset,_dct3_web_regspike,_dct3_web_regspike_count,_dct3_web_cap_set,_dct3_web_cap_val,_dct3_web_cap_hits,_dct3_web_ccw,_dct3_web_difftrace,_dct3_web_sendlog_on,_dct3_web_sendlog_w,_dct3_web_sendlog_at,_dct3_web_sendlog_lr,_dct3_web_eeprom_off,_dct3_web_eeprom_size,_dct3_web_eeprom_writes,_dct3_web_i2c_eeprom_ptr,_dct3_web_i2c_eeprom_size,_dct3_web_i2c_eeprom_writes,_dct3_web_sim_writes,_dct3_web_sim_snapshot,_dct3_web_sim_snapshot_len,_dct3_web_sim_restore,_dct3_web_sim_write_ef,_dct3_web_reprovision,_dct3_web_reprovision_state,_dct3_web_reprovision_status,_dct3_web_reprovision_progress,_dct3_web_has_identity,_dct3_web_flash_cmds,_dct3_web_flash_programs,_dct3_web_flash_last_addr,_dct3_web_model,_dct3_web_flash_hi,_dct3_web_lcd_w,_dct3_web_lcd_h,_dct3_web_lcd_banks,_dct3_web_kp_family,_dct3_web_pcring_crashed,_dct3_web_pcring_w,_dct3_web_pcring_n,_dct3_web_pcring_at,_dct3_web_pcring_cpsr,_dct3_web_set_recover,_dct3_web_get_recover,_dct3_web_set_wdt_service,_dct3_web_get_wdt_service,_dct3_web_wdt_inhibited,_dct3_web_set_reboot_early,_dct3_web_get_reboot_early,_dct3_web_postmortem_buf,_dct3_web_postmortem_len,_dct3_web_assert_count,_dct3_web_heap_fail_count,_dct3_web_heap_fail_lr,_dct3_web_leak_on,_dct3_web_heapcurve_on,_dct3_web_heap_used,_dct3_web_leak_count,_dct3_web_leak_dump,_dct3_web_leak_buf,_dct3_web_leak_len,_dct3_web_heapcurve_count,_dct3_web_heapcurve_step,_dct3_web_heapcurve_used,_dct3_web_trace_on,_dct3_web_trace_count,_dct3_web_trace_cyc,_dct3_web_trace_step,_dct3_web_trace_pc,_dct3_web_trace_cpsr,_dct3_web_trace_fiq,_dct3_web_trace_irq,_dct3_web_branch_on,_dct3_web_branch_arm,_dct3_web_branch_count,_dct3_web_branch_pc,_dct3_web_branch_target,_dct3_web_branch_lr,_dct3_web_branch_sp,_dct3_web_branch_step,_dct3_web_branch_type,_dct3_web_branch_depth,_dct3_web_branch_cpsr_mode,_dct3_web_branch_r0,_dct3_web_branch_r1,_dct3_web_branch_r4,_dct3_web_branch_r9,_dct3_web_irq_mask,_dct3_web_fiq_mask,_dct3_web_irq_pending,_dct3_web_fiq_pending
EXPORTS := $(EXPORTS),_dct3_web_set_headset,_dct3_web_get_headset
EXPORTS := $(EXPORTS),_dct3_web_extui_traf_on,_dct3_web_extui_traf_w,_dct3_web_extui_traf_at

# Flash image preloaded into MEMFS at /fw.fls (fetched at runtime as web/dct3.data).
# Factory-reset v5.79: clean defaults, no carrier customisations, neutral
# starting state for first-time visitors. Override on the command line if
# you want a different baseline: `make web WEB_FW="firmware/3310/NHM-5/v5.79/Factory Reset 3310 NR1 v5.79.fls"`.
WEB_FW ?=

LDFLAGS := -O2 -flto --no-entry \
           -sWASM=1 -sMODULARIZE=1 -sEXPORT_NAME=DCT3Module \
           -sALLOW_MEMORY_GROWTH=1 \
           -sEXPORTED_FUNCTIONS=$(EXPORTS) \
           -sEXPORTED_RUNTIME_METHODS=ccall,cwrap,HEAPU8,HEAP16,HEAPU32,FS

# swSIM card fixture, preloaded into MEMFS at the shim's default fopen path so the
# browser (no host FS) resolves third_party/swsim/gsm.json. Preloaded (not embedded)
# because this emcc makes --preload/--embed mutually exclusive and the firmware already
# uses --preload-file; both land in web/dct3.data.
ifneq ($(filter 1,$(WEB_COSIM))$(strip $(WEB_FW)),)
SWSIM_PRELOAD := --preload-file "third_party/swsim/gsm.json@/third_party/swsim/gsm.json"
else
SWSIM_PRELOAD := --embed-file "third_party/swsim/gsm.json@/third_party/swsim/gsm.json"
endif

.PHONY: all serve clean check-core test threaded-frontier-test webtest sizecheck archcheck archcheck-test trace gui gui-release deb disfw simprobe fw-manifest nse1-capture-test gsm-mt-sms-test gsm-mt-sms-adapter-test gsm-mo-sms-test gsm-mo-sms-adapter-test gsm-sms-loopback-test gsm-mixed-chain-test registration-observer-test registration-sources-test registration-bts-observer-test registration-bts-trace-test registration-setup-test gsm-live-peer-audio-test gsm-live-peer-pcm-test gui-key-record-test cosim-live-peer-actions-test cosim-live-peer-mo-prelude-test cosim-rf-monitor-test cosim-gui-rf-test cosim-rf-spectrum-test cosim-monitor-determinism-test swsim-update-observer-test gsm-radio-fcch-detector-test cobba-rf-fcch-test cobba-rf-sch-test cobba-laurent-roundtrip-test dsp54-fcch-signal-observer-test dsp54-rf-signal-join-test cobba-rf-phase-contract-test pgo-trace-gen pgo-trace-use pgo-gui-gen pgo-gui-use pgo-trace-check pgo-gui-check pgo-check pgo-clean FORCE
.PHONY: swsim-fs-fallback-test
MANIFEST := $(OUT_DIR)/asset-manifest.json

all: $(MANIFEST)

.PHONY: web-cosim web-cosim-threaded
web-cosim-threaded:
	$(MAKE) WEB_COSIM=1 WEB_THREADS=1 all

web-cosim:
	$(MAKE) WEB_COSIM=1 all

ifeq ($(WEB_COSIM),1)
WEB_DSP_IMAGES := $(foreach rom,rom4 rom6,$(addprefix firmware/dsp/$(rom)/,program.be16 drom.txt))
SWSIM_PRELOAD += $(foreach image,$(WEB_DSP_IMAGES),--preload-file $(image)@/$(image))
WEB_CALL_FIXTURE := tests/fixtures/gsm-fr-audio/fish.fr
SWSIM_PRELOAD += --preload-file $(WEB_CALL_FIXTURE)@/$(WEB_CALL_FIXTURE)
LDFLAGS += -sSTACK_SIZE=1MB
ifeq ($(WEB_THREADS),1)
CFLAGS += $(WEB_THREAD_FLAGS)
CORE_CFLAGS += $(WEB_THREAD_FLAGS)
LDFLAGS += $(WEB_THREAD_FLAGS) -sPTHREAD_POOL_SIZE=1 -sINITIAL_MEMORY=96MB
endif
endif

# Bring-your-own firmware: preload it into MEMFS at /fw.fls only if present.
# No firmware committed to this repo — without one, the module builds firmware-free
# and the page loads a flash image the user supplies (drop it in as web/dct3.data,
# or via the UI). See README "Firmware — bring your own".
$(OUT_JS): $(APP_OBJS) $(CORE_OBJS) $(SWSIM_WASM_OBJS) $(WEB_DSP_IMAGES) $(WEB_CALL_FIXTURE)
	@mkdir -p $(dir $@)
	@if [ -f "$(WEB_FW)" ]; then \
	  echo "[web] preloading firmware: $(WEB_FW)"; \
	  $(EMCC) $(LDFLAGS) --preload-file "$(WEB_FW)@/fw.fls" $(SWSIM_PRELOAD) $(APP_OBJS) $(CORE_OBJS) $(SWSIM_WASM_OBJS) -o $(OUT_JS); \
	else \
	  echo "[web] no firmware at '$(WEB_FW)' — building firmware-free module (supply web/dct3.data yourself)"; \
	  $(EMCC) $(LDFLAGS) $(SWSIM_PRELOAD) $(APP_OBJS) $(CORE_OBJS) $(SWSIM_WASM_OBJS) -o $(OUT_JS); \
	fi

# Content-address the immutable web assets (hashed filenames + no-store manifest)
# so the browser can never serve a stale core. Re-runs when the wasm, the UI
# harness, or the loader change. See tools/web_fingerprint.mjs.
$(MANIFEST): $(OUT_JS) web/main.js web/index.html tools/web_fingerprint.mjs
	@node tools/web_fingerprint.mjs $(OUT_DIR)

$(OBJDIR)/src/%.o: src/%.c
	@mkdir -p $(dir $@)
	$(EMCC) $(CFLAGS) -MMD -MP -MF "$(@:.o=.d)" -c $< -o $@

$(OBJDIR)/third_party/c54x/%.o: third_party/c54x/%.c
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
TEST_CFLAGS := -std=gnu99 -O1 -g -Wall $(APP_INC) -Itools $(DEFS)   # -Itools: mad2.c SIM-bridge include (native only)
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
TEST_MAD2_BIN := build/dct3_test_mad2
TEST_FLASH_TIME_BIN := build/dct3_test_flash_time
TEST_FLASH_FETCH_BIN := build/dct3_test_flash_fetch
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
TEST_DSP54_RF_SIGNAL_JOIN_BIN := build/dct3_test_dsp54_rf_signal_join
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
TEST_SWSIM_UPDATE_OBSERVER_BIN := build/dct3_test_swsim_update_observer
TEST_SWSIM_FS_FALLBACK_BIN := build/dct3_test_swsim_fs_fallback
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

swsim-update-observer-test: $(TEST_SWSIM_UPDATE_OBSERVER_BIN)
	@./$(TEST_SWSIM_UPDATE_OBSERVER_BIN)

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

dsp54-rf-signal-join-test: $(TEST_DSP54_RF_SIGNAL_JOIN_BIN)
	@./$(TEST_DSP54_RF_SIGNAL_JOIN_BIN)

cobba-rf-phase-contract-test: $(TEST_COBBA_RF_PHASE_CONTRACT_BIN)
	@./$(TEST_COBBA_RF_PHASE_CONTRACT_BIN)

swsim-fs-fallback-test: $(TEST_SWSIM_FS_FALLBACK_BIN)
	@./$(TEST_SWSIM_FS_FALLBACK_BIN)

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

$(TEST_COSIM_LIVE_PEER_ACTIONS_BIN): $(COSIM_LIVE_PEER_ACTIONS_TEST) tests/test_cosim_live_peer_audio.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -Ithird_party/c54x -ffunction-sections -fdata-sections $(filter %.c,$(COSIM_LIVE_PEER_ACTIONS_TEST)) -Wl,--gc-sections -o $@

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

$(TEST_SWSIM_UPDATE_OBSERVER_BIN): tests/test_swsim_update_observer.c third_party/swsim/include/sim_swsim.h $(SWSIM_SRCS)
	@mkdir -p build
	$(CC) -std=gnu11 -O1 -g -Wall $(SWSIM_INC) tests/test_swsim_update_observer.c $(SWSIM_SRCS) -o $@

$(TEST_SWSIM_FS_FALLBACK_BIN): tests/test_swsim_fs_fallback.c third_party/swsim/include/sim_swsim.h $(SWSIM_SRCS)
	@mkdir -p build
	$(CC) -std=gnu11 -O1 -g -Wall $(SWSIM_INC) tests/test_swsim_fs_fallback.c $(SWSIM_SRCS) -o $@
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
TEST_COBBA_SDCCH_DL_BIN := build/dct3_test_cobba_sdcch_dl
TEST_COBBA_FACCH_DL_SERVE_BIN := build/dct3_test_cobba_facch_dl_serve
TEST_COBBA_TCHFILL_SERVE_BIN := build/dct3_test_cobba_tchfill_serve
TEST_COBBA_TCH_SYNC_INHERIT_BIN := build/dct3_test_cobba_tch_sync_inherit
TEST_COBBA_TCH_RETUNE_READ_BIN := build/dct3_test_cobba_tch_retune_read
TEST_COBBA_TCH_SACCH_SERVE_BIN := build/dct3_test_cobba_tch_sacch_serve
TEST_BTS_OWNERSHIP_BIN := build/dct3_test_bts_config_ownership
TEST_C54X_RF_BIN := build/dct3_test_c54x_rf_transport
TEST_BRIDGE_CONTRACTS_BIN := build/dct3_test_dsp54_bridge_contracts
$(TEST_BRIDGE_CONTRACTS_BIN): tests/test_dsp54_codec_audio.h src/hw/cobba/cobba_audio.h
$(TEST_BRIDGE_CONTRACTS_BIN): C54X_BRIDGE_SUPPORT_SRCS += $(DSP_C54X_DIR)/dsp54_bridge_reset.c
$(TEST_BRIDGE_CONTRACTS_BIN): $(DSP_C54X_DIR)/dsp54_bridge_reset.c
TEST_DSP54_POINTER_OBSERVER_BIN := build/dct3_test_dsp54_pointer_observer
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

$(TEST_A5_P0F_CONTRACT_BIN): tests/test_dsp54_a5_p0f_contract.c $(C54X_A5_P0F_CONTRACT_SUPPORT)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -Isrc -I$(DSP_C54X_DIR) tests/test_dsp54_a5_p0f_contract.c $(C54X_A5_P0F_CONTRACT_SRC) -o $@

$(TEST_DSP54_DIAG_EDGE_IO_BIN): tests/test_dsp54_diag_edge_io.c src/harness/diagnostics/dsp54_diag_edge_io.c src/harness/diagnostics/dsp54_diag_edge_io.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -ffunction-sections -fdata-sections -Isrc -I$(C54X_DIR) \
		tests/test_dsp54_diag_edge_io.c src/harness/diagnostics/dsp54_diag_edge_io.c \
		-Wl,--gc-sections -o $@

TEST_DSP54_POINTER_OBSERVER_SRCS := tests/test_dsp54_pointer_observer.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c $(C54X_BRIDGE_DIAG_SRCS)
$(TEST_DSP54_POINTER_OBSERVER_BIN): $(TEST_DSP54_POINTER_OBSERVER_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS -ffunction-sections -fdata-sections $(C54X_INC) -Isrc -Itools -I$(C54X_DIR) $(TEST_DSP54_POINTER_OBSERVER_SRCS) -Wl,--gc-sections -o $@

TEST_ROM4_ALLRSSI_BIN := build/dct3_test_rom4_allrssi
TEST_DSP_BACKEND_SELECT_BIN := build/dct3_test_dsp_backend_select
TEST_DSP_DROM_SELECT_BIN := build/dct3_test_dsp_drom_select
TEST_DSP_IMAGE_SELECT_BIN := build/dct3_test_dsp_image_select
TEST_DSP_IMAGE_CATALOG_BIN := build/dct3_test_dsp_image_catalog
TEST_DSP54_RF_SYNTH_ROUTE_BIN := build/dct3_test_dsp54_rf_synth_route
TEST_DSP_MDI_TRACE_BIN := build/dct3_test_dsp_mdi_trace
TEST_DSP54_IDLE_TRACE_BIN := build/dct3_test_dsp54_idle_trace
TEST_DSP54_HPI_TRACE_BIN := build/dct3_test_dsp54_hpi_trace
TEST_DSP54_UPLOAD_TRACE_BIN := build/dct3_test_dsp54_upload_trace
TEST_DSP54_RESET_TRACE_BIN := build/dct3_test_dsp54_reset_trace
TEST_DSP54_LIFECYCLE_TRACE_BIN := build/dct3_test_dsp54_lifecycle_trace
TEST_DSP54_SYNTH_TRACE_BIN := build/dct3_test_dsp54_synth_trace
TEST_DSP54_RF_SCHEDULE_TRACE_BIN := build/dct3_test_dsp54_rf_schedule_trace
TEST_ROM6_CSD_TRACE_BIN := build/dct3_test_rom6_csd_trace
TEST_DSP54_HPI_REPORT_TRACE_BIN := build/dct3_test_dsp54_hpi_report_trace
TEST_MO_TCH_DIAG_BIN := build/dct3_test_mo_tch_diag
TEST_NATIVE_OP02_PARSE_BIN := build/dct3_test_native_op02_parse
TEST_COSIM_IDLE_HB_BIN := build/dct3_test_cosim_idle_hb
TEST_CTSI_SLOTTIMER_BIN := build/dct3_test_ctsi_slottimer
TEST_DSP54_TX_RAM_ORACLE_BIN := build/dct3_test_dsp54_diag_tx_ram_oracle
TEST_DSP54_RX_CONJUGATION_BIN := build/dct3_test_dsp54_diag_rx_conjugation
TEST_DSP54_RF_COUNTER_BIN := build/dct3_test_dsp54_rf_counter
TEST_DSP54_TIMED_OUTPUT_BIN := build/dct3_test_dsp54_timed_output
TEST_DSP_OVLY_WINDOW_BIN := build/dct3_test_dsp_ovly_window
TEST_C54X_LOCKSTEP_BIN := build/dct3_test_c54x_lockstep
TEST_C54X_JIT_CACHE_BIN := build/dct3_test_c54x_jit_cache
TEST_C54X_JIT_GATE_BIN := build/dct3_test_c54x_jit_gate
TEST_C54X_JIT_RUN_BIN := build/dct3_test_c54x_jit_run
TEST_C54X_PORT_HOOKS_BIN := build/dct3_test_c54x_port_hooks
TEST_DSP_FRETE_BIN := build/dct3_test_dsp_frete
TEST_DSP_FAROPS_BIN := build/dct3_test_dsp_farops
TEST_DSP_IRQ_XPC_BIN := build/dct3_test_dsp_irq_xpc
TEST_DSP_EDXX_RESERVED_BIN := build/dct3_test_dsp_edxx_reserved
TEST_DSP_RCD_BIO_BIN := build/dct3_test_dsp_rcd_bio
TEST_DSP_COND_AND_BIN := build/dct3_test_dsp_cond_and
TEST_DSP_C542_MIRROR_BIN := build/dct3_test_dsp_c542_mirror
TEST_DSP_PROGRAM_PAGE1_BIN := build/dct3_test_dsp_program_page1
TEST_DSP_IMAGE_PAGE1_BIN := build/dct3_test_dsp_image_page1
TEST_RACH_RETRIGGER_BIN := build/dct3_test_rach_retrigger_gate
TEST_DSP_SUB_HIGH_CARRY_BIN := build/dct3_test_dsp_sub_high_carry
TEST_DSP_BOOTCOPY_BIN := build/dct3_test_dsp_bootcopy
TEST_DSP_FRAMEHALT_BIN := build/dct3_test_dsp_framehalt
TEST_DSP_FRAMEHALT_LEAN_BIN := build/dct3_test_dsp_framehalt_lean
TEST_DSP_L3PLANT_BIN := build/dct3_test_dsp_l3plant
TEST_DSP_L3PLANT_LEAN_BIN := build/dct3_test_dsp_l3plant_lean
TEST_DSP_OVLY0BUS_BIN := build/dct3_test_dsp_ovly0bus
TEST_DSP_OVLY0BUS_LEAN_BIN := build/dct3_test_dsp_ovly0bus_lean
TEST_DSP_PROGWRITE_BIN := build/dct3_test_dsp_progwrite
TEST_DSP_PROGWRITE_LEAN_BIN := build/dct3_test_dsp_progwrite_lean
TEST_DSP_HPI_CONFLICT_BIN := build/dct3_test_dsp_hpi_conflict
TEST_DSP_HPI_CONFLICT_LEAN_BIN := build/dct3_test_dsp_hpi_conflict_lean
TEST_DSP_HPI_OBSERVE_BIN := build/dct3_test_dsp_hpi_observe
TEST_DSP_HPI_OBSERVE_LEAN_BIN := build/dct3_test_dsp_hpi_observe_lean
TEST_DSP_SMEAR_BIN := build/dct3_test_dsp_smear
TEST_DSP_SMEAR_LEAN_BIN := build/dct3_test_dsp_smear_lean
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
TEST_BOOT_TRACE_CONFIG_BIN := build/dct3_test_boot_trace_config
TEST_LINK_BOOTSTRAP_BIN := build/dct3_test_gsm_link_bootstrap
TEST_OBSERVATION_BIN := build/dct3_test_observation
TEST_DSP_TRANSPORT_BIN := build/dct3_test_dsp_transport
TEST_DSP_DOMAIN_WORKER_BIN := build/dct3_test_dsp_domain_worker
TEST_2100_KEYPAD_MATRIX_BIN := build/dct3_test_2100_keypad_matrix
TEST_KEYPAD_BOOT_HOLD_BIN := build/dct3_test_keypad_boot_hold
TEST_3610_MEMMAP_BIN := build/dct3_test_3610_memmap
DBGCON_BIN := build/dct3_dbgcon_selftest

TEST_TARGETS :=  $(TEST_BIN) $(TEST_WR_BIN) $(TEST_MAD2_BIN) $(TEST_MDI_BIN) $(TEST_MDI_GSM_STATE_BIN) $(TEST_MDI_QUEUE_BIN) $(TEST_GSM_DL_BIN) $(TEST_GSM_GMSK_BIN) $(TEST_GSM_RACH_BIN) $(TEST_GSM_AGCH_BIN) $(TEST_GSM_UL_BIN) $(TEST_GSM_UA_BIN) $(TEST_GSM_CLOCKS_BIN) $(TEST_GSM_BTS_BIN) $(TEST_GSM_BTS_SI_BIN) $(TEST_GSM_BTS_AIR_BIN) $(TEST_GSM_BTS_CLOCK_BIN) $(TEST_GSM_BTS_HLE_BIN) $(TEST_GSM_CALL_BIN) $(TEST_GSM_MT_CALL_BIN) $(TEST_GSM_CALL_ADAPTER_BIN) $(TEST_GSM_CALL_P1_RETRY_BIN) $(TEST_GSM_LIVE_PEER_AUDIO_BIN) $(TEST_GSM_LINK_PORTS_BIN) $(TEST_GSM_LIVE_PEER_PCM_BIN) $(TEST_GUI_KEY_RECORD_BIN) $(TEST_COSIM_LIVE_PEER_ACTIONS_BIN) $(TEST_COSIM_LIVE_PEER_MO_PRELUDE_BIN) $(TEST_GSM_LIVE_PEER_LINK_MT_BIN) $(TEST_COSIM_RF_MONITOR_BIN) $(TEST_COSIM_GUI_RF_BIN) $(TEST_COSIM_RF_SPECTRUM_BIN) cosim-monitor-determinism-test $(TEST_GSM_MO_CALL_BIN) $(TEST_GSM_MO_CALL_ADAPTER_BIN) $(TEST_GSM_LINK_WIRE_BIN) $(TEST_GSM_LINK_AGENT_BIN)    $(TEST_GSM_LINK_QUIC_BIN) $(TEST_GSM_LINK_WORKER_BIN)  $(TEST_GSM_SMS_BIN) $(TEST_GSM_MT_SMS_BIN) $(TEST_GSM_MT_SMS_ADAPTER_BIN) $(TEST_GSM_MO_SMS_BIN) $(TEST_GSM_MO_SMS_ADAPTER_BIN) $(TEST_GSM_SMS_LOOPBACK_BIN) $(TEST_GSM_MM_BIN) $(TEST_GSM_MIXED_CHAIN_BIN) $(TEST_SWSIM_UPDATE_OBSERVER_BIN) $(TEST_NATIVE_D2M_BIN) $(TEST_NATIVE_D2M_ADAPTER_BIN) $(TEST_NSE1_CAPTURE_BIN) $(TEST_COBBA_RACH_BIN) $(TEST_COBBA_P1_DONE_BIN) $(TEST_COBBA_TX_BIN) $(TEST_COBBA_UA_BIN) $(TEST_COBBA_TARGET_ARM_BIN) $(TEST_COBBA_CAPTURE_POISON_BIN) $(TEST_COBBA_FACCH_DL_TARGET_ERA_BIN) $(TEST_COBBA_FCCH_FRAMING_BIN) $(TEST_COBBA_HOLD_SCH_DECODE_BIN) $(TEST_COBBA_BCCH_CATCHUP_BIN) $(TEST_COBBA_MO_DISC_BIN) $(TEST_COBBA_MO_DISC_LATE_BIN) $(TEST_COBBA_MO_DISC_DEFERRED_BIN) $(TEST_COBBA_CONTRACT_BIN) $(TEST_COBBA_RF_FCCH_BIN) $(TEST_COBBA_SDCCH_DL_BIN) $(TEST_COBBA_FACCH_DL_SERVE_BIN) $(TEST_COBBA_TCHFILL_SERVE_BIN) $(TEST_COBBA_TCH_SYNC_INHERIT_BIN) $(TEST_COBBA_TCH_RETUNE_READ_BIN) $(TEST_COBBA_TCH_SACCH_SERVE_BIN) $(TEST_BTS_OWNERSHIP_BIN) $(TEST_C54X_RF_BIN) $(TEST_DSP54_RF_SIGNAL_JOIN_BIN) $(TEST_COBBA_RF_PHASE_CONTRACT_BIN) $(TEST_BRIDGE_CONTRACTS_BIN) $(TEST_DSP54_POINTER_OBSERVER_BIN) $(TEST_ROM4_ALLRSSI_BIN) $(TEST_DSP_BACKEND_SELECT_BIN) $(TEST_DSP_DROM_SELECT_BIN) $(TEST_DSP_IMAGE_SELECT_BIN) $(TEST_CTSI_SLOTTIMER_BIN) $(TEST_RACH_RETRIGGER_BIN) $(TEST_DSP_OVLY_WINDOW_BIN) $(TEST_DSP_FRETE_BIN) $(TEST_DSP_FAROPS_BIN) $(TEST_DSP_IRQ_XPC_BIN) $(TEST_DSP_EDXX_RESERVED_BIN) $(TEST_DSP_RCD_BIO_BIN) $(TEST_DSP_COND_AND_BIN) $(TEST_DSP_C542_MIRROR_BIN) $(TEST_DSP_SUB_HIGH_CARRY_BIN) $(TEST_DSP_BOOTCOPY_BIN) $(TEST_DSP_FRAMEHALT_BIN) $(TEST_DSP_FRAMEHALT_LEAN_BIN) $(TEST_DSP_L3PLANT_BIN) $(TEST_DSP_L3PLANT_LEAN_BIN) $(TEST_DSP_OVLY0BUS_BIN) $(TEST_DSP_OVLY0BUS_LEAN_BIN) $(TEST_DSP_PROGWRITE_BIN) $(TEST_DSP_PROGWRITE_LEAN_BIN) $(TEST_DSP_HPI_CONFLICT_BIN) $(TEST_DSP_HPI_CONFLICT_LEAN_BIN) $(TEST_DSP_HPI_OBSERVE_BIN) $(TEST_DSP_HPI_OBSERVE_LEAN_BIN) $(TEST_DSP_SMEAR_BIN) $(TEST_DSP_SMEAR_LEAN_BIN) $(TEST_POSTMORTEM_BIN) $(TEST_SNAPSHOT_SECTIONS_BIN) $(TEST_SIMLOCK_PROVISION_BIN) $(TEST_ROM6_IDENTITY_BIN) $(TEST_ROM6_MANIFEST_BIN) $(TEST_BOOT_TRACE_CONFIG_BIN) $(TEST_LINK_BOOTSTRAP_BIN) $(TEST_OBSERVATION_BIN) $(TEST_DSP_TRANSPORT_BIN) $(TEST_DSP_DOMAIN_WORKER_BIN) $(TEST_PCM_LOOPBACK_BIN) $(TEST_PCM_INPUT_BIN) $(TEST_RF_INTERFERENCE_BIN) $(TEST_5510_DIGIT_BRIDGE_BIN) $(TEST_5510_SOFTKEY_WEDGE_BIN) $(TEST_5510_COMMS_LIVENESS_BIN) $(DBGCON_BIN) $(TEST_DSP54_TIMED_OUTPUT_BIN) $(TEST_DSP54_RX_CONJUGATION_BIN)
TEST_TARGETS += $(TEST_ROM6_IDENTITY_PROFILES_BIN) $(TEST_2100_KEYPAD_MATRIX_BIN) $(TEST_KEYPAD_BOOT_HOLD_BIN) $(TEST_3610_MEMMAP_BIN) $(TEST_SWSIM_FS_FALLBACK_BIN)
TEST_TARGETS += $(TEST_MACHINE_WARM_RESET_BIN)
TEST_TARGETS += $(TEST_COBBA_RF_SCH_BIN)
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
TEST_TARGETS += $(TEST_FLASH_TIME_BIN)
TEST_TARGETS += $(TEST_FLASH_FETCH_BIN)
TEST_TARGETS += $(TEST_FLASH_LOCK_BIN)
TEST_TARGETS += $(TEST_FLASH_SHARP_BIN)
test: $(TEST_TARGETS)
test: $(TEST_C54X_LOCKSTEP_BIN) $(TEST_C54X_JIT_CACHE_BIN) $(TEST_C54X_JIT_GATE_BIN) $(TEST_C54X_JIT_RUN_BIN)
TEST_EXTRA_TARGETS := $(TEST_DSP_IMAGE_CATALOG_BIN) $(TEST_DSP_MDI_TRACE_BIN) $(TEST_DSP54_IDLE_TRACE_BIN) $(TEST_DSP54_HPI_TRACE_BIN) $(TEST_DSP54_UPLOAD_TRACE_BIN) $(TEST_DSP54_RESET_TRACE_BIN) $(TEST_DSP54_LIFECYCLE_TRACE_BIN) $(TEST_DSP54_SYNTH_TRACE_BIN) $(TEST_DSP54_RF_SCHEDULE_TRACE_BIN) $(TEST_ROM6_CSD_TRACE_BIN) $(TEST_DSP54_HPI_REPORT_TRACE_BIN) $(TEST_MO_TCH_DIAG_BIN) $(TEST_NATIVE_OP02_PARSE_BIN) $(TEST_COSIM_IDLE_HB_BIN) $(TEST_DSP54_RF_SYNTH_ROUTE_BIN) $(TEST_C54X_PORT_HOOKS_BIN)
test: $(TEST_EXTRA_TARGETS)
test: $(TEST_DSP_PROGRAM_PAGE1_BIN)
test: $(TEST_DSP_IMAGE_PAGE1_BIN)
test: registration-setup-test
test: threaded-frontier-test
test: cap-test
test: $(TEST_A5_P0F_CONTRACT_BIN)
test: $(TEST_DSP54_RF_COUNTER_BIN) $(TEST_DSP54_TX_RAM_ORACLE_BIN) $(TEST_DSP54_RX_CONJUGATION_BIN)
	@./$(TEST_BIN)
	@./$(TEST_A5_P0F_CONTRACT_BIN)
	@./$(TEST_DSP54_DIAG_EDGE_IO_BIN)
	@./$(TEST_WR_BIN)
	@./$(TEST_MAD2_BIN)
	@./$(TEST_FLASH_TIME_BIN)
	@./$(TEST_FLASH_FETCH_BIN)
	@./$(TEST_FLASH_LOCK_BIN)
	@./$(TEST_FLASH_SHARP_BIN)
	@./$(TEST_MACHINE_WARM_RESET_BIN)
	@./$(TEST_DSP_BACKEND_SELECT_BIN)
	@./$(TEST_DSP_DROM_SELECT_BIN)
	@./$(TEST_DSP_IMAGE_SELECT_BIN)
	@./$(TEST_DSP_IMAGE_CATALOG_BIN)
	@./$(TEST_DSP_MDI_TRACE_BIN)
	@./$(TEST_DSP54_IDLE_TRACE_BIN)
	@./$(TEST_DSP54_HPI_TRACE_BIN)
	@./$(TEST_DSP54_UPLOAD_TRACE_BIN)
	@./$(TEST_DSP54_RESET_TRACE_BIN)
	@./$(TEST_DSP54_LIFECYCLE_TRACE_BIN)
	@./$(TEST_DSP54_SYNTH_TRACE_BIN)
	@./$(TEST_DSP54_RF_SCHEDULE_TRACE_BIN)
	@./$(TEST_ROM6_CSD_TRACE_BIN)
	@./$(TEST_DSP54_HPI_REPORT_TRACE_BIN)
	@./$(TEST_MO_TCH_DIAG_BIN)
	@./$(TEST_NATIVE_OP02_PARSE_BIN)
	@./$(TEST_COSIM_IDLE_HB_BIN)
	@./$(TEST_DSP54_RF_SYNTH_ROUTE_BIN)
	@./$(TEST_CTSI_SLOTTIMER_BIN)
	@CTSI_SLOTTIMER_KNOBOFF=1 DSP54_CTSI_P0E_PERIODIC=0 ./$(TEST_CTSI_SLOTTIMER_BIN)
	@./$(TEST_RACH_RETRIGGER_BIN)
	@./$(TEST_DSP54_RF_COUNTER_BIN)
	@./$(TEST_DSP54_TX_RAM_ORACLE_BIN)
	@./$(TEST_DSP54_RX_CONJUGATION_BIN)
	@./$(TEST_DSP54_TIMED_OUTPUT_BIN)
	@./$(TEST_DSP_OVLY_WINDOW_BIN)
	@./$(TEST_C54X_LOCKSTEP_BIN)
	@./$(TEST_C54X_JIT_CACHE_BIN)
	@./$(TEST_C54X_JIT_GATE_BIN)
	@JIT_GATE_CASE=fbwatch CALYPSO_FBWATCH=1 ./$(TEST_C54X_JIT_GATE_BIN)
	@JIT_GATE_CASE=orphan CALYPSO_ORPHAN=1 ./$(TEST_C54X_JIT_GATE_BIN)
	@JIT_GATE_CASE=framehalt DSP54_FRAMEHALT=1 ./$(TEST_C54X_JIT_GATE_BIN)
	@./$(TEST_C54X_JIT_RUN_BIN)
	@./build/dct3_test_c54x_native
	@./build/dct3_test_c54x_jit_admission
	@./$(TEST_C54X_PORT_HOOKS_BIN)
	@./$(TEST_DSP_FRETE_BIN)
	@./$(TEST_DSP_FAROPS_BIN)
	@./$(TEST_DSP_IRQ_XPC_BIN)
	@./$(TEST_DSP_EDXX_RESERVED_BIN)
	@./$(TEST_DSP_RCD_BIO_BIN)
	@./$(TEST_DSP_COND_AND_BIN)
	@./$(TEST_DSP_C542_MIRROR_BIN)
	@./$(TEST_DSP_PROGRAM_PAGE1_BIN)
	@./$(TEST_DSP_IMAGE_PAGE1_BIN)
	@./$(TEST_DSP_SUB_HIGH_CARRY_BIN)
	@./$(TEST_DSP_BOOTCOPY_BIN)
	@./$(TEST_DSP_FRAMEHALT_BIN)
	@./$(TEST_DSP_FRAMEHALT_LEAN_BIN)
	@./$(TEST_DSP_L3PLANT_BIN)
	@./$(TEST_DSP_L3PLANT_LEAN_BIN)
	@./$(TEST_DSP_OVLY0BUS_BIN)
	@./$(TEST_DSP_OVLY0BUS_LEAN_BIN)
	@./$(TEST_DSP_PROGWRITE_BIN)
	@./$(TEST_DSP_PROGWRITE_LEAN_BIN)
	@./$(TEST_DSP_HPI_CONFLICT_BIN)
	@./$(TEST_DSP_HPI_CONFLICT_LEAN_BIN)
	@./$(TEST_DSP_HPI_OBSERVE_BIN)
	@./$(TEST_DSP_HPI_OBSERVE_LEAN_BIN)
	@./$(TEST_DSP_SMEAR_BIN)
	@./$(TEST_DSP_SMEAR_LEAN_BIN)
	@./$(TEST_SIMLOCK_PROVISION_BIN)
	@./$(TEST_SELFTEST_PROVISION_BIN)
	@./$(TEST_ROM6_IDENTITY_BIN)
	@./$(TEST_ROM6_IDENTITY_PROFILES_BIN)
	@./$(TEST_ROM6_IDENTITY_ORIGIMEI_BIN)
	@./$(TEST_ROM6_MANIFEST_BIN)
	@./$(TEST_BOOT_TRACE_CONFIG_BIN)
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
	@./$(TEST_SWSIM_UPDATE_OBSERVER_BIN)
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
	@./$(TEST_COBBA_SDCCH_DL_BIN)
	@./$(TEST_COBBA_FACCH_DL_SERVE_BIN)
	@./$(TEST_COBBA_TCHFILL_SERVE_BIN)
	@./$(TEST_COBBA_TCH_SYNC_INHERIT_BIN)
	@./$(TEST_COBBA_TCH_RETUNE_READ_BIN)
	@./$(TEST_COBBA_TCH_SACCH_SERVE_BIN)
	@./$(TEST_BTS_OWNERSHIP_BIN)
	@./$(TEST_C54X_RF_BIN)
	@./$(TEST_BRIDGE_CONTRACTS_BIN)
	@./$(TEST_DSP54_POINTER_OBSERVER_BIN)
	@DSP54_COSIM=1 DSP54_BIT1LATCH=1 DSP54_P1CLRBIT1=1 DSP54_DRAIN_CLEAR_TEST=1 ./$(TEST_BRIDGE_CONTRACTS_BIN)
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
	@./$(TEST_SWSIM_FS_FALLBACK_BIN)
	@./$(DBGCON_BIN)

# Boot-trace config seam (Phase-2 J): every knob resolves through the table,
# and the frontend TU performs no environment lookup of its own.
$(TEST_BOOT_TRACE_CONFIG_BIN): tests/test_boot_trace_config.c tools/boot_trace_config.c tools/boot_trace_config.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_boot_trace_config.c tools/boot_trace_config.c -o $@

$(TEST_LINK_BOOTSTRAP_BIN): tests/test_gsm_link_bootstrap.c tools/gsm_link_bootstrap.c tools/gsm_link_bootstrap.h tools/boot_trace_config.h src/gsm/bts/gsm_link_sms_port.c src/gsm/bts/gsm_link_endpoint.c $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(LINK_NET_INC) tests/test_gsm_link_bootstrap.c tools/gsm_link_bootstrap.c src/gsm/bts/gsm_link_sms_port.c src/gsm/bts/gsm_link_endpoint.c -o $@

$(TEST_OBSERVATION_BIN): tests/test_observation_request.c src/harness/observation.c src/harness/observation.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_observation_request.c src/harness/observation.c -o $@

$(TEST_DSP_TRANSPORT_BIN): tests/test_dsp_transport.c src/machine/dsp_transport.c src/machine/dsp_transport.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -pthread tests/test_dsp_transport.c src/machine/dsp_transport.c -o $@

$(TEST_DSP_DOMAIN_WORKER_BIN): tests/test_dsp_domain_worker.c tests/test_dsp_sync_stats.h tools/dsp_sync_stats.c tools/dsp_sync_stats.h src/machine/dsp_domain_worker.c src/machine/dsp_sync_observer.c src/machine/dsp_domain_worker.h src/machine/dsp_sync_observer.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -Itools -pthread tests/test_dsp_domain_worker.c src/machine/dsp_domain_worker.c src/machine/dsp_sync_observer.c tools/dsp_sync_stats.c -o $@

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

.PHONY: gui-audio-playback-test gui-mic-test
gui-audio-playback-test: build/dct3_test_gui_audio_playback build/dct3_test_gui_audio_playback_timing
	@./build/dct3_test_gui_audio_playback
	@./build/dct3_test_gui_audio_playback_timing

gui-mic-test: build/dct3_test_gui_mic
	@./build/dct3_test_gui_mic

test: gui-audio-playback-test gui-mic-test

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

$(TEST_DSP54_RF_SIGNAL_JOIN_BIN): $(DSP54_RF_SIGNAL_JOIN_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(DSP54_RF_SIGNAL_JOIN_TEST)) -o $@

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

$(TEST_GSM_CALL_ADAPTER_BIN): $(GSM_CALL_ADAPTER_TEST) tests/test_gsm_call_early_reject.h tests/test_gsm_call_release_timer.h tests/test_gsm_call_cc_timer.h tests/test_gsm_call_seeds.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_CALL_ADAPTER_TEST)) -o $@

$(TEST_GSM_CALL_P1_RETRY_BIN): $(GSM_CALL_P1_RETRY_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_CALL_P1_RETRY_TEST)) -o $@

$(TEST_GSM_MO_CALL_BIN): $(GSM_MO_CALL_TEST) src/gsm/l3/gsm_mo_call_lapdm.h tests/test_gsm_mo_call_held_clear.h tests/test_gsm_mo_call_assignment_repost.h tests/test_gsm_mo_call_csd.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(GSM_MO_CALL_TEST)) -o $@

$(TEST_GSM_MO_CALL_ADAPTER_BIN): $(GSM_MO_CALL_ADAPTER_TEST) src/gsm/l3/gsm_mo_call_lapdm.h tests/test_gsm_mo_call_retry_clock.h tests/test_gsm_mo_call_answer_order.h tests/test_gsm_mo_call_connect_repost.h tests/test_gsm_mo_call_observer_invariance.h tests/test_gsm_mo_call_release_timer.h tests/test_gsm_mo_call_cc_timer.h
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

$(TEST_GSM_LINK_WORKER_BIN): $(GSM_LINK_WORKER_TEST) $(LINK_NET_DEPS)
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

$(TEST_NATIVE_D2M_ADAPTER_BIN): tests/test_native_d2m_adapter.c src/harness/scenarios/gsm_call_adapter.c src/harness/scenarios/gsm_call_lifecycle.c src/harness/scenarios/gsm_call_target_adapter.c src/harness/scenarios/gsm_call_adapter.h src/harness/scenarios/gsm_call_caller_id.c src/harness/scenarios/gsm_call_caller_id.h src/harness/d2m_observe.h src/gsm/l3/gsm_call.c src/gsm/l3/gsm_mt_call.c src/gsm/l3/gsm_mt_call_timeout.c src/gsm/l3/gsm_mt_call_link.c src/gsm/l3/gsm_mt_call.h src/gsm/l2/gsm_ua.c src/gsm/l1/gsm_ul.c src/hw/cobba/cobba_rf_owner.c
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_native_d2m_adapter.c src/harness/scenarios/gsm_call_adapter.c src/harness/scenarios/gsm_call_lifecycle.c src/harness/scenarios/gsm_call_target_adapter.c src/harness/scenarios/gsm_call_caller_id.c src/gsm/l3/gsm_call.c src/gsm/l3/gsm_mt_call.c src/gsm/l3/gsm_mt_call_timeout.c src/gsm/l3/gsm_mt_call_link.c src/gsm/l2/gsm_ua.c src/gsm/l1/gsm_ul.c -o $@ src/hw/cobba/cobba_rf_owner.c

$(TEST_NSE1_CAPTURE_BIN): tests/test_nse1_capture.c src/harness/nse1_capture.c src/harness/nse1_capture.h src/harness/d2m_observe.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_nse1_capture.c src/harness/nse1_capture.c -o $@

$(TEST_COBBA_RACH_BIN): $(COBBA_RACH_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(COBBA_RACH_TEST)) -o $@

$(TEST_COBBA_P1_DONE_BIN): $(COBBA_P1_DONE_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(COBBA_P1_DONE_TEST)) -o $@

$(TEST_COBBA_TX_BIN): $(COBBA_TX_TEST)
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

$(TEST_COBBA_CONTRACT_BIN): $(COBBA_CONTRACT_TEST)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(filter %.c,$(COBBA_CONTRACT_TEST)) -o $@

$(TEST_COBBA_SDCCH_DL_BIN): tests/test_cobba_sdcch_dl.c tests/test_cobba_sms_withdraw.h src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/mad2/cobba.h src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts.h src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_dl.h src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_ul.h src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_rach.h src/gsm/l1/gsm_agch.c src/gsm/l1/gsm_agch.h src/gsm/l2/gsm_ua.c src/gsm/l2/gsm_ua.h src/gsm/l1/gsm_pch.c src/gsm/l1/gsm_pch.h src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/bts/gsm_bts_si.h src/harness/rf_trace.c src/dsp/c54x/dsp54_rf_synth.c
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DCOBBA_RF_TEST_HOOKS tests/test_cobba_sdcch_dl.c src/dsp/c54x/dsp54_rf_synth.c src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_agch.c src/gsm/l2/gsm_ua.c src/gsm/l1/gsm_pch.c src/harness/rf_trace.c -o $@

$(TEST_COBBA_FACCH_DL_SERVE_BIN): tests/test_cobba_facch_dl_serve.c src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/mad2/cobba.h src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts.h src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_dl.h src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_ul.h src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_rach.h src/gsm/l1/gsm_agch.c src/gsm/l1/gsm_agch.h src/gsm/l2/gsm_ua.c src/gsm/l2/gsm_ua.h src/gsm/l1/gsm_pch.c src/gsm/l1/gsm_pch.h src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/bts/gsm_bts_si.h src/harness/rf_trace.c
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DCOBBA_RF_TEST_HOOKS tests/test_cobba_facch_dl_serve.c src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_agch.c src/gsm/l2/gsm_ua.c src/gsm/l1/gsm_pch.c src/harness/rf_trace.c -o $@

$(TEST_COBBA_TCHFILL_SERVE_BIN): tests/test_cobba_tchfill_serve.c src/gsm/bts/gsm_link_endpoint.c src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/mad2/cobba.h src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts.h src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_dl.h src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_ul.h src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_rach.h src/gsm/l1/gsm_agch.c src/gsm/l1/gsm_agch.h src/gsm/l2/gsm_ua.c src/gsm/l2/gsm_ua.h src/gsm/l1/gsm_pch.c src/gsm/l1/gsm_pch.h src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/bts/gsm_bts_si.h src/harness/rf_trace.c
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DCOBBA_RF_TEST_HOOKS tests/test_cobba_tchfill_serve.c src/gsm/bts/gsm_link_endpoint.c src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_agch.c src/gsm/l2/gsm_ua.c src/gsm/l1/gsm_pch.c src/harness/rf_trace.c -o $@
$(TEST_COBBA_TCH_SYNC_INHERIT_BIN): tests/test_cobba_tch_sync_inherit.c src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/mad2/cobba.h src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts.h src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_dl.h src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_ul.h src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_rach.h src/gsm/l1/gsm_agch.c src/gsm/l1/gsm_agch.h src/gsm/l2/gsm_ua.c src/gsm/l2/gsm_ua.h src/gsm/l1/gsm_pch.c src/gsm/l1/gsm_pch.h src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/bts/gsm_bts_si.h src/harness/rf_trace.c
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DCOBBA_RF_TEST_HOOKS tests/test_cobba_tch_sync_inherit.c src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_agch.c src/gsm/l2/gsm_ua.c src/gsm/l1/gsm_pch.c src/harness/rf_trace.c -o $@
$(TEST_COBBA_TCH_SACCH_SERVE_BIN): tests/test_cobba_tch_sacch_serve.c src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/mad2/cobba.h src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts.h src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_dl.h src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_ul.h src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_rach.h src/gsm/l1/gsm_agch.c src/gsm/l1/gsm_agch.h src/gsm/l2/gsm_ua.c src/gsm/l2/gsm_ua.h src/gsm/l1/gsm_pch.c src/gsm/l1/gsm_pch.h src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/bts/gsm_bts_si.h src/harness/rf_trace.c
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DCOBBA_RF_TEST_HOOKS tests/test_cobba_tch_sacch_serve.c src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_agch.c src/gsm/l2/gsm_ua.c src/gsm/l1/gsm_pch.c src/harness/rf_trace.c -o $@
$(TEST_COBBA_TCH_RETUNE_READ_BIN): tests/test_cobba_tch_retune_read.c src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/mad2/cobba.h src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts.h src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_dl.h src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_ul.h src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_rach.h src/gsm/l1/gsm_agch.c src/gsm/l1/gsm_agch.h src/gsm/l2/gsm_ua.c src/gsm/l2/gsm_ua.h src/gsm/l1/gsm_pch.c src/gsm/l1/gsm_pch.h src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/bts/gsm_bts_si.h src/harness/rf_trace.c
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DCOBBA_RF_TEST_HOOKS tests/test_cobba_tch_retune_read.c src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_agch.c src/gsm/l2/gsm_ua.c src/gsm/l1/gsm_pch.c src/harness/rf_trace.c -o $@

$(TEST_BTS_OWNERSHIP_BIN): tests/test_bts_config_ownership.c src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/mad2/cobba.h src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts.h src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/bts/gsm_bts_si.h src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_dl.h src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_ul.h src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_rach.h src/gsm/l1/gsm_agch.c src/gsm/l1/gsm_agch.h src/gsm/l2/gsm_ua.c src/gsm/l2/gsm_ua.h src/gsm/l1/gsm_pch.c src/gsm/l1/gsm_pch.h src/harness/rf_trace.c
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DCOBBA_RF_TEST_HOOKS tests/test_bts_config_ownership.c src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_agch.c src/gsm/l2/gsm_ua.c src/gsm/l1/gsm_pch.c src/harness/rf_trace.c -o $@

.PHONY: cobba-sdcch-dl-test
cobba-sdcch-dl-test: $(TEST_COBBA_SDCCH_DL_BIN)
	@./$(TEST_COBBA_SDCCH_DL_BIN)

$(TEST_BRIDGE_CONTRACTS_BIN) $(TEST_C54X_RF_BIN) $(TEST_ROM4_ALLRSSI_BIN): TEST_CFLAGS += $(C54X_RF_EDGE_SRCS) $(C54X_DIAG_SUPPORT_SRCS) $(C54X_RF_MONITOR_SRCS) $(C54X_TX_MONITOR_SRCS)
$(TEST_BRIDGE_CONTRACTS_BIN) $(TEST_C54X_RF_BIN) $(TEST_ROM4_ALLRSSI_BIN): TEST_CFLAGS += $(C54X_SLOTTIMER_SRC) $(C54X_MDISND_INJECT_SRC)
$(TEST_BRIDGE_CONTRACTS_BIN) $(TEST_C54X_RF_BIN) $(TEST_ROM4_ALLRSSI_BIN): $(C54X_SLOTTIMER_SRC) $(C54X_MDISND_INJECT_SRC)
$(TEST_BRIDGE_CONTRACTS_BIN) $(TEST_C54X_RF_BIN) $(TEST_ROM4_ALLRSSI_BIN): TEST_CFLAGS += $(C54X_A5_P0F_CONTRACT_SRC)
TEST_MDI_TRACE_FORMATTER_SRC := src/harness/diagnostics/dsp_mdi_trace.c
$(TEST_BRIDGE_CONTRACTS_BIN) $(TEST_C54X_RF_BIN) $(TEST_ROM4_ALLRSSI_BIN): TEST_CFLAGS += $(TEST_MDI_TRACE_FORMATTER_SRC)
$(TEST_BRIDGE_CONTRACTS_BIN) $(TEST_C54X_RF_BIN) $(TEST_ROM4_ALLRSSI_BIN): $(TEST_MDI_TRACE_FORMATTER_SRC)
TEST_ROM6_CSD_FORMATTER_SRC := src/harness/diagnostics/dsp_rom6_csd_trace.c
$(TEST_BRIDGE_CONTRACTS_BIN) $(TEST_ROM4_ALLRSSI_BIN) $(TEST_C54X_RF_BIN): TEST_CFLAGS += $(TEST_ROM6_CSD_FORMATTER_SRC)
$(TEST_BRIDGE_CONTRACTS_BIN) $(TEST_ROM4_ALLRSSI_BIN) $(TEST_C54X_RF_BIN): $(TEST_ROM6_CSD_FORMATTER_SRC)
$(TEST_BRIDGE_CONTRACTS_BIN) $(TEST_ROM4_ALLRSSI_BIN) $(TEST_C54X_RF_BIN): TEST_CFLAGS += $(C54X_BRIDGE_SNAPSHOT_SRC)
$(TEST_BRIDGE_CONTRACTS_BIN) $(TEST_ROM4_ALLRSSI_BIN) $(TEST_C54X_RF_BIN): $(C54X_BRIDGE_SNAPSHOT_SRC)
$(TEST_BRIDGE_CONTRACTS_BIN): TEST_CFLAGS += $(DSP54_BRIDGE_CONTRACT_TEST_SRCS)
$(TEST_BRIDGE_CONTRACTS_BIN): $(DSP54_BRIDGE_CONTRACT_TEST_SRCS) tests/dsp54_bridge_test_common.h
$(TEST_BRIDGE_CONTRACTS_BIN): tests/test_dsp54_bridge_threaded_sync.h tests/test_dsp54_bridge_memory_effects.h tests/test_dsp54_bridge_tick_services.h tests/test_dsp_sync_observer.h
$(TEST_BRIDGE_CONTRACTS_BIN) $(TEST_C54X_RF_BIN) $(TEST_ROM4_ALLRSSI_BIN): $(DSP_C54X_DIR)/dsp54_trace_range.h
$(TEST_BRIDGE_CONTRACTS_BIN) $(TEST_C54X_RF_BIN) $(TEST_ROM4_ALLRSSI_BIN): $(C54X_RF_EDGE_SUPPORT) $(C54X_RF_SCHEDULE_TRACE_SUPPORT) $(C54X_DIAG_SUPPORT_SRCS) $(C54X_RF_MONITOR_SUPPORT) $(C54X_TX_MONITOR_SUPPORT)
$(TEST_BRIDGE_CONTRACTS_BIN) $(TEST_C54X_RF_BIN) $(TEST_ROM4_ALLRSSI_BIN): $(C54X_A5_P0F_CONTRACT_SUPPORT)

# These inline closures compile the radio TX/TCH fill sources directly; inherit
# the same monitor/audio support fragments as the manifest-backed COBBA tests.
$(TEST_COBBA_SDCCH_DL_BIN) $(TEST_BTS_OWNERSHIP_BIN) $(TEST_COBBA_FACCH_DL_SERVE_BIN) $(TEST_COBBA_TCHFILL_SERVE_BIN) $(TEST_COBBA_TCH_SYNC_INHERIT_BIN) $(TEST_COBBA_TCH_RETUNE_READ_BIN) $(TEST_COBBA_TCH_SACCH_SERVE_BIN) $(TEST_BRIDGE_CONTRACTS_BIN) $(TEST_C54X_RF_BIN) $(TEST_ROM4_ALLRSSI_BIN): TEST_CFLAGS += $(GSM_RADIO_TX_MONITOR_SRCS) $(GSM_RADIO_TCH_AUDIO_SRCS)
$(TEST_COBBA_SDCCH_DL_BIN) $(TEST_BTS_OWNERSHIP_BIN) $(TEST_COBBA_FACCH_DL_SERVE_BIN) $(TEST_COBBA_TCHFILL_SERVE_BIN) $(TEST_COBBA_TCH_SYNC_INHERIT_BIN) $(TEST_COBBA_TCH_RETUNE_READ_BIN) $(TEST_COBBA_TCH_SACCH_SERVE_BIN) $(TEST_BRIDGE_CONTRACTS_BIN) $(TEST_C54X_RF_BIN) $(TEST_ROM4_ALLRSSI_BIN): $(GSM_RADIO_TX_MONITOR_SUPPORT) $(GSM_RADIO_TCH_AUDIO_SUPPORT)
$(TEST_COBBA_SDCCH_DL_BIN) $(TEST_BTS_OWNERSHIP_BIN) $(TEST_COBBA_FACCH_DL_SERVE_BIN) $(TEST_COBBA_TCHFILL_SERVE_BIN) $(TEST_COBBA_TCH_SYNC_INHERIT_BIN) $(TEST_COBBA_TCH_RETUNE_READ_BIN) $(TEST_COBBA_TCH_SACCH_SERVE_BIN) $(TEST_BRIDGE_CONTRACTS_BIN) $(TEST_C54X_RF_BIN) $(TEST_ROM4_ALLRSSI_BIN): TEST_CFLAGS += $(GSM_RADIO_ASSIGNED_IDLE_SUPPORT)
$(TEST_COBBA_SDCCH_DL_BIN) $(TEST_BTS_OWNERSHIP_BIN) $(TEST_COBBA_FACCH_DL_SERVE_BIN) $(TEST_COBBA_TCHFILL_SERVE_BIN) $(TEST_COBBA_TCH_SYNC_INHERIT_BIN) $(TEST_COBBA_TCH_RETUNE_READ_BIN) $(TEST_COBBA_TCH_SACCH_SERVE_BIN) $(TEST_BRIDGE_CONTRACTS_BIN) $(TEST_C54X_RF_BIN) $(TEST_ROM4_ALLRSSI_BIN): $(GSM_RADIO_ASSIGNED_IDLE_SUPPORT)

# These closures compile cobba.c directly; carry its pure signal-join helper
# explicitly so the new init call is linked in every focused native target.
COBBA_RF_SIGNAL_JOIN_CLOSURES := \
    $(TEST_COBBA_SDCCH_DL_BIN) $(TEST_BTS_OWNERSHIP_BIN) $(TEST_COBBA_FACCH_DL_SERVE_BIN) $(TEST_COBBA_TCHFILL_SERVE_BIN) $(TEST_COBBA_TCH_SYNC_INHERIT_BIN) $(TEST_COBBA_TCH_RETUNE_READ_BIN) \
    $(TEST_COBBA_TCH_SACCH_SERVE_BIN) $(TEST_BRIDGE_CONTRACTS_BIN) $(TEST_C54X_RF_BIN) \
    $(TEST_ROM4_ALLRSSI_BIN)
$(TEST_COBBA_SDCCH_DL_BIN) $(TEST_BTS_OWNERSHIP_BIN) $(TEST_COBBA_FACCH_DL_SERVE_BIN) $(TEST_COBBA_TCHFILL_SERVE_BIN) $(TEST_COBBA_TCH_SYNC_INHERIT_BIN) $(TEST_COBBA_TCH_RETUNE_READ_BIN) $(TEST_COBBA_TCH_SACCH_SERVE_BIN): TEST_CFLAGS += $(DSP54_RF_SIGNAL_JOIN_SRC)
$(COBBA_RF_SIGNAL_JOIN_CLOSURES): $(DSP54_RF_SIGNAL_JOIN_SUPPORT)

$(DSPREPLAY_BIN): TEST_CFLAGS += $(GSM_RADIO_TX_MONITOR_SRCS)
$(DSPREPLAY_BIN): $(GSM_RADIO_TX_MONITOR_SUPPORT)
$(DSPREPLAY_BIN): TEST_CFLAGS += $(GSM_RADIO_ASSIGNED_IDLE_SUPPORT)
$(DSPREPLAY_BIN): $(GSM_RADIO_ASSIGNED_IDLE_SUPPORT) $(DSP54_RF_SIGNAL_JOIN_SUPPORT)

# BTS RACH and radio receive now build real IQ through these shared sources.
# Keep their source files in each inline link closure and their headers as deps.
GSM_RADIO_TX_IQ_SRCS := $(filter %.c,$(GSM_RADIO_TX_IQ_SUPPORT))
$(TEST_BRIDGE_CONTRACTS_BIN) $(TEST_ROM4_ALLRSSI_BIN) $(TEST_C54X_RF_BIN): $(C54X_RF_COUNTER_SRCS) $(C54X_IRQ_CONTRACT_HDR)
$(TEST_COBBA_SDCCH_DL_BIN) $(TEST_BTS_OWNERSHIP_BIN) $(TEST_COBBA_FACCH_DL_SERVE_BIN) $(TEST_COBBA_TCHFILL_SERVE_BIN) $(TEST_COBBA_TCH_SYNC_INHERIT_BIN) $(TEST_COBBA_TCH_RETUNE_READ_BIN) $(TEST_COBBA_TCH_SACCH_SERVE_BIN) $(TEST_BRIDGE_CONTRACTS_BIN) $(TEST_C54X_RF_BIN) $(TEST_ROM4_ALLRSSI_BIN): TEST_CFLAGS += $(GSM_RADIO_TX_IQ_SRCS)
$(TEST_COBBA_SDCCH_DL_BIN) $(TEST_BTS_OWNERSHIP_BIN) $(TEST_COBBA_FACCH_DL_SERVE_BIN) $(TEST_COBBA_TCHFILL_SERVE_BIN) $(TEST_COBBA_TCH_SYNC_INHERIT_BIN) $(TEST_COBBA_TCH_RETUNE_READ_BIN) $(TEST_COBBA_TCH_SACCH_SERVE_BIN) $(TEST_BRIDGE_CONTRACTS_BIN) $(TEST_C54X_RF_BIN) $(TEST_ROM4_ALLRSSI_BIN): $(GSM_RADIO_TX_IQ_SUPPORT)
$(TEST_BRIDGE_CONTRACTS_BIN): C54X_INC := $(filter-out -DC54X_DIAGNOSTIC_BUILD=%,$(C54X_INC)) -DC54X_DIAGNOSTIC_BUILD=1
$(TEST_BRIDGE_CONTRACTS_BIN): C54X_BRIDGE_SUPPORT_SRCS += $(filter %.c,$(COBBA_RF_FCCH_SUPPORT))
# New cobba_rf_fcch.c defines gsm_radio_fcch_tune_reset, called from
# gsm_radio_sync.c.  Every closure linking the sync source needs the FCCH
# production sources: bridge-pattern mirror for the C54X_BRIDGE_SUPPORT_SRCS
# consumers, CFLAGS/prereq mirror for the inline COBBA closures.
$(TEST_C54X_RF_BIN): C54X_BRIDGE_SUPPORT_SRCS += $(filter %.c,$(COBBA_RF_FCCH_SUPPORT))
$(TEST_ROM4_ALLRSSI_BIN): C54X_BRIDGE_SUPPORT_SRCS += $(filter %.c,$(COBBA_RF_FCCH_SUPPORT))
$(TEST_C54X_RF_BIN): C54X_BRIDGE_SUPPORT_SRCS += src/hw/cobba/cobba_rf_sch.c
$(TEST_ROM4_ALLRSSI_BIN): C54X_BRIDGE_SUPPORT_SRCS += src/hw/cobba/cobba_rf_sch.c
$(TEST_C54X_RF_BIN): src/hw/cobba/cobba_rf_sch.c src/hw/cobba/cobba_rf_sch.h
$(TEST_ROM4_ALLRSSI_BIN): src/hw/cobba/cobba_rf_sch.c src/hw/cobba/cobba_rf_sch.h
$(TEST_COBBA_SDCCH_DL_BIN) $(TEST_BTS_OWNERSHIP_BIN) $(TEST_COBBA_FACCH_DL_SERVE_BIN) $(TEST_COBBA_TCHFILL_SERVE_BIN) $(TEST_COBBA_TCH_SYNC_INHERIT_BIN) $(TEST_COBBA_TCH_RETUNE_READ_BIN) $(TEST_COBBA_TCH_SACCH_SERVE_BIN): TEST_CFLAGS += $(filter %.c,$(COBBA_RF_FCCH_SUPPORT))
$(TEST_COBBA_SDCCH_DL_BIN) $(TEST_BTS_OWNERSHIP_BIN) $(TEST_COBBA_FACCH_DL_SERVE_BIN) $(TEST_COBBA_TCHFILL_SERVE_BIN) $(TEST_COBBA_TCH_SYNC_INHERIT_BIN) $(TEST_COBBA_TCH_RETUNE_READ_BIN) $(TEST_COBBA_TCH_SACCH_SERVE_BIN): $(COBBA_RF_FCCH_SUPPORT)
$(TEST_BRIDGE_CONTRACTS_BIN): C54X_BRIDGE_SUPPORT_SRCS += src/hw/cobba/cobba_rf_sch.c
$(TEST_BRIDGE_CONTRACTS_BIN): src/hw/cobba/cobba_rf_sch.c src/hw/cobba/cobba_rf_sch.h
$(TEST_BRIDGE_CONTRACTS_BIN) $(TEST_C54X_RF_BIN) $(TEST_ROM4_ALLRSSI_BIN): $(C54X_DIR)/calypso_c54x_inspect.h
$(TEST_BRIDGE_CONTRACTS_BIN) $(TEST_C54X_RF_BIN) $(TEST_ROM4_ALLRSSI_BIN): src/gsm/l3/gsm_mo_call_setup.c src/gsm/l3/gsm_mo_call_setup.h
$(TEST_BRIDGE_CONTRACTS_BIN): tests/test_dsp54_bridge_contracts_pa09_physical.h tests/test_dsp54_bridge_contracts_pa09_cadence.h tests/test_dsp54_bridge_contracts_pa09_contracts.h tests/test_dsp54_bridge_contracts_fcch_trace.h
$(TEST_BRIDGE_CONTRACTS_BIN) $(TEST_C54X_RF_BIN) $(TEST_ROM4_ALLRSSI_BIN): src/machine/dsp_domain.c src/machine/dsp_domain_worker.c src/machine/dsp_sync_observer.c src/machine/dsp_transport.c src/machine/dsp_domain.h src/machine/dsp_domain_worker.h src/machine/dsp_sync_observer.h src/machine/dsp_transport.h

$(TEST_BRIDGE_CONTRACTS_BIN): tests/test_dsp54_bridge_contracts.c tests/test_dsp54_rf_edge_faults.c tests/test_dsp54_bridge_typed_fixtures.c tests/test_cobba_serial_contracts.c tests/test_dsp54_snapshot_observer.c src/hw/mad2/bus.c src/machine/machine.c src/machine/dsp_image_selection.c src/machine/scheduler.c src/hw/mad2/timer.c src/harness/d2m_observe.c src/harness/d2m_observe.h src/hw/flash/flash.c src/hw/ccont/ccont.c src/harness/diagnostics/diag.c src/hw/keypad/keypad.c src/hw/display/display.c src/hw/sim/sim.c src/hw/mbus/mbus.c src/host/audio.c src/host/buzzer.c src/hw/eeprom/ext_eeprom.c src/hw/eeprom/eeprom.c src/models/eeprom_blobs.c src/host/ppp.c src/host/wap_gateway.c src/host/rlp.c src/host/wap.c src/dsp/hle/rom4.c src/dsp/hle/rom6.c src/dsp/hle/rom6_csd_trace.c src/dsp/mdi/mdi_transport.c src/dsp/hle/hle_compat.c $(DSP_C54X_DIR)/tick_pump.c src/dsp/mdi/mdi_queue.c src/dsp/mdi/mdi_trace.c $(C54X_BRIDGE_SUPPORT_SRCS) $(DSP_C54X_DIR)/dsp54_bridge_ctsi.c $(DSP_C54X_DIR)/dsp54_ctsi_p0f.c $(DSP_C54X_DIR)/dsp54_bridge_tick.c $(DSP_C54X_DIR)/dsp54_bridge_cobba.c $(DSP_C54X_DIR)/dsp54_bridge_ports.c $(DSP_C54X_DIR)/dsp54_bridge_image.c $(DSP_C54X_DIR)/dsp54_bridge_startup_diag.c $(DSP_C54X_DIR)/dsp54_bridge_lifecycle.c $(DSP_C54X_DIR)/dsp54_bridge_hpi.c $(DSP_C54X_DIR)/dsp54_rf_synth.c $(DSP_C54X_DIR)/dsp54_bridge_synth.c $(DSP_C54X_DIR)/dsp54_bridge_timed_output.c $(DSP_C54X_DIR)/dsp54_bridge_txlanes.c $(DSP_C54X_DIR)/mad2_dsp_c54x.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(C54X_DIR)/calypso_c54x_irq_trace.h src/gsm/l3/gsm_mo_call_target.c src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c $(DSP_C54X_DIR)/dsp54_backend_internal.h $(DSP_C54X_DIR)/dsp54_drom_loader.c
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) -Itools -I$(C54X_DIR) tests/test_dsp54_bridge_contracts.c tests/test_dsp54_rf_edge_faults.c tests/test_dsp54_bridge_typed_fixtures.c tests/test_cobba_serial_contracts.c tests/test_dsp54_snapshot_observer.c src/hw/mad2/bus.c src/machine/machine.c src/machine/dsp_image_selection.c src/machine/scheduler.c src/machine/dsp_domain.c src/machine/dsp_domain_worker.c src/machine/dsp_sync_observer.c src/machine/dsp_transport.c src/hw/mad2/timer.c src/harness/d2m_observe.c src/hw/flash/flash.c src/hw/ccont/ccont.c src/harness/diagnostics/diag.c src/hw/keypad/keypad.c src/hw/display/display.c src/hw/sim/sim.c src/hw/mbus/mbus.c src/host/audio.c src/host/buzzer.c src/host/rf_interference.c src/hw/eeprom/ext_eeprom.c src/hw/eeprom/eeprom.c src/models/eeprom_blobs.c src/host/ppp.c src/host/wap_gateway.c src/host/rlp.c src/host/wap.c src/dsp/hle/rom4.c src/dsp/hle/rom6.c src/dsp/hle/rom6_csd_trace.c src/dsp/mdi/mdi_transport.c src/dsp/hle/hle_compat.c $(DSP_C54X_DIR)/tick_pump.c src/dsp/mdi/mdi_queue.c src/dsp/mdi/mdi_trace.c src/dsp/hle/tone.c src/dsp/mdi/mdi_gsm.c $(MODEL_SRCS) src/services/eeprom_provision.c src/services/identity_provision.c src/services/dct3_calcul.c src/services/cobba_serial.c tools/sim_bridge.c $(C54X_BRIDGE_SUPPORT_SRCS) $(DSP_C54X_DIR)/dsp54_bridge_ctsi.c $(DSP_C54X_DIR)/dsp54_ctsi_p0f.c $(DSP_C54X_DIR)/dsp54_bridge_tick.c $(DSP_C54X_DIR)/dsp54_bridge_cobba.c $(DSP_C54X_DIR)/dsp54_bridge_ports.c $(DSP_C54X_DIR)/dsp54_bridge_image.c $(DSP_C54X_DIR)/dsp54_bridge_startup_diag.c $(DSP_C54X_DIR)/dsp54_bridge_lifecycle.c $(DSP_C54X_DIR)/dsp54_bridge_hpi.c $(DSP_C54X_DIR)/dsp54_rf_synth.c $(DSP_C54X_DIR)/dsp54_bridge_synth.c $(DSP_C54X_DIR)/dsp54_bridge_timed_output.c $(DSP_C54X_DIR)/dsp54_bridge_txlanes.c $(DSP_C54X_DIR)/mad2_dsp_c54x.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c $(DSP_C54X_DIR)/dct3_dsp54.c $(DSP_C54X_DIR)/dsp54_hpi_observer.c $(DSP_C54X_DIR)/dsp54_drom_loader.c src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/bts/gsm_bts_hle.c src/gsm/l3/gsm_mm.c src/gsm/l3/gsm_mo_call.c src/gsm/l3/gsm_mo_call_timeout.c src/gsm/l3/gsm_mo_call_link.c src/gsm/l3/gsm_mo_call_setup.c src/gsm/l3/gsm_mo_call_target.c src/gsm/l3/gsm_mt_call.c src/gsm/l3/gsm_mt_call_timeout.c src/gsm/l3/gsm_mt_call_link.c src/gsm/l3/gsm_sms.c src/gsm/l3/gsm_sms_rp_result.c src/gsm/l3/gsm_sms_status_report.c src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_agch.c src/gsm/l2/gsm_ua.c src/gsm/l1/gsm_pch.c src/harness/rf_trace.c $(C54X_RF_COUNTER_SRCS) -o $@
$(TEST_ROM4_ALLRSSI_BIN): tests/test_rom4_allrssi.c src/hw/mad2/bus.c src/machine/machine.c src/machine/dsp_image_selection.c src/machine/scheduler.c src/hw/mad2/timer.c src/harness/d2m_observe.c src/harness/d2m_observe.h src/hw/flash/flash.c src/hw/ccont/ccont.c src/harness/diagnostics/diag.c src/hw/keypad/keypad.c src/hw/display/display.c src/hw/sim/sim.c src/hw/mbus/mbus.c src/host/audio.c src/host/buzzer.c src/host/rf_interference.c src/hw/eeprom/ext_eeprom.c src/hw/eeprom/eeprom.c src/models/eeprom_blobs.c src/host/ppp.c src/host/wap_gateway.c src/host/rlp.c src/host/wap.c src/dsp/hle/rom4.c src/dsp/hle/rom6.c src/dsp/hle/rom6_csd_trace.c src/dsp/mdi/mdi_transport.c src/dsp/hle/hle_compat.c $(DSP_C54X_DIR)/tick_pump.c src/dsp/mdi/mdi_queue.c src/dsp/mdi/mdi_trace.c $(C54X_BRIDGE_SUPPORT_SRCS) $(DSP_C54X_DIR)/dsp54_bridge_ctsi.c $(DSP_C54X_DIR)/dsp54_ctsi_p0f.c $(DSP_C54X_DIR)/dsp54_bridge_tick.c $(DSP_C54X_DIR)/dsp54_bridge_cobba.c $(DSP_C54X_DIR)/dsp54_bridge_ports.c $(DSP_C54X_DIR)/dsp54_bridge_image.c $(DSP_C54X_DIR)/dsp54_bridge_startup_diag.c $(DSP_C54X_DIR)/dsp54_bridge_lifecycle.c $(DSP_C54X_DIR)/dsp54_bridge_reset.c $(DSP_C54X_DIR)/dsp54_bridge_hpi.c $(DSP_C54X_DIR)/dsp54_rf_synth.c $(DSP_C54X_DIR)/dsp54_bridge_synth.c $(DSP_C54X_DIR)/dsp54_bridge_timed_output.c $(DSP_C54X_DIR)/dsp54_bridge_txlanes.c $(DSP_C54X_DIR)/mad2_dsp_c54x.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(C54X_DIR)/calypso_c54x_irq_trace.h src/gsm/l3/gsm_mo_call_target.c src/hw/cobba/cobba_rf_owner.c $(DSP_C54X_DIR)/dsp54_backend_internal.h $(DSP_C54X_DIR)/dsp54_drom_loader.c
	@mkdir -p build

	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) -Itools -I$(C54X_DIR) tests/test_rom4_allrssi.c src/hw/mad2/bus.c src/machine/machine.c src/machine/dsp_image_selection.c src/machine/scheduler.c src/machine/dsp_domain.c src/machine/dsp_domain_worker.c src/machine/dsp_sync_observer.c src/machine/dsp_transport.c src/hw/mad2/timer.c src/harness/d2m_observe.c src/hw/flash/flash.c src/hw/ccont/ccont.c src/harness/diagnostics/diag.c src/hw/keypad/keypad.c src/hw/display/display.c src/hw/sim/sim.c src/hw/mbus/mbus.c src/host/audio.c src/host/buzzer.c src/host/rf_interference.c src/hw/eeprom/ext_eeprom.c src/hw/eeprom/eeprom.c src/models/eeprom_blobs.c src/host/ppp.c src/host/wap_gateway.c src/host/rlp.c src/host/wap.c src/dsp/hle/rom6.c src/dsp/hle/rom6_csd_trace.c src/dsp/mdi/mdi_transport.c src/dsp/hle/hle_compat.c $(DSP_C54X_DIR)/tick_pump.c src/dsp/mdi/mdi_queue.c src/dsp/mdi/mdi_trace.c src/dsp/hle/tone.c src/dsp/mdi/mdi_gsm.c $(MODEL_SRCS) src/services/eeprom_provision.c src/services/identity_provision.c src/services/dct3_calcul.c src/services/cobba_serial.c tools/sim_bridge.c $(C54X_BRIDGE_SUPPORT_SRCS) $(DSP_C54X_DIR)/dsp54_bridge_ctsi.c $(DSP_C54X_DIR)/dsp54_ctsi_p0f.c $(DSP_C54X_DIR)/dsp54_bridge_tick.c $(DSP_C54X_DIR)/dsp54_bridge_cobba.c $(DSP_C54X_DIR)/dsp54_bridge_ports.c $(DSP_C54X_DIR)/dsp54_bridge_image.c $(DSP_C54X_DIR)/dsp54_bridge_startup_diag.c $(DSP_C54X_DIR)/dsp54_bridge_lifecycle.c $(DSP_C54X_DIR)/dsp54_bridge_reset.c $(DSP_C54X_DIR)/dsp54_bridge_hpi.c $(DSP_C54X_DIR)/dsp54_rf_synth.c $(DSP_C54X_DIR)/dsp54_bridge_synth.c $(DSP_C54X_DIR)/dsp54_bridge_timed_output.c $(DSP_C54X_DIR)/dsp54_bridge_txlanes.c $(DSP_C54X_DIR)/mad2_dsp_c54x.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c $(DSP_C54X_DIR)/dct3_dsp54.c $(DSP_C54X_DIR)/dsp54_hpi_observer.c $(DSP_C54X_DIR)/dsp54_drom_loader.c src/hw/cobba/cobba.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/bts/gsm_bts_hle.c src/gsm/l3/gsm_mm.c src/gsm/l3/gsm_mo_call.c src/gsm/l3/gsm_mo_call_timeout.c src/gsm/l3/gsm_mo_call_link.c src/gsm/l3/gsm_mo_call_setup.c src/gsm/l3/gsm_mo_call_target.c src/gsm/l3/gsm_mt_call.c src/gsm/l3/gsm_mt_call_timeout.c src/gsm/l3/gsm_mt_call_link.c src/gsm/l3/gsm_sms.c src/gsm/l3/gsm_sms_rp_result.c src/gsm/l3/gsm_sms_status_report.c src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_agch.c src/gsm/l2/gsm_ua.c src/gsm/l1/gsm_pch.c src/harness/rf_trace.c $(C54X_RF_COUNTER_SRCS) -o $@ src/hw/cobba/cobba_rf_owner.c


$(TEST_C54X_RF_BIN): tests/test_c54x_rf_transport.c tests/test_c54x_rf_transport_cipher.h tests/test_c54x_rf_transport_contracts.c tests/test_c54x_fcch_lifecycle.c tests/test_c54x_speech_arithmetic.c tests/test_c54x_parallel_add_sub.c tests/test_c54x_interrupts.c src/host/rf_interference.c $(C54X_BRIDGE_SUPPORT_SRCS) $(DSP_C54X_DIR)/dsp54_bridge_ctsi.c $(DSP_C54X_DIR)/dsp54_ctsi_p0f.c $(DSP_C54X_DIR)/dsp54_bridge_tick.c $(DSP_C54X_DIR)/dsp54_bridge_cobba.c $(DSP_C54X_DIR)/dsp54_bridge_ports.c $(DSP_C54X_DIR)/dsp54_bridge_image.c $(DSP_C54X_DIR)/dsp54_bridge_startup_diag.c $(DSP_C54X_DIR)/dsp54_bridge_lifecycle.c $(DSP_C54X_DIR)/dsp54_bridge_reset.c $(DSP_C54X_DIR)/dsp54_bridge_hpi.c $(DSP_C54X_DIR)/dsp54_rf_synth.c $(DSP_C54X_DIR)/dsp54_bridge_synth.c $(DSP_C54X_DIR)/dsp54_bridge_timed_output.c $(DSP_C54X_DIR)/dsp54_bridge_txlanes.c $(DSP_C54X_DIR)/dsp54_bridge_txlanes.h $(DSP_C54X_DIR)/dct3_dsp54.c $(DSP_C54X_DIR)/dsp54_hpi_observer.c $(DSP_C54X_DIR)/dsp54_drom_loader.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) src/dsp/mdi/mdi_trace.c src/dsp/mdi/mdi_transport.c src/dsp/hle/hle_compat.c $(DSP_C54X_DIR)/tick_pump.c src/dsp/hle/rom4.c src/dsp/mdi/mdi_queue.c src/dsp/hle/tone.c src/dsp/hle/rom6.c src/dsp/hle/rom6_csd_trace.c src/host/ppp.c src/host/wap_gateway.c src/host/rlp.c src/host/wap.c src/dsp/mdi/mdi_gsm.c src/hw/sim/sim.c src/harness/d2m_observe.c src/harness/d2m_observe.h tools/sim_bridge.c src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/bts/gsm_bts_hle.c src/gsm/l3/gsm_mm.c src/gsm/l3/gsm_mo_call.c src/gsm/l3/gsm_mo_call_timeout.c src/gsm/l3/gsm_mo_call_link.c src/gsm/l3/gsm_mo_call_setup.c src/gsm/l3/gsm_mo_call_target.c src/gsm/l3/gsm_mt_call.c src/gsm/l3/gsm_mt_call_timeout.c src/gsm/l3/gsm_mt_call_link.c src/gsm/l3/gsm_sms.c src/gsm/l3/gsm_sms_rp_result.c src/gsm/l3/gsm_sms_status_report.c src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_ul.h src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_rach.h src/gsm/l1/gsm_agch.c src/gsm/l1/gsm_agch.h src/gsm/l2/gsm_ua.c src/gsm/l2/gsm_ua.h src/harness/rf_trace.c $(C54X_DIR)/calypso_c54x_irq_trace.h src/models/dsp_image_catalog.c src/models/sha1.c $(DSP_C54X_DIR)/dsp54_backend_internal.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) tests/test_c54x_rf_transport.c tests/test_c54x_fcch_lifecycle.c tests/test_c54x_speech_arithmetic.c tests/test_c54x_parallel_add_sub.c tests/test_c54x_interrupts.c src/host/rf_interference.c $(C54X_BRIDGE_SUPPORT_SRCS) $(DSP_C54X_DIR)/dsp54_bridge_ctsi.c $(DSP_C54X_DIR)/dsp54_ctsi_p0f.c $(DSP_C54X_DIR)/dsp54_bridge_tick.c $(DSP_C54X_DIR)/dsp54_bridge_cobba.c $(DSP_C54X_DIR)/dsp54_bridge_ports.c $(DSP_C54X_DIR)/dsp54_bridge_image.c $(DSP_C54X_DIR)/dsp54_bridge_startup_diag.c $(DSP_C54X_DIR)/dsp54_bridge_lifecycle.c $(DSP_C54X_DIR)/dsp54_bridge_reset.c $(DSP_C54X_DIR)/dsp54_bridge_hpi.c $(DSP_C54X_DIR)/dsp54_rf_synth.c $(DSP_C54X_DIR)/dsp54_bridge_synth.c $(DSP_C54X_DIR)/dsp54_bridge_timed_output.c $(DSP_C54X_DIR)/dsp54_bridge_txlanes.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c src/dsp/mdi/mdi_transport.c src/dsp/hle/hle_compat.c $(DSP_C54X_DIR)/tick_pump.c src/dsp/mdi/mdi_trace.c src/dsp/hle/rom4.c src/dsp/mdi/mdi_gsm.c src/hw/sim/sim.c src/harness/d2m_observe.c src/dsp/mdi/mdi_queue.c src/dsp/hle/tone.c src/dsp/hle/rom6.c src/dsp/hle/rom6_csd_trace.c src/host/ppp.c src/host/wap_gateway.c src/host/rlp.c src/host/wap.c src/hw/eeprom/ext_eeprom.c src/hw/eeprom/eeprom.c src/models/eeprom_blobs.c src/services/eeprom_provision.c src/services/identity_provision.c src/services/dct3_calcul.c src/services/cobba_serial.c src/hw/mbus/mbus.c src/hw/mad2/bus.c src/hw/ccont/ccont.c src/machine/machine.c src/machine/dsp_image_selection.c src/machine/scheduler.c src/machine/dsp_domain.c src/machine/dsp_domain_worker.c src/machine/dsp_sync_observer.c src/machine/dsp_transport.c src/hw/mad2/timer.c src/hw/flash/flash.c src/hw/keypad/keypad.c src/hw/display/display.c src/harness/diagnostics/diag.c src/host/audio.c src/host/buzzer.c tools/sim_bridge.c $(DSP_C54X_DIR)/dct3_dsp54.c $(DSP_C54X_DIR)/dsp54_hpi_observer.c $(DSP_C54X_DIR)/dsp54_drom_loader.c src/hw/cobba/cobba.c src/hw/cobba/cobba_rf_owner.c src/machine/cobba_snapshot.c src/gsm/bts/gsm_bts_ledger.c src/gsm/bts/gsm_link_endpoint.c src/gsm/bts/gsm_link_endpoint.h src/gsm/bts/gsm_link_sms_port.h src/gsm/radio/gsm_radio_tx.c src/gsm/radio/gsm_radio_tx_traffic.c src/harness/diagnostics/tx_trace.c src/hw/cobba/cobba_synth.c src/harness/p1_stream.c src/gsm/radio/gsm_radio_tch_fill.c src/host/tchfill_playlist.c src/gsm/bts/gsm_bts_sacch_dl.c src/gsm/radio/gsm_radio_native.c src/gsm/radio/gsm_radio_tx_sched.c src/gsm/radio/gsm_radio_tx_target.c src/gsm/radio/gsm_radio_tx_receive.c src/gsm/bts/gsm_bts_sdcch_dl.c src/gsm/bts/gsm_bts_withdraw.c src/gsm/bts/gsm_bts_facch_dl.c src/gsm/bts/gsm_bts_rach.c src/gsm/bts/gsm_bts_page.c src/gsm/bts/gsm_bts_ua.c src/gsm/bts/gsm_bts_ded.c src/gsm/bts/gsm_bts_disc_teardown.c src/gsm/bts/gsm_bts_svc.c src/hw/cobba/cobba_capture.c src/hw/cobba/cobba_capture_image.c src/hw/cobba/cobba_sync.c src/hw/cobba/cobba_latch.c src/hw/cobba/cobba_tx_service.c src/gsm/radio/gsm_radio_sync.c src/gsm/bts/gsm_bts_traffic.c src/gsm/bts/gsm_bts_sch.c src/gsm/bts/gsm_bts_config.c src/harness/diagnostics/contract.c src/gsm/bts/gsm_bts.c src/gsm/bts/gsm_bts_si.c src/gsm/bts/gsm_bts_clock.c src/gsm/l1/gsm_dl.c src/gsm/l1/gsm_ul.c src/gsm/l1/gsm_rach.c src/gsm/l1/gsm_agch.c src/gsm/l2/gsm_ua.c src/gsm/l1/gsm_pch.c src/gsm/bts/gsm_bts_hle.c src/gsm/l3/gsm_mm.c src/gsm/l3/gsm_mo_call.c src/gsm/l3/gsm_mo_call_timeout.c src/gsm/l3/gsm_mo_call_link.c src/gsm/l3/gsm_mo_call_setup.c src/gsm/l3/gsm_mo_call_target.c src/gsm/l3/gsm_mt_call.c src/gsm/l3/gsm_mt_call_timeout.c src/gsm/l3/gsm_mt_call_link.c src/gsm/l3/gsm_sms.c src/gsm/l3/gsm_sms_rp_result.c src/gsm/l3/gsm_sms_status_report.c $(DSP_C54X_DIR)/mad2_dsp_c54x.c -o build/dct3_test_c54x_rf_transport $(C54X_RF_COUNTER_SRCS) src/models/dsp_image_catalog.c src/models/sha1.c src/harness/rf_trace.c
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
DBGCON_SRCS := tools/dbgcon/dbgcon_selftest.c tools/dbgcon/dbgcon_stripcheck.c $(NAT_MAD2) $(NAT_MAD2_DSP) $(GSM_L1) $(GSM_L2) $(GSM_L3) $(GSM_BTS) $(NAT_MODELS) $(NAT_SERVICES) $(NAT_MACHINE) tools/sim_bridge.c src/harness/rf_trace.c src/harness/diagnostics/diag.c $(DSP_TRACE_FORMATTER_SRCS) src/harness/diagnostics/tx_event_monitor.c $(C54X_SRCS) $(C54X_SYNC_PROBE_HOST_SRC)
$(DBGCON_BIN): $(DBGCON_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(C54X_INC) -Itools $(DBGCON_SRCS) $(NAT_MAD2_LIBS) -o $@
dbgcon-selftest: $(DBGCON_BIN)
	@./$(DBGCON_BIN)

# Regression gate: the full boot set (3310 250M + 3410 250M + 5110 30M +
# 5110cosim 50M + 6110cosim 50M boots + unit suites + fast gates). Pinned
# hashes + recipe in tools/check_guardrails.sh; GATES="3310" to run a subset.
# (SCOPE CUT 2026-09-06, dev velocity: 3410/5110-HLE out of the default set
# while ownership slices land; `make guard-full` runs the full set and the cut
# is reinstated before any phase-exit commit. Prior cut 2026-09-03 was
# reinstated at the (since superseded) Phase 13 exit 2026-09-06.)
# Architecture guard (docs/architecture/architecture-,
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
	@GATES="sizecheck test 3310cosim 5110cosim keyedreg 5130cosim 6130cosim 5510hold 6110cosim 6150boot hotpath native84rom callaudio hlequiet rfbts replay snapshot gsmpurity mad2manifest" tools/check_guardrails.sh

# Dev-loop gate for the threaded DSP/BTS programme: 3310 (ROM6) only.
# The multi-model cosim boots dominate guard wall-time; per-slice commits
# on that branch run this instead. Phase-exit and any commit touching
# model profiles, bus dispatch, or the C54x core still run full `guard`.
# The common suite's monitor A/B must use the same 3310 scope. Export to
# the recursive `make test` launched by check_guardrails.sh as well.
guard-3310: export COSIM_MONITOR_PROFILE := 3310
guard-3310: build/dct3_boot_trace $(TEST_BIN) $(TEST_WR_BIN) $(TEST_MAD2_BIN)
	@GATES="sizecheck test 3310cosim" tools/check_guardrails.sh

# Full gate (superset of the cut-down default; the reinstatement target).
# Run explicitly before any commit touching model profiles, bus dispatch,
# or the C54x core outside the Phase-6 threading scope, and before any
# phase-exit commit (the scope cut above is lifted there).
guard-full: build/dct3_boot_trace gui $(TEST_BIN) $(TEST_WR_BIN) $(TEST_MAD2_BIN)
	@GATES="sizecheck test 3310cosim 3410 5110cosim keyedreg 5510hold 6110cosim 5130cosim 6130cosim 6150cosim 7110cosim 8810cosim 6150boot hotpath native84rom callaudio hlequiet rfbts replay snapshot gsmpurity mad2manifest sigresolve" tools/check_guardrails.sh

# Backend-family profiles: one selector per DSP path. The firmware-free gates
# (archcheck, fwpurity, bridge-hygiene, private-observations, tx-provenance)
# run unconditionally inside the script regardless of profile.
guard-raw: build/dct3_boot_trace	# HLE raw boots
	@GATES="3410 5510hold" tools/check_guardrails.sh
guard-rom4: build/dct3_boot_trace	# cosim ROM4 hold pins + handshake
	@GATES="5110cosim keyedreg 6110cosim 5130cosim 6130cosim 6150cosim 7110cosim 8810cosim 6150boot" tools/check_guardrails.sh
guard-rom6: build/dct3_boot_trace	# cosim ROM6 hold pins
	@GATES="3310cosim 3310reg 3330reg 3350reg 3410reg 5510reg 5210reg 2100reg 8210reg 8250reg 8850reg 8855reg 8890reg 6210reg 6250reg" tools/check_guardrails.sh
.PHONY: guard guard-3310 guard-full guard-raw guard-rom4 guard-rom6 archcheck archcheck-public archcheck-test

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

$(TEST_BIN): $(TEST_SRCS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(TEST_SRCS) -o $@

# Phase 9 Wave-0 instrument-regression checks (WR-01/WR-02/WR-04). The test TU
# #include's src/harness/{heap_shadow,telemetry}.c directly (to read the instrument
# file-statics), so only the test source compiles here — the instruments reference
# Mad2/ARMCore struct fields only (no mad2/core functions to link). TEST_WR_BIN is
# declared up by TEST_BIN so the `test` target can list it as a prerequisite.
TEST_WR_SRCS := tests/test_harness_wr.c
$(TEST_WR_BIN): $(TEST_WR_SRCS) $(HARNESS_SRCS) src/hw/mad2/mad2.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(TEST_WR_SRCS) -o $@

# MAD2 device-model unit tests. Links the per-subsystem mad2 TUs (the mad2.c split
# made these directly drivable) + the model profiles + the SIM-bridge stub, but NOT
# the mGBA core: the tests poke device registers directly, no firmware execution.
# Component lists from mk/components/native.mk (defined at the top of this file).
TEST_MAD2_SRCS := tests/test_mad2.c $(NAT_MAD2) $(NAT_MAD2_DSP) $(GSM_L1) $(GSM_L2) $(GSM_L3) $(GSM_BTS) $(NAT_MODELS) $(NAT_SERVICES) $(NAT_MACHINE) tools/sim_bridge.c src/harness/rf_trace.c src/harness/diagnostics/diag.c $(DSP_TRACE_FORMATTER_SRCS) src/harness/diagnostics/tx_event_monitor.c $(C54X_SRCS) $(C54X_SYNC_PROBE_HOST_SRC)
TEST_MACHINE_WARM_RESET_SRCS := tests/test_machine_warm_reset.c $(NAT_CORE) $(CORE_SRCS) $(filter-out tests/test_mad2.c,$(TEST_MAD2_SRCS)) $(NAT_MACHINE_CPU)
# Legacy GSM-bridge cell-state ownership (refactor Phase 6): same full
# closure as test_mad2 (bridge reads SIM + MDI ring + FIQ lines).
TEST_MDI_GSM_STATE_SRCS := tests/test_mdi_gsm_state.c $(NAT_MAD2) $(NAT_MAD2_DSP) $(GSM_L1) $(GSM_L2) $(GSM_L3) $(GSM_BTS) $(NAT_MODELS) $(NAT_SERVICES) $(NAT_MACHINE) tools/sim_bridge.c src/harness/rf_trace.c src/harness/diagnostics/diag.c $(DSP_TRACE_FORMATTER_SRCS) src/harness/diagnostics/tx_event_monitor.c $(C54X_SRCS) $(C54X_SYNC_PROBE_HOST_SRC)
$(TEST_MDI_GSM_STATE_BIN): $(TEST_MDI_GSM_STATE_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_MDI_GSM_STATE_SRCS) $(NAT_MAD2_LIBS) -o $@

$(TEST_MAD2_BIN): $(TEST_MAD2_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_MAD2_SRCS) $(NAT_MAD2_LIBS) -o $@

$(TEST_FLASH_TIME_BIN): tests/test_flash_time.c src/hw/flash/flash.c $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_flash_time.c src/hw/flash/flash.c -o $@

$(TEST_FLASH_LOCK_BIN): tests/test_flash_lock.c src/hw/flash/flash.c $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_flash_lock.c src/hw/flash/flash.c -o $@

$(TEST_FLASH_SHARP_BIN): tests/test_flash_sharp.c src/hw/flash/flash.c $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_flash_sharp.c src/hw/flash/flash.c -o $@

$(TEST_FLASH_FETCH_BIN): tests/test_flash_fetch.c src/core/dct3_core.c src/core/dct3_debug_stub.c src/hw/flash/flash.c $(CORE_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) tests/test_flash_fetch.c src/core/dct3_core.c src/core/dct3_debug_stub.c src/hw/flash/flash.c $(CORE_SRCS) -o $@

$(TEST_MACHINE_WARM_RESET_BIN): $(TEST_MACHINE_WARM_RESET_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_MACHINE_WARM_RESET_SRCS) $(NAT_MAD2_LIBS) -o $@

# DSP backend-selection precedence (refactor Phase 2 characterization): same
# link closure as test_mad2 (device model + profiles, no ARM core).
TEST_DSP_BACKEND_SELECT_SRCS := tests/test_dsp_backend_select.c $(NAT_MAD2) $(NAT_MAD2_DSP) $(GSM_L1) $(GSM_L2) $(GSM_L3) $(GSM_BTS) $(NAT_MODELS) $(NAT_SERVICES) $(NAT_MACHINE) tools/sim_bridge.c src/harness/rf_trace.c src/harness/diagnostics/diag.c $(DSP_TRACE_FORMATTER_SRCS) src/harness/diagnostics/tx_event_monitor.c $(C54X_SRCS) $(C54X_SYNC_PROBE_HOST_SRC)
# Snapshot section contracts (refactor Phase 4): same full closure as
# test_mad2 (the helpers live in the snapshot service TU).
TEST_SNAPSHOT_SECTIONS_SRCS := tests/test_snapshot_sections.c $(NAT_CORE) $(CORE_SRCS) $(NAT_MAD2) $(NAT_MAD2_DSP) $(GSM_L1) $(GSM_L2) $(GSM_L3) $(GSM_BTS) $(NAT_MODELS) $(NAT_SERVICES) $(NAT_MACHINE) $(NAT_HARNESS) tools/sim_bridge.c $(SWSIM_SRCS) $(C54X_SRCS)
$(TEST_SNAPSHOT_SECTIONS_BIN): $(TEST_SNAPSHOT_SECTIONS_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TRACE_SWSIM_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_SNAPSHOT_SECTIONS_SRCS) $(NAT_MAD2_LIBS) -o $@
$(TEST_DSP_BACKEND_SELECT_BIN): $(TEST_DSP_BACKEND_SELECT_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_DSP_BACKEND_SELECT_SRCS) $(NAT_MAD2_LIBS) -o $@
# Model-aware DSP DROM selection (8210/ROM6 reads its own ROM tables): same
# full closure as backend_select (profiles + live C54x core, no firmware).
TEST_DSP_DROM_SELECT_SRCS := tests/test_dsp_drom_select.c $(NAT_MAD2) $(NAT_MAD2_DSP) $(GSM_L1) $(GSM_L2) $(GSM_L3) $(GSM_BTS) $(NAT_MODELS) $(NAT_SERVICES) $(NAT_MACHINE) tools/sim_bridge.c src/harness/rf_trace.c src/harness/diagnostics/diag.c src/harness/diagnostics/dsp_mdi_trace.c src/harness/diagnostics/dsp_rom6_csd_trace.c src/harness/diagnostics/tx_event_monitor.c $(C54X_SRCS) $(C54X_SYNC_PROBE_HOST_SRC)
$(TEST_DSP_DROM_SELECT_BIN): $(TEST_DSP_DROM_SELECT_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_DSP_DROM_SELECT_SRCS) $(NAT_MAD2_LIBS) -o $@
# Supply complete runtime DSP images for image-dependent tests.
ROM4_RUNTIME := firmware/dsp/rom4/program.be16
ROM6_RUNTIME := firmware/dsp/rom6/program.be16
ROM6_LEGACY := build/rom6_full_stitched.bin
ROM6_RUNTIME_DEPS := $(ROM4_RUNTIME) $(ROM6_RUNTIME) $(ROM6_LEGACY)
$(ROM6_LEGACY): $(ROM6_RUNTIME)
	@mkdir -p $(dir $@)
	@ln -sfn ../firmware/dsp/rom6/program.be16 $@
TEST_DSP_IMAGE_SELECT_SRCS := tests/test_dsp_image_select.c $(NAT_MAD2) $(NAT_MAD2_DSP) $(GSM_L1) $(GSM_L2) $(GSM_L3) $(GSM_BTS) $(NAT_MODELS) $(NAT_SERVICES) $(NAT_MACHINE) tools/sim_bridge.c src/harness/rf_trace.c src/harness/diagnostics/diag.c src/harness/diagnostics/dsp_mdi_trace.c src/harness/diagnostics/dsp_rom6_csd_trace.c src/harness/diagnostics/tx_event_monitor.c $(C54X_SRCS) $(C54X_SYNC_PROBE_HOST_SRC)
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

$(TEST_DSP54_IDLE_TRACE_BIN): tests/test_dsp54_idle_trace.c \
    $(C54X_DIR)/calypso_c54x_corepcwhen_diag.c \
    $(C54X_DIR)/calypso_c54x_corepcwhen_diag.h \
    $(C54X_DIR)/calypso_c54x.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(C54X_INC) tests/test_dsp54_idle_trace.c \
	    $(C54X_DIR)/calypso_c54x_corepcwhen_diag.c -o $@

.PHONY: dsp54-idle-trace-test
dsp54-idle-trace-test: $(TEST_DSP54_IDLE_TRACE_BIN)
	@./$(TEST_DSP54_IDLE_TRACE_BIN)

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
# 3310 MT TCH wall: lock the native MDISND op-02 de-wrap contract on the
# exact observed payloads (SDCCH-0x80 confirm, TCH-0xC1 tune, 0x50 defer).
$(TEST_NATIVE_OP02_PARSE_BIN): tests/test_native_op02_parse.c \
    src/gsm/radio/gsm_radio_native.c src/gsm/radio/radio_api.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -ffunction-sections -fdata-sections \
	    tests/test_native_op02_parse.c src/gsm/radio/gsm_radio_native.c \
	    -Wl,--gc-sections -o $@

$(TEST_COSIM_IDLE_HB_BIN): tests/test_dsp54_cosim_idle_hb.c \
    src/dsp/c54x/dsp54_cosim_idle_hb.h
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -ffunction-sections -fdata-sections \
	    tests/test_dsp54_cosim_idle_hb.c \
	    -Wl,--gc-sections -o $@

# CTSI slottimer P0E-periodic contract: same full closure as backend_select
# (machine_init + live bridge + C54x core, no firmware image).
TEST_CTSI_SLOTTIMER_SRCS := tests/test_ctsi_slottimer.c $(NAT_MAD2) $(NAT_MAD2_DSP) $(GSM_L1) $(GSM_L2) $(GSM_L3) $(GSM_BTS) $(NAT_MODELS) $(NAT_SERVICES) $(NAT_MACHINE) tools/sim_bridge.c src/harness/rf_trace.c src/harness/diagnostics/diag.c $(DSP_TRACE_FORMATTER_SRCS) src/harness/diagnostics/tx_event_monitor.c $(C54X_SRCS) $(C54X_SYNC_PROBE_HOST_SRC)
$(TEST_CTSI_SLOTTIMER_BIN): $(TEST_CTSI_SLOTTIMER_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_CTSI_SLOTTIMER_SRCS) $(NAT_MAD2_LIBS) -o $@

# 6190 1-frame RACH retrigger gate: same full closure as ctsi_slottimer.
TEST_RACH_RETRIGGER_SRCS := tests/test_dsp54_rach_retrigger_gate.c $(filter-out tests/test_ctsi_slottimer.c,$(TEST_CTSI_SLOTTIMER_SRCS))
$(TEST_RACH_RETRIGGER_BIN): $(TEST_RACH_RETRIGGER_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_RACH_RETRIGGER_SRCS) $(NAT_MAD2_LIBS) -o $@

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

# OVLY program-window bound (8210/ROM6 vs ROM4 family): minimal closure
# (test + bare C54x core + spike stubs; no machine/bridge).
TEST_DSP_OVLY_WINDOW_SRCS := tests/test_dsp_ovly_window.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c
$(TEST_DSP_OVLY_WINDOW_BIN): $(TEST_DSP_OVLY_WINDOW_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_DSP_OVLY_WINDOW_SRCS) -o $@

# Dispatch lockstep oracle (JIT gate): two seeded states compared per
# retired instruction (state + ordered hook record).
TEST_C54X_LOCKSTEP_SRCS := tests/test_c54x_lockstep.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c
$(TEST_C54X_LOCKSTEP_BIN): $(TEST_C54X_LOCKSTEP_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_C54X_LOCKSTEP_SRCS) -o $@

# JIT block-cache unit tests (slice 1a machinery): cache TU only, no core.
TEST_C54X_JIT_CACHE_SRCS := tests/test_c54x_jit_cache.c $(C54X_DIR)/calypso_c54x_jit.c
$(TEST_C54X_JIT_CACHE_BIN): $(TEST_C54X_JIT_CACHE_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(C54X_INC) $(TEST_C54X_JIT_CACHE_SRCS) -o $@

# JIT quiet-gate contract tests (slice 1d): core linked LEAN (no
# DSP54_TEST_HOOKS) so the allow path is exercisable.
TEST_C54X_JIT_GATE_SRCS := tests/test_c54x_jit_gate.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c
$(TEST_C54X_JIT_GATE_BIN): $(TEST_C54X_JIT_GATE_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(C54X_INC) $(TEST_C54X_JIT_GATE_SRCS) -o $@

# JIT record-loop lockstep (slice 2c): interpreter arm vs direct
# helper arm over klass programs. LEAN link like the gate test.
TEST_C54X_JIT_RUN_SRCS := tests/test_c54x_jit_run.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c
$(TEST_C54X_JIT_RUN_BIN): $(TEST_C54X_JIT_RUN_SRCS) tests/test_c54x_jit_rptb.h tests/test_c54x_jit_prom.h $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(C54X_INC) $(TEST_C54X_JIT_RUN_SRCS) -o $@

test: build/dct3_test_c54x_native
test: build/dct3_test_c54x_jit_admission
build/dct3_test_c54x_jit_admission: tests/test_c54x_jit_admission.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c $(APP_HDRS) | archcheck
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(C54X_INC) tests/test_c54x_jit_admission.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c -Wl,--wrap=getenv -o $@

build/dct3_test_c54x_native: tests/test_c54x_native.c tests/test_c54x_native_guard.h tests/test_c54x_native_cache.h $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c $(APP_HDRS) | archcheck
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(C54X_INC) tests/test_c54x_native.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c -o $@

# T2: per-instance Nokia port hooks (two-core interleave + fallback).
TEST_C54X_PORT_HOOKS_SRCS := tests/test_c54x_port_hooks.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c
$(TEST_C54X_PORT_HOOKS_BIN): $(TEST_C54X_PORT_HOOKS_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(C54X_INC) $(TEST_C54X_PORT_HOOKS_SRCS) -o $@

# FRETE far-return-from-interrupt decode pin (8210/ROM6 TINT path): same
# minimal closure as the OVLY window test (bare C54x core + spike stubs).
TEST_DSP_FRETE_SRCS := tests/test_dsp_frete.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c
$(TEST_DSP_FRETE_BIN): $(TEST_DSP_FRETE_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_DSP_FRETE_SRCS) -o $@

# Far-op family audit (FRET/FCALL/FCALLD/FCALA/FCALAD order + F7E6/E7 B-twins):
# same minimal closure as the FRETE pin (bare C54x core + spike stubs).
TEST_DSP_FAROPS_SRCS := tests/test_dsp_farops.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c
$(TEST_DSP_FAROPS_BIN): $(TEST_DSP_FAROPS_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_DSP_FAROPS_SRCS) -o $@

# IRQ-entry XPC preservation (ROM6 vec20#2 derail: entries must keep XPC live
# under no_xpc so the stub's PSHM XPC saves it): same minimal closure.
TEST_DSP_IRQ_XPC_SRCS := tests/test_dsp_irq_xpc.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c
$(TEST_DSP_IRQ_XPC_BIN): $(TEST_DSP_IRQ_XPC_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_DSP_IRQ_XPC_SRCS) -o $@

# ED20-EDFF reserved (8210/ROM6 phantom branch: legacy lift decoded EDxx as
# 2-word BCD-cond-DEFAULT-TAKEN; only ED00/FFE0 = LD #k5,ASM is real):
# same minimal closure as the IRQ-XPC pin (bare C54x core + spike stubs).
TEST_DSP_EDXX_RESERVED_SRCS := tests/test_dsp_edxx_reserved.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c
$(TEST_DSP_EDXX_RESERVED_BIN): $(TEST_DSP_EDXX_RESERVED_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_DSP_EDXX_RESERVED_SRCS) -o $@

# RCD/RC BIO-condition (8210/ROM6: FE17 ntc,nc,bio must NOT take with the pin
# tied high; taken slides FB3E->INTR31->PC=0): same minimal closure.
TEST_DSP_RCD_BIO_SRCS := tests/test_dsp_rcd_bio.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c
$(TEST_DSP_RCD_BIO_BIN): $(TEST_DSP_RCD_BIO_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_DSP_RCD_BIO_SRCS) -o $@
TEST_DSP_COND_AND_SRCS := tests/test_dsp_cond_and.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c
$(TEST_DSP_COND_AND_BIN): $(TEST_DSP_COND_AND_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_DSP_COND_AND_SRCS) -o $@

# Legacy one-page image compatibility (flat fetch, two-word far-call frames;
# extended-image map tested separately, IRQ contract independent): minimal
# closure as the cond-and pin (bare C54x core + spike stubs).
TEST_DSP_C542_MIRROR_SRCS := tests/test_dsp_c542_mirror.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c
$(TEST_DSP_C542_MIRROR_BIN): $(TEST_DSP_C542_MIRROR_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_DSP_C542_MIRROR_SRCS) -o $@

$(TEST_DSP_PROGRAM_PAGE1_BIN): tests/test_dsp_program_page1.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) tests/test_dsp_program_page1.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c -o $@

TEST_DSP_SUB_HIGH_CARRY_SRCS := tests/test_dsp_sub_high_carry.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c
$(TEST_DSP_SUB_HIGH_CARRY_BIN): $(TEST_DSP_SUB_HIGH_CARRY_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_DSP_SUB_HIGH_CARRY_SRCS) -o $@

TEST_DSP_ADDS_SATURATION_BIN := build/dct3_test_dsp_adds_saturation
TEST_DSP_ADDS_SATURATION_SRCS := tests/test_dsp_adds_saturation.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c
TEST_TARGETS += $(TEST_DSP_ADDS_SATURATION_BIN)
$(TEST_DSP_ADDS_SATURATION_BIN): $(TEST_DSP_ADDS_SATURATION_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_DSP_ADDS_SATURATION_SRCS) -o $@
.PHONY: dsp-adds-saturation-test
dsp-adds-saturation-test: $(TEST_DSP_ADDS_SATURATION_BIN)
	@./$(TEST_DSP_ADDS_SATURATION_BIN)
test: dsp-adds-saturation-test

TEST_C54X_OVM_BIN := build/dct3_test_c54x_ovm
TEST_C54X_OVM_SRCS := tests/test_c54x_ovm.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c
TEST_TARGETS += $(TEST_C54X_OVM_BIN)
$(TEST_C54X_OVM_BIN): $(TEST_C54X_OVM_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_C54X_OVM_SRCS) -o $@
.PHONY: c54x-ovm-test
c54x-ovm-test: $(TEST_C54X_OVM_BIN)
	@./$(TEST_C54X_OVM_BIN)
test: c54x-ovm-test

TEST_C54X_CONDITIONAL_STORE_BIN := build/dct3_test_c54x_conditional_store
TEST_C54X_CONDITIONAL_STORE_SRCS := tests/test_c54x_conditional_store.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c
TEST_TARGETS += $(TEST_C54X_CONDITIONAL_STORE_BIN)
$(TEST_C54X_CONDITIONAL_STORE_BIN): $(TEST_C54X_CONDITIONAL_STORE_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_C54X_CONDITIONAL_STORE_SRCS) -o $@
.PHONY: c54x-conditional-store-test
c54x-conditional-store-test: $(TEST_C54X_CONDITIONAL_STORE_BIN)
	@./$(TEST_C54X_CONDITIONAL_STORE_BIN)
test: c54x-conditional-store-test

# ROM6-scoped low-DARAM boot-copy (the IDLE-coma fix: c542 runs the
# PROM0[0x7080..]->DARAM[0x80..] copy, ROM4 keeps skipping): minimal closure
# (bare C54x core + spike stubs + the Dsp54 wrapper under test).
TEST_DSP_BOOTCOPY_SRCS := tests/test_dsp_bootcopy.c src/models/sha1.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c $(DSP_C54X_DIR)/dct3_dsp54.c $(DSP_C54X_DIR)/dsp54_hpi_observer.c $(DSP_C54X_DIR)/dsp54_drom_loader.c $(C54X_HPI_REPORT_TRACE_SRC) src/harness/rf_trace.c
$(TEST_DSP_IMAGE_PAGE1_BIN): tests/test_dsp_image_page1.c $(filter-out tests/test_dsp_bootcopy.c,$(TEST_DSP_BOOTCOPY_SRCS)) $(DSP_C54X_DIR)/dsp54_bridge_image.c $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) tests/test_dsp_image_page1.c $(filter-out tests/test_dsp_bootcopy.c,$(TEST_DSP_BOOTCOPY_SRCS)) $(DSP_C54X_DIR)/dsp54_bridge_image.c -o $@

$(TEST_DSP_BOOTCOPY_BIN): $(TEST_DSP_BOOTCOPY_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_DSP_BOOTCOPY_SRCS) -o $@

# FRAMEHALT/SPHALT live tripwires: minimal closure (test + bare C54x core +
# spike stubs). Each knob configuration runs in a fork+exec'd child (env knobs
# are process-memoized).
TEST_DSP_FRAMEHALT_SRCS := tests/test_dsp_framehalt.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c
$(TEST_DSP_FRAMEHALT_BIN): $(TEST_DSP_FRAMEHALT_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_DSP_FRAMEHALT_SRCS) -o $@
# Same test in the lean production config (no DSP54_TEST_HOOKS): the trip
# gates live in always-compiled code (unlike the diagnostic-only DSPHALTSP
# block) — this binary pins that the production build trips too.
$(TEST_DSP_FRAMEHALT_LEAN_BIN): $(TEST_DSP_FRAMEHALT_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(C54X_INC) $(TEST_DSP_FRAMEHALT_SRCS) -o $@
# L3 plant removal (ROM6: c54x_reset leaves TRUE prog[0..0x80] under c542,
# ROM4 keeps the RET/FRET stub): same minimal closure as framehalt, both
# configs (the gate lives in always-compiled code).
TEST_DSP_L3PLANT_SRCS := tests/test_dsp_l3plant.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c
$(TEST_DSP_L3PLANT_BIN): $(TEST_DSP_L3PLANT_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_DSP_L3PLANT_SRCS) -o $@
$(TEST_DSP_L3PLANT_LEAN_BIN): $(TEST_DSP_L3PLANT_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(C54X_INC) $(TEST_DSP_L3PLANT_SRCS) -o $@
# OVLY=0 open-bus model (ROM6 ARTIFACT fix: no prog[] shadow for in-window
# MVDP/WRITA, OVLY=0 in-window fetch = C54X_OVLY0_OPEN_BUS): same minimal
# closure as l3plant, both configs (the model lives in always-compiled code).
TEST_DSP_OVLY0BUS_SRCS := tests/test_dsp_ovly0bus.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c
$(TEST_DSP_OVLY0BUS_BIN): $(TEST_DSP_OVLY0BUS_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_DSP_OVLY0BUS_SRCS) -o $@
$(TEST_DSP_OVLY0BUS_LEAN_BIN): $(TEST_DSP_OVLY0BUS_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(C54X_INC) $(TEST_DSP_OVLY0BUS_SRCS) -o $@
# prog_write() drop fix (ROM6 corrwin: vector-bank + OVLY=0 off-chip drops):
# same minimal closure as ovly0bus, both configs (always-compiled code).
TEST_DSP_PROGWRITE_SRCS := tests/test_dsp_progwrite.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c
$(TEST_DSP_PROGWRITE_BIN): $(TEST_DSP_PROGWRITE_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_DSP_PROGWRITE_SRCS) -o $@
$(TEST_DSP_PROGWRITE_LEAN_BIN): $(TEST_DSP_PROGWRITE_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(C54X_INC) $(TEST_DSP_PROGWRITE_SRCS) -o $@
# HPI conflict-stall contract (SPRS039C HPI SAM): light closure = test +
# the dct3_dsp54 wrapper under test + bare core + spike stubs, both configs.
TEST_DSP_HPI_CONFLICT_SRCS := tests/test_dsp_hpi_conflict.c src/models/sha1.c $(DSP_C54X_DIR)/dct3_dsp54.c $(DSP_C54X_DIR)/dsp54_hpi_observer.c $(DSP_C54X_DIR)/dsp54_drom_loader.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c $(C54X_HPI_REPORT_TRACE_SRC) src/harness/rf_trace.c
$(TEST_DSP_HPI_CONFLICT_BIN): $(TEST_DSP_HPI_CONFLICT_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_DSP_HPI_CONFLICT_SRCS) -o $@
$(TEST_DSP_HPI_CONFLICT_LEAN_BIN): $(TEST_DSP_HPI_CONFLICT_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(C54X_INC) $(TEST_DSP_HPI_CONFLICT_SRCS) -o $@
# HPI conflict-OBSERVER contract (TRUE same-cycle cross-reference): same
# light closure as the stall contract, both configs.
TEST_DSP_HPI_OBSERVE_SRCS := tests/test_dsp_hpi_observe.c src/models/sha1.c $(DSP_C54X_DIR)/dct3_dsp54.c $(DSP_C54X_DIR)/dsp54_hpi_observer.c $(DSP_C54X_DIR)/dsp54_drom_loader.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c $(C54X_HPI_REPORT_TRACE_SRC) src/harness/rf_trace.c
$(TEST_DSP_HPI_OBSERVE_BIN): $(TEST_DSP_HPI_OBSERVE_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_DSP_HPI_OBSERVE_SRCS) -o $@
$(TEST_DSP_HPI_OBSERVE_LEAN_BIN): $(TEST_DSP_HPI_OBSERVE_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(C54X_INC) $(TEST_DSP_HPI_OBSERVE_SRCS) -o $@
# ROM6 smear-value pins (CMPS oracle triples + 0x97xx reserved 1-word NOP +
# real ST #lk 0x76 controls): same minimal closure, both configs.
TEST_DSP_SMEAR_SRCS := tests/test_dsp_smear.c $(C54X_DIR)/calypso_c54x.c $(C54X_CORE_SUPPORT_SRCS) $(DSP_C54X_DIR)/stubs.c
$(TEST_DSP_SMEAR_BIN): $(TEST_DSP_SMEAR_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -DDSP54_TEST_HOOKS $(C54X_INC) $(TEST_DSP_SMEAR_SRCS) -o $@
$(TEST_DSP_SMEAR_LEAN_BIN): $(TEST_DSP_SMEAR_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(C54X_INC) $(TEST_DSP_SMEAR_SRCS) -o $@

# Post-mortem rendering characterization (refactor Phase 2): minimal closure
# (test + harness/diagnostics/diag.c; the symbol table is a static header).
TEST_POSTMORTEM_SRCS := tests/test_postmortem.c src/harness/diagnostics/diag.c
$(TEST_POSTMORTEM_BIN): $(TEST_POSTMORTEM_SRCS) $(APP_HDRS)
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) $(TEST_POSTMORTEM_SRCS) -o $@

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

$(TEST_ROM6_AUDIO_BIN): tests/test_rom6_audio_provision.c src/services/rom6_audio_provision.c src/services/rom6_audio_provision.h src/models/model_eeprom.h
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
TEST_ROM6_IDENTITY_PROFILES_SRCS := tests/test_rom6_identity_profiles.c src/models/3310/profile.c src/models/8210/profile.c src/models/8850/profile.c src/models/3330/profile.c src/models/3350/profile.c src/models/3410/profile.c src/models/5210/profile.c src/models/5510/profile.c src/models/8250/profile.c src/models/8855/profile.c src/models/6210/profile.c src/models/6250/profile.c src/models/8890/profile.c src/models/8290/profile.c src/models/2100/profile.c src/models/5130/profile.c src/models/6130/profile.c src/models/6190/profile.c src/models/5110/profile.c src/models/5110i/profile.c src/models/eeprom_blobs.c src/models/mad2_sigs.c src/services/dct3_calcul.c src/services/cobba_serial.c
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
TRACE_SRCS := tools/boot_trace.c tools/gsm_link_bootstrap.c tools/boot_trace_config.c tools/rom6_identity_manifest.c tools/gsm_live_peer_pcm.c tools/dsp_sync_stats.c tools/boot_trace_sync_stats.c $(NAT_COSIM_CONSOLE) $(NAT_LIVE_PEER_SCRIPT) src/core/dct3_core.c src/core/dct3_debug_stub.c $(MAD2_SRCS) $(SERVICES_SRCS) tools/sim_bridge.c tools/mbus_bridge.c $(MODEL_SRCS) $(HARNESS_SRCS) $(MACHINE_SRCS) $(CORE_SRCS) $(C54X_SRCS) $(LINK_NET_SRCS) $(LINK_QUIC_SRCS)
FW         ?=

# swSIM software-SIM backend (third_party/swicc + third_party/swsim, both BSD-3-Clause,
# vendored — see third_party/swsim/README.md). Linked into boot_trace ONLY. The hw/sim/sim.c
# intercept is #ifdef SWSIM_BUILD-gated so the wasm/test/guard builds never reference the
# swSIM symbol and stay byte-identical; at runtime it is chosen automatically for the
# native boot trace (use SWSIM=0 to select the synthetic SIM). swICC needs C11
# (static_assert) so this target builds at -std=gnu11. net.c (socket transport) is excluded
# — the card is driven in-process (deterministic, no external process/socket).
# (SWSIM_INC / SWSIM_SRCS are defined up top, above the $(OUT_JS) rule, so the wasm
# build can reference SWSIM_WASM_OBJS in that rule's prerequisites.)
TRACE_SWSIM_CFLAGS := -std=gnu11 -O2 $(NATIVE_LTO) $(NATIVE_PLATFORM_CFLAGS) -g -Wall $(APP_INC) -Itools $(DEFS) -DSWSIM_BUILD $(SWSIM_INC) $(LINK_NET_INC)

# Keep the native boot-trace translation units incremental without allowing lean
# and diagnostic C54X configurations to share objects.  The source path is part
# of each object name, so identical basenames in different trees cannot collide.
TRACE_OBJDIR := build/trace/$(C54X_BUILD)/obj
TRACE_NATIVE_SRCS := $(TRACE_SRCS) $(SWSIM_SRCS)
TRACE_NATIVE_OBJS := $(patsubst %.c,$(TRACE_OBJDIR)/%.o,$(TRACE_NATIVE_SRCS))
TRACE_NATIVE_DEPS := $(TRACE_NATIVE_OBJS:.o=.d)
-include $(TRACE_NATIVE_DEPS)

# --- swSIM in the WASM/web build ------------------------------------------------
# The browser emulator uses swSIM too: it is the spec-complete, DISK-BACKED-PERSISTENT
# SIM (UPDATE RECORD writes the swICC disk buffer and sticks, unlike the synthetic EF
# table's no-op). The swICC/swSIM TUs are compiled to wasm objects at -std=gnu11 (swICC
# needs C11 static_assert) with -DSWSIM_BUILD + SWSIM_INC and linked into web/dct3.js.
# The app TUs get -DSWSIM_BUILD via CFLAGS (see top) so the hw/sim/sim.c intercept is live;
# it defaults ON on the web (#ifdef __EMSCRIPTEN__), SWSIM=0 in Module.ENV opts out.
# BROWSER FS: there is no host FS, so gsm.json is EMBEDDED into MEMFS at
# /third_party/swsim/gsm.json (the shim's default fopen path) via --embed-file in
# LDFLAGS; the swiccfs save target /tmp/dct3_swsim.swiccfs is emscripten-MEMFS-writable
# (/tmp is created by default). net.c (socket transport) stays excluded from SWSIM_SRCS.
# SWSIM_WASM_OBJS is defined up top (above $(OUT_JS)); the objects build via the pattern
# rules below (swICC/swSIM TUs at -std=gnu11 with -DSWSIM_BUILD).
# -include endian.h: swICC (fs/disk.c) calls htobe16() but never includes <endian.h> —
# on glibc it is pulled in transitively, but emscripten's musl libc does not, so force it.
SWSIM_WASM_CFLAGS := $(WEB_THREAD_FLAGS) -std=gnu11 -O2 -flto -Wall $(APP_INC) $(DEFS) -DSWSIM_BUILD $(SWSIM_INC) -include endian.h

$(OBJDIR)/third_party/swicc/%.o: third_party/swicc/%.c
	@mkdir -p $(dir $@)
	$(EMCC) $(SWSIM_WASM_CFLAGS) -MMD -MP -MF "$(@:.o=.d)" -c $< -o $@

$(OBJDIR)/third_party/swsim/%.o: third_party/swsim/%.c
	@mkdir -p $(dir $@)
	$(EMCC) $(SWSIM_WASM_CFLAGS) -MMD -MP -MF "$(@:.o=.d)" -c $< -o $@

trace: $(TRACE_BIN)
	@./$(TRACE_BIN) $(if $(FW),"$(FW)")

$(TRACE_OBJDIR)/%.o: %.c | $(LINK_NET_DEPS)
	@mkdir -p $(dir $@)
	$(CC) $(TRACE_SWSIM_CFLAGS) $(C54X_INC) -MMD -MP -MF "$(@:.o=.d)" -c $< -o $@

$(TRACE_BIN): $(TRACE_NATIVE_OBJS) $(TRACE_SRCS) $(NAT_FRONTEND_HEADERS) $(SWSIM_SRCS) $(LINK_NET_DEPS)
	@mkdir -p build
	tools/atomic_link.sh "$@" -- $(CC) $(TRACE_SWSIM_CFLAGS) $(C54X_INC) $(TRACE_NATIVE_OBJS) $(LINK_NET_LIBS) $(NATIVE_TAPE_LDFLAGS)

# DSP-edge tape capture scaffold (additive only — touches no existing target):
# same composition as boot_trace plus the recorder, its host edge, and the
# ti-c54x hosted line-format unit. The hosted module is an optional external
# source tree; override DSP54_TAPEDIR for a checkout elsewhere.
DSP54_TAPEDIR ?= third_party/ti-c54x/tools/hosted
DSP54_TAPEINC := $(DSP54_TAPEDIR)/../../include
DSP54_TAPE_SRCS := src/dsp/c54x/dsp54_tape.c tools/dsp54_tape_host.c $(DSP54_TAPEDIR)/tape_event.c
build/dct3_boot_tape: $(TRACE_SRCS) $(DSP54_TAPE_SRCS) $(SWSIM_SRCS) $(LINK_NET_DEPS)
	@mkdir -p build
	$(CC) $(TRACE_SWSIM_CFLAGS) $(C54X_INC) -I$(DSP54_TAPEDIR) -I$(DSP54_TAPEINC) $(TRACE_SRCS) $(DSP54_TAPE_SRCS) $(SWSIM_SRCS) -o $@ $(LINK_NET_LIBS)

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
PGO_TRACE_OBJS    := $(patsubst %.c,$(PGO_TRACE_OBJDIR)/%.o,$(TRACE_SRCS) $(SWSIM_SRCS))
# GUI_SRCS is declared a few lines below the PGO block in the historical Makefile;
# spell out its stable expansion here so the immediate prerequisite lists are not
# accidentally captured before that later assignment.
PGO_GUI_SRCS     := $(TRACE_SRCS) tools/gui_sdl.c tools/gui_mic.c tools/gui_audio_playback.c tools/gui_buzzer_playback.c tools/gui_audio_timeline.c tools/gui_key_record.c tools/gui_rf_monitor.c tools/gui_rf_monitor_tx.c tools/gui_rf_render.c tools/gui_dsp_render.c tools/gui_rf_fft.c tools/gui_rf_worker.c tools/gui_rf_analysis.c tools/gui_rf_rx_windows.c $(SWSIM_SRCS)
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
ifeq ($(HOST_OS),Darwin)
LLVM_PROFDATA ?= xcrun llvm-profdata
PGO_GUI_PROFILE := $(PGO_GUI_PROFDIR)/gui.profdata
PGO_GUI_FLAGS = $(if $(filter generate,$(PGO_MODE)),-fprofile-generate="$(PGO_GUI_PROFDIR)" -fprofile-update=atomic,-fprofile-use="$(PGO_GUI_PROFILE)" -Werror=profile-instr-out-of-date)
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
pgo-gui-config: export PGO_CONFIG_CFLAGS = $(TRACE_SWSIM_CFLAGS) $(C54X_INC) -DDCT3_SDL $(SDL_CFLAGS)
pgo-gui-config: export PGO_CONFIG_LIBS = $(SDL_LIBS) $(LINK_NET_LIBS) $(NATIVE_TAPE_LDFLAGS)
pgo-gui-config: export PGO_CONFIG_SOURCES = $(PGO_GUI_SRCS)
pgo-gui-config: export PGO_CONFIG_DSP_FLAGS = $(if $(strip $(THREADED_PGO)),-O3 $(NATIVE_LAYOUT_FLAGS))
pgo-gui-config: export PGO_CONFIG_TICK_FLAGS = $(if $(strip $(THREADED_PGO)),$(NATIVE_LAYOUT_FLAGS))
pgo-gui-config: export PGO_CONFIG_IDENTITY := canonical-relative-aux-v1
pgo-gui-config:
	@python3 tools/perf/shared_gui_profiles.py config

pgo-gui-shared:
	tools/safe_run.sh --kind build --runtime 90m -- env -i HOME="$$HOME" PATH="$$PATH" LC_ALL=C CC="$(CC)" python3 tools/perf/shared_gui_profiles.py build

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
pgo-gui-promote:
	tools/safe_run.sh --kind build --runtime 90m -- python3 tools/perf/train_threaded_gui.py

ifneq ($(strip $(THREADED_PGO)),)
$(PGO_GUI_OBJDIR)/third_party/c54x/calypso_c54x.o: private PGO_GUI_FLAGS += -O3 $(NATIVE_LAYOUT_FLAGS)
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

# A deliberately narrow layout check.  It validates the mirrored object graph and
# reports the number of distinct gcda paths after training; missing profiles remain
# visible as GCC -fprofile-use warnings and are allowed for deliberately untrained
# TUs.  The checker is read-only and never touches build output.
pgo-trace-check: tools/perf/check_pgo_layout.py
	@python3 tools/perf/check_pgo_layout.py --obj-root "$(PGO_TRACE_OBJDIR)" --profile-root "$(PGO_TRACE_PROFDIR)"

ifeq ($(HOST_OS),Darwin)
pgo-gui-check: $(PGO_GUI_PROFILE)
	$(LLVM_PROFDATA) show "$(PGO_GUI_PROFILE)"

$(PGO_GUI_PROFILE): $(wildcard $(PGO_GUI_PROFDIR)/*.profraw)
	$(LLVM_PROFDATA) merge -output="$@" "$(PGO_GUI_PROFDIR)"/*.profraw

else
pgo-gui-check: tools/perf/check_pgo_layout.py
	@python3 tools/perf/check_pgo_layout.py --identity canonical --obj-root "$(PGO_GUI_OBJDIR)" --profile-root "$(PGO_GUI_PROFDIR)"
endif

pgo-check: pgo-trace-check pgo-gui-check

pgo-clean:
	@rm -rf build/pgo
	@echo "[pgo] removed build/pgo (profile/object graphs only)"

$(PGO_TRACE_GEN_BIN): FORCE $(PGO_TRACE_OBJS) $(TRACE_SRCS) $(SWSIM_SRCS) $(LINK_NET_DEPS)
	@mkdir -p $(dir $@) "$(PGO_TRACE_PROFDIR)"
	tools/atomic_link.sh "$@" -- $(CC) $(TRACE_SWSIM_CFLAGS) $(C54X_INC) $(PGO_TRACE_FLAGS) $(PGO_TRACE_OBJS) $(LINK_NET_LIBS) $(NATIVE_TAPE_LDFLAGS)

$(PGO_TRACE_USE_BIN): FORCE $(PGO_TRACE_OBJS) $(TRACE_SRCS) $(SWSIM_SRCS) $(LINK_NET_DEPS)
	@mkdir -p $(dir $@) "$(PGO_TRACE_PROFDIR)"
	tools/atomic_link.sh "$@" -- $(CC) $(TRACE_SWSIM_CFLAGS) $(C54X_INC) $(PGO_TRACE_FLAGS) $(PGO_TRACE_OBJS) $(LINK_NET_LIBS) $(NATIVE_TAPE_LDFLAGS)

$(PGO_GUI_GEN_BIN): FORCE $(PGO_GUI_OBJS) $(PGO_GUI_SRCS) $(LINK_NET_DEPS)
	@mkdir -p $(dir $@) "$(PGO_GUI_PROFDIR)"
	tools/atomic_link.sh "$@" -- $(CC) $(TRACE_SWSIM_CFLAGS) $(C54X_INC) -DDCT3_SDL $(SDL_CFLAGS) $(PGO_GUI_FLAGS) $(PGO_GUI_OBJS) $(SDL_LIBS) $(LINK_NET_LIBS) $(NATIVE_TAPE_LDFLAGS)

$(PGO_GUI_USE_BIN): FORCE $(PGO_GUI_OBJS) $(PGO_GUI_SRCS) $(LINK_NET_DEPS)
	@mkdir -p $(dir $@) "$(PGO_GUI_PROFDIR)"
	tools/atomic_link.sh "$@" -- $(CC) $(TRACE_SWSIM_CFLAGS) $(C54X_INC) -DDCT3_SDL $(SDL_CFLAGS) $(PGO_GUI_FLAGS) $(PGO_GUI_OBJS) $(SDL_LIBS) $(LINK_NET_LIBS) $(NATIVE_TAPE_LDFLAGS)

$(PGO_TRACE_OBJDIR)/%.o: %.c | $(LINK_NET_DEPS)
	@mkdir -p $(dir $@) "$(PGO_TRACE_PROFDIR)"
	$(CC) $(TRACE_SWSIM_CFLAGS) $(C54X_INC) $(PGO_TRACE_FLAGS) -c $< -o $@

# All use-mode compiles need the merged profile before they can start.
.SECONDEXPANSION:
$(PGO_GUI_OBJDIR)/%.o: %.c $(NATIVE_PLATFORM_HEADERS) $$(if $$(filter use,$$(PGO_MODE)),$$(PGO_GUI_PROFILE)) | $(LINK_NET_DEPS)
	@mkdir -p $(dir $@) "$(PGO_GUI_PROFDIR)"
	$(CC) $(TRACE_SWSIM_CFLAGS) $(C54X_INC) -DDCT3_SDL $(SDL_CFLAGS) $(PGO_GUI_FLAGS) $(PGO_GUI_OBJECT_FLAGS) -c $< -o $@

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
$(GUI_BIN): | $(PCM_RESAMPLE_BIN)
GUI_SRCS    := $(TRACE_SRCS) tools/gui_sdl.c tools/gui_mic.c tools/gui_audio_playback.c tools/gui_buzzer_playback.c tools/gui_audio_timeline.c tools/gui_key_record.c tools/gui_rf_monitor.c tools/gui_rf_monitor_tx.c tools/gui_rf_render.c tools/gui_dsp_render.c tools/gui_rf_fft.c tools/gui_rf_worker.c tools/gui_rf_analysis.c tools/gui_rf_rx_windows.c
SDL_CFLAGS  := $(shell sdl2-config --cflags)
# gui_sdl.c owns the optional FFT/spectrum view and uses libm (cos, sin,
# log10). Keep the math dependency with the common SDL link bundle so the
# developer GUI, PGO GUI, and 3310 release GUI all resolve it consistently.
SDL_LIBS    := $(shell sdl2-config --libs) -lm
gui: $(GUI_BIN)
# The GUI links the same in-process software SIM as the headless boot trace.
# This target compiles all sources in one link, without per-object .d files.
# Include source headers so device-layout edits cannot leave a stale GUI.
$(GUI_BIN): $(GUI_SRCS) $(APP_HDRS) $(NAT_FRONTEND_HEADERS) $(NATIVE_PLATFORM_HEADERS) tools/gui_audio_timeline.h tools/gui_audio_playback.h tools/gui_audio_meter.h tools/gui_mic.h tools/gui_key_record.h $(SWSIM_SRCS) $(LINK_NET_DEPS)
	@mkdir -p build
	tools/atomic_link.sh "$@" -- $(CC) $(TRACE_SWSIM_CFLAGS) $(C54X_INC) -DDCT3_SDL $(SDL_CFLAGS) $(GUI_SRCS) $(SWSIM_SRCS) $(SDL_LIBS) $(LINK_NET_LIBS) $(NATIVE_TAPE_LDFLAGS)

# --- Beta/release GUI: lean 3310-only, no co-sim, debug knobs compiled out --------
# For sharing with a beta tester (+ `make deb`). Differences vs
# the dev `gui` target above:
#   -DDCT3_MODEL_3310_ONLY  registry compiles down to the 3310 (src/models/model.c),
#                           so NO other profile links → NO C54x co-sim linked at all
#                           (only the serial-bus profiles pull it in). 3310 = HLE DSP.
#   -DDCT3_RELEASE          boot_trace.c compiles out its ~120 debug/trace/inject/
#                           bridge env knobs (DBG_ENV macro); keeps the essential boot
#                           + GUI knobs (audio, PWR-hold warm-reset, screenshot, keylog).
# The bridge TUs (sim_bridge/mbus_bridge) stay linked but dormant — their activation
# knobs are gated out, and they carry no c54x dependency. Same shared core/mad2/harness.
GUIREL_BIN   := build/dct3-emu
GUIREL_MODELS := src/models/model.c src/models/3310/profile.c src/models/mad2_sigs.c
GUIREL_SRCS  := tools/boot_trace.c tools/boot_trace_config.c tools/gsm_live_peer_pcm.c tools/dsp_sync_stats.c tools/boot_trace_sync_stats.c $(NAT_LIVE_PEER_SCRIPT) tools/gui_sdl.c tools/gui_mic.c tools/gui_audio_playback.c tools/gui_buzzer_playback.c tools/gui_key_record.c tools/gui_rf_monitor.c tools/gui_rf_monitor_tx.c tools/gui_rf_render.c tools/gui_dsp_render.c tools/gui_rf_fft.c tools/gui_rf_worker.c tools/gui_rf_analysis.c tools/gui_rf_rx_windows.c src/core/dct3_core.c src/core/dct3_debug_stub.c \
                $(MAD2_SRCS) tools/sim_bridge.c tools/mbus_bridge.c $(GUIREL_MODELS) \
                $(HARNESS_SRCS) $(MACHINE_SRCS) $(CORE_SRCS)
# DCT3_ATTRIB → appended to the SDL window title (attribution on the shared build).
# GUIREL_SCRUB → -g0 drops debug info and -ffile-prefix-map rewrites the source paths
# baked into __FILE__ strings (assert/error text), so the shared binary carries no
# checkout build path. Override the attribution:  make gui-release DCT3_ATTRIB='...'
DCT3_ATTRIB   ?= By Dan Richardson <djrichardson747@gmail.com>
GUIREL_SCRUB  := -g0 -ffile-prefix-map=$(CURDIR)=dct3-emu -ffile-prefix-map=$(HOME)=~
gui-release: $(GUIREL_BIN)
$(GUIREL_BIN): $(GUIREL_SRCS) $(NAT_FRONTEND_HEADERS) tools/gui_key_record.h tools/gui_audio_playback.h tools/gui_audio_meter.h tools/gui_mic.h
	@mkdir -p build
	tools/atomic_link.sh "$@" -- $(CC) $(TRACE_CFLAGS) $(GUIREL_SCRUB) $(C54X_INC) -DDCT3_SDL -DDCT3_MODEL_3310_ONLY -DDCT3_RELEASE \
	      '-DDCT3_ATTRIB="$(DCT3_ATTRIB)"'  \
	      $(SDL_CFLAGS) $(GUIREL_SRCS) $(SDL_LIBS)
	@echo "  [gui-release] $(GUIREL_BIN) — 3310-only, no co-sim, knobs stripped, path-scrubbed"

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
$(DISFW_BIN): $(DISFW_SRCS)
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

# Node server rather than python's: it also hosts /wapgw, the endpoint the page
# calls to fetch and transcode real sites for the phone's WAP browser (a page
# cannot fetch third-party sites itself). Falls back to python if node is gone,
# in which case the phone gets the gateway's built-in deck.
serve: all fw-manifest
	@echo "Serving on http://localhost:8000  (Ctrl-C to stop)"
	@command -v node >/dev/null && node tools/webserve.mjs 8000 \
	  || (cd $(OUT_DIR) && python3 -m http.server 8000)

clean:
	rm -f $(APP_OBJS) $(CORE_OBJS) $(OUT_JS) $(OUT_DIR)/dct3.wasm $(OUT_DIR)/dct3.wasm.map $(OUT_DIR)/dct3.data
	rm -f $(OUT_DIR)/asset-manifest.json $(OUT_DIR)/dct3.*.wasm $(OUT_DIR)/dct3.*.js $(OUT_DIR)/dct3.*.data $(OUT_DIR)/main.*.js
	rm -f $(OUT_DIR)/firmware-manifest.json
	rm -rf $(OUT_DIR)/fw build

# One architecture preflight per make process, including parallel and direct
# binary targets. Order-only edges do not force relinks. Guard scripts and
# recursive makes check independently so every entry remains fail-closed.
all check-core test trace gui gui-release webtest guard guard-full: | archcheck
$(WASM_OBJS) $(OUT_JS) $(TEST_TARGETS) $(TEST_EXTRA_TARGETS) \
    $(COSIM_LIVE_PEER_MO_PRELUDE_UA_STUB_OBJ) $(TRACE_BIN) $(GUI_BIN) $(GUIREL_BIN) \
    build/dct3_boot_tape $(PGO_TRACE_OBJS) $(PGO_GUI_OBJS) \
    $(PGO_TRACE_GEN_BIN) $(PGO_TRACE_USE_BIN) $(PGO_GUI_GEN_BIN) $(PGO_GUI_USE_BIN) \
    $(DISFW_BIN) $(EEPROM_TOOL_BIN) $(SIMPROBE_BIN) $(DSPREPLAY_BIN) \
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
gui-key-event-test: $(GUI_BIN) tests/test_gui_key_event_delivery.py tests/fixtures/gui_key_event_batch.c
	@python3 tests/test_gui_key_event_delivery.py --gui "$(GUI_BIN)" --cc "$(CC)"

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
build/dct3_test_gsm_link_sms_client: $(GSM_LINK_SMS_CLIENT_TEST) $(LINK_NET_DEPS) tools/gsm_link_sms_journal.py tools/gsm_link_storage_worker.py
	@mkdir -p build
	$(CC) $(TEST_CFLAGS) -Ithird_party/jsmn $(LINK_CRYPTO_INC) $(filter %.c,$(GSM_LINK_SMS_CLIENT_TEST)) -o $@ $(LINK_CRYPTO_LIBS)
gsm-link-sms-client-test: build/dct3_test_gsm_link_sms_client
	build/dct3_test_gsm_link_sms_client
.PHONY: gsm-link-sms-client-test
test: gsm-link-sms-client-test

# Fast harness safety/oracle checks; real firmware acceptance is an explicit run.
.PHONY: link-sms-acceptance-test
link-sms-acceptance-test: tools/link_sms_acceptance.py tools/link_sms_acceptance_support.py tools/link_sms_fixtures.py tests/test_link_sms_acceptance.py tools/link_sms_voice_recovery.py tools/link_sms_voice_coexistence.py tests/test_link_sms_voice_recovery.py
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
