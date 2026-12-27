MU4_CONTROLLER_TEST_SRCS := tests/test_mu4_controller.c $(C54X_ACCIF_SRC) src/models/5510/keymap.c
build/dct3_test_mu4_controller: $(MU4_CONTROLLER_TEST_SRCS) $(APP_HDRS) Makefile mk/mu4.mk
	@mkdir -p "$(@D)"
	$(GUI_CC) -std=gnu11 -O2 -Wall -Wextra -Isrc -UNDEBUG $(MU4_CONTROLLER_TEST_SRCS) -lm -o "$@"

.PHONY: mu4-controller-test
mu4-controller-test: build/dct3_test_mu4_controller
	$<
test: mu4-controller-test

# Replay local controller images against a fresh test volume. On Linux
# compare the actual worker with the inline device at each board tick.
ifeq ($(HOST_OS),Linux)
MU4_WORKER_SRC := $(DSP_C54X_DIR)/mu4/worker.c
MU4_GUI_FLAGS := -DDCT3_MU4_WORKER -pthread
endif
MU4_MSP430_TEST_SRCS := tests/test_mu4_msp430.c $(DSP_C54X_DIR)/dsp54_accif.c \
    $(C54X_MU4_SRCS) $(MU4_WORKER_SRC) src/models/5510/keymap.c
build/dct3_test_mu4_msp430: $(MU4_MSP430_TEST_SRCS) $(APP_HDRS) Makefile mk/mu4.mk
	@mkdir -p "$(@D)"
	$(GUI_CC) -std=gnu11 -O2 -Wall -Wextra -Isrc -UNDEBUG $(MU4_GUI_FLAGS) $(MU4_MSP430_TEST_SRCS) -lm -o "$@"

# Use revision-local images first, then the shared MU4 directory.
MU4_TEST_ROOT := $(patsubst %/,%,$(MU4_TEST_DIR))
MU4_TEST_DIRS := $(MU4_TEST_ROOT)
ifneq ($(filter R060 R061,$(notdir $(MU4_TEST_ROOT))),)
MU4_TEST_DIRS += $(MU4_TEST_ROOT)/..
endif
mu4_test_image = $(firstword $(wildcard $(addsuffix /$(1),$(MU4_TEST_DIRS))))

.PHONY: mu4-msp430-test
mu4-msp430-test: MU4_MSP430 ?= $(call mu4_test_image,U301_MSP430.bin)
mu4-msp430-test: MU4_MASKROM ?= $(call mu4_test_image,maskrom.bin)
mu4-msp430-test: build/dct3_test_mu4_msp430
	@test -r "$(MU4_MSP430)" || { echo "Supply MU4_MSP430=/path/to/U301_MSP430.bin" >&2; exit 2; }
	@set -eu; dir=$$(mktemp -d); trap 'rm -f -- "$$dir/demo.pages"; rmdir -- "$$dir"' EXIT; \
	    python3 tools/dsp/mu4_demo.py "$(MU4_TEST_DIR)" "$$dir/demo.pages"; \
	    $< "$(MU4_TEST_DIR)/ResidentBoot.bin" "$$dir/demo.pages" "$(MU4_MSP430)" \
	        "$(MU4_MASKROM)" "$(MU4_TEST_DIR)/FactoryNAND.pages.bin"

# The native worker owns an independent board. Both DSPs use the same
# immutable decoder and execution code in the ordinary GUI link.
ifeq ($(HOST_OS),Linux)
MU4_WORKER_TEST_SRCS := tests/test_mu4_worker.c $(DSP_C54X_DIR)/dsp54_accif.c \
    $(C54X_MU4_SRCS) $(MU4_WORKER_SRC)
build/dct3_test_mu4_worker: $(MU4_WORKER_TEST_SRCS) $(APP_HDRS) Makefile mk/mu4.mk
	@mkdir -p "$(@D)"
	$(GUI_CC) -std=gnu11 -O2 -Wall -Isrc $(MU4_GUI_FLAGS) -UNDEBUG $(MU4_WORKER_TEST_SRCS) -lm -o "$@"

.PHONY: mu4-worker-test
mu4-worker-test: build/dct3_test_mu4_worker
	@set -eu; dir=$$(mktemp -d); trap 'rm -f -- "$$dir/demo.pages"; rmdir -- "$$dir"' EXIT; \
	    python3 tools/dsp/mu4_demo.py "$(MU4_TEST_DIR)" "$$dir/demo.pages"; \
	    $< "$(MU4_TEST_DIR)/ResidentBoot.bin" "$$dir/demo.pages"
endif
