# The native worker owns an independent board. Both DSPs use the same
# immutable decoder and execution code in the ordinary GUI link.
ifeq ($(HOST_OS),Linux)
MU4_WORKER_SRC := $(DSP_C54X_DIR)/mu4/worker.c
MU4_GUI_FLAGS := -DDCT3_MU4_WORKER -pthread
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
