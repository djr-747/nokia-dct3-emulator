# Test-only link overlay. Use fresh OBJDIR and OUT_DIR under the SSD TMPDIR.
# make -f Makefile -f tests/web_reset_probe.mk WEB_COSIM=1 WEB_FW= \
#   OBJDIR="$TMPDIR/obj" OUT_DIR="$TMPDIR/module" "$TMPDIR/module/dct3.js"
# node tests/test_runner_parity.mjs --web "$TMPDIR/module" --reset-probe
ifeq ($(strip $(TMPDIR)),)
$(error Set TMPDIR for the reset probe)
endif
ifeq ($(filter $(abspath $(TMPDIR))/%,$(abspath $(OUT_JS))),)
$(error The reset probe needs a separate OUT_DIR under TMPDIR)
endif
APP_OBJS += $(OBJDIR)/tests/web_reset_probe.o
LDFLAGS += -Wl,--wrap=machine_tick -Wl,--wrap=harness_init
$(OUT_JS): $(OBJDIR)/tests/web_reset_probe.o
$(OBJDIR)/tests/web_reset_probe.o: tests/web_reset_probe.c $(APP_HDRS)
	@mkdir -p $(dir $@)
	$(EMCC) $(CFLAGS) -c $< -o $@
