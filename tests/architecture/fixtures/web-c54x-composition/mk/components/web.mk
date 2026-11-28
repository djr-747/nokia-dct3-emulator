# Fixture web composition: must not name native-only C54x TUs.
COMP_MAD2_DSP := \
    src/dsp/hle/rom4.c \
    src/dsp/c54x/bridge.c

WEBAPP_SRCS := $(COMP_MAD2_DSP)
