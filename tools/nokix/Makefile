CC      ?= gcc
CFLAGS  ?= -O2 -Wall -Wextra -std=c11
LDLIBS   = -lregina

nokix: nokix.c ../../src/models/mcu_id.h ../mcu_names.h
	$(CC) $(CFLAGS) -o $@ $< $(LDLIBS)

clean:
	rm -f nokix

.PHONY: clean
