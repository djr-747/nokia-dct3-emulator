# Shared by GUI, trace, link tools and native protocol tests. Linux uses
# pkg-config development libraries; Darwin uses Homebrew OpenSSL.
HOST_OS := $(if $(HOST_OS),$(HOST_OS),$(shell uname -s))
LINK_QUIC_INC := -Ithird_party/jsmn -Ithird_party/quicly/include -Ithird_party/picotls/include -Ithird_party/klib
ifeq ($(HOST_OS),Darwin)
ifeq ($(origin CC),default)
CC := clang
endif
OPENSSL_PREFIX ?= $(shell brew --prefix openssl@3 2>/dev/null)
NATIVE_OPENSSL_MODE := system
NATIVE_OPENSSL_INCLUDE_ROOT := $(OPENSSL_PREFIX)/include
NATIVE_OPENSSL_LIBRARY_ROOT := $(OPENSSL_PREFIX)/lib
LINK_CRYPTO_INC := -I$(OPENSSL_PREFIX)/include
LINK_CRYPTO_LIBS := -L$(OPENSSL_PREFIX)/lib -lcrypto
LINK_NET_LIBS := $(LINK_CRYPTO_LIBS)
LINK_NET_DEPS :=
# Headless LTO builds omit the GUI timeline sink.
NATIVE_TIMELINE_LDFLAGS := -Wl,-U,_dct3_mt_timeline_note
# A fixture may omit the weak COBBA producer observer.
NATIVE_COBBA_EDGE_LDFLAGS := -Wl,-U,_dsp54_diag_edge_cobba_producer_word
NATIVE_LTO := -flto
NATIVE_PLATFORM_CFLAGS := -D_DARWIN_C_SOURCE -DHAVE_STRLCPY -Ithird_party/compat/darwin
NATIVE_PLATFORM_HEADERS := third_party/compat/darwin/endian.h
NATIVE_LAYOUT_FLAGS :=
else
NATIVE_OPENSSL_MODE := system
NATIVE_OPENSSL_INCLUDE_ROOT := $(shell pkg-config --variable=includedir libcrypto 2>/dev/null)
NATIVE_OPENSSL_LIBRARY_ROOT := $(shell pkg-config --variable=libdir libcrypto 2>/dev/null)
LINK_CRYPTO_INC := $(shell pkg-config --cflags libcrypto 2>/dev/null)
LINK_CRYPTO_LIBS := $(shell pkg-config --libs libcrypto 2>/dev/null)
LINK_NET_LIBS := $(LINK_CRYPTO_LIBS) -lm
LINK_NET_DEPS := 
NATIVE_LTO := -flto=auto
NATIVE_LAYOUT_FLAGS := -fno-reorder-blocks-and-partition
endif
LINK_NET_INC := $(LINK_QUIC_INC) $(LINK_CRYPTO_INC)
TEST_CFLAGS += $(NATIVE_PLATFORM_CFLAGS)
