# SPDX-FileCopyrightText: 2026 HI-REST and the HFIM contributors
# SPDX-License-Identifier: MIT

# Build HFIM's OVP runtime driver against an installed OVP/Imperas SDK.
#
#   make IMPERAS_HOME=/path/to/sdk          # -> build/hfim-ovp-driver
#   make install PREFIX=/path/to/package     # -> $(PREFIX)/bin/hfim-ovp-driver
#
# The SDK is the execution host's; nothing from it is copied into this
# tree or into the installed package. The driver finds the runtime library
# through IMPERAS_HOME at run time (see manifest.yaml env).

ifndef IMPERAS_HOME
  $(error IMPERAS_HOME is not set: point it at the installed OVP/Imperas SDK)
endif
IMPERAS_ARCH ?= Linux64

CC      ?= gcc
CFLAGS  ?= -O2
CFLAGS  += -Wall -Werror -std=gnu11 -m64 -fPIC -I$(IMPERAS_HOME)/ImpPublic/include/host
LDFLAGS += -m64 -L$(IMPERAS_HOME)/bin/$(IMPERAS_ARCH) -lRuntimeLoader

BUILD   := build
DRIVER  := $(BUILD)/hfim-ovp-driver
PREFIX  ?= $(BUILD)/package

all: $(DRIVER)

$(DRIVER): driver/hfim_ovp_driver.c
	@mkdir -p $(BUILD)
	$(CC) $(CFLAGS) -o $@ $< $(LDFLAGS)

install: $(DRIVER)
	install -d $(PREFIX)/bin
	install -m 0755 $(DRIVER) $(PREFIX)/bin/hfim-ovp-driver

clean:
	rm -rf $(BUILD)

.PHONY: all install clean
