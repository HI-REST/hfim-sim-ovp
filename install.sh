#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 HI-REST and the HFIM contributors
# SPDX-License-Identifier: MIT
# Native install of hfim-sim-ovp: build HFIM's OVP driver against the
# OVP/Imperas SDK of this host and install it under $HFIM_SIM_OVP.
#
#   HFIM_RUNTIME=native IMPERAS_HOME=/path/to/sdk hfim sim install --path <this dir>
#
# Nothing of the SDK is copied: the driver links its runtime from
# IMPERAS_HOME when it runs.
set -euo pipefail
cd "$(dirname "$0")"

: "${HFIM_SIM_OVP:?HFIM_SIM_OVP is the install prefix; hfim sim install sets it}"
if [ -z "${IMPERAS_HOME:-}" ] || [ ! -f "$IMPERAS_HOME/ImpPublic/include/host/op/op.h" ]; then
    echo "hfim-sim-ovp: IMPERAS_HOME must name the installed OVP/Imperas SDK" \
         "(it needs ImpPublic/include/host/op/op.h); got '${IMPERAS_HOME:-}'." >&2
    exit 1
fi
if [ ! -f "$IMPERAS_HOME/bin/Linux64/libRuntimeLoader.so" ]; then
    echo "hfim-sim-ovp: $IMPERAS_HOME/bin/Linux64/libRuntimeLoader.so is missing;" \
         "this SDK cannot link the driver." >&2
    exit 1
fi

make clean >/dev/null
make IMPERAS_HOME="$IMPERAS_HOME"
make install IMPERAS_HOME="$IMPERAS_HOME" PREFIX="$HFIM_SIM_OVP"
install -m 0644 manifest.yaml PROTOCOL.md NOTICE.md "$HFIM_SIM_OVP/"
echo "hfim-sim-ovp: driver installed at $HFIM_SIM_OVP/bin/hfim-ovp-driver"
