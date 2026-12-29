#!/usr/bin/env bash

set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# CONFIGURE

cmake \
    -S "$HERE" \
    -B "$HERE/build" \
    -DCMAKE_BUILD_TYPE=Release

# BUILD

cmake \
    --build "$HERE/build" \
    -j 2

# INSTALL

cmake \
    --install "$HERE/build" \
    --prefix "$HOME/.gz/gui/plugins"

echo "Installed: $HOME/.gz/gui/plugins/libDeliveryDualView.so"