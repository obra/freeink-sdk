#!/bin/sh
set -eu
cd "$(dirname "$0")"
BUILD_DIR=$(mktemp -d "${TMPDIR:-/tmp}/freeink-metalio-plus.XXXXXX")
trap 'rm -rf "$BUILD_DIR"' EXIT
c++ -std=c++17 -Wall -Wextra -Wno-unused-parameter -fsanitize=address,undefined -fno-sanitize-recover=all \
  -DFREEINK_DEVICE_METALIO_EINK4_PLUS=1 -DARDUINO_USB_CDC_ON_BOOT=1 \
  -Imetalio_stubs -I../../include -I../../../BoardConfig/include \
  test_metalio_plus.cpp ../../src/InputManager.cpp -o "$BUILD_DIR/test_metalio_plus"
"$BUILD_DIR/test_metalio_plus"
