#!/bin/sh
# Build hub_daemon, hub_fetch, hub_btstack and hub_rf for this Linux host (or for the CPU of CC, a cross
# compiler such as aarch64-linux-gnu-gcc) from the harmony-ng core in core/, with this project's
# IR backend (src/ir_lirc.c) and platform answers (src/platform_linux.h).
#
#   ./build.sh                               # host gcc
#   CC=aarch64-linux-gnu-gcc ./build.sh      # cross compiler
#
# Output: build/output (hub_daemon, hub_fetch, hub_btstack, lib/libbearssl.so.0; hub_rf with a
# core that builds it, harmony-ng#953).
set -eu
HERE=$(cd "$(dirname "$0")" && pwd)
CORE="$HERE/core"
[ -f "$CORE/build/compile_all.sh" ] || {
  echo "core/ is empty: run 'git submodule update --init' first." >&2; exit 1; }
grep -q 'HOST_OUT' "$CORE/build/compile_all.sh" || {
  echo "core/ has no host build target (compile_all.sh host): update the submodule." >&2; exit 1; }

IR_SRC="$HERE/src/ir_lirc.c" \
HOST_OUT="$HERE/build/output" \
EXTRA_CFLAGS="-DHARMONY_PLATFORM_OVERRIDE=\"$HERE/src/platform_linux.h\"" \
  sh "$CORE/build/compile_all.sh" host
echo "[+] Built into build/output ($(git -C "$CORE" describe --tags --always 2>/dev/null || echo core))"
