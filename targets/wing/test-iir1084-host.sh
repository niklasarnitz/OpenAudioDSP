#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
set -eu

wing=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
root=$(CDPATH= cd -- "$wing/../.." && pwd)
build=$(mktemp -d "${TMPDIR:-/tmp}/openaudiodsp-wing-iir1084.XXXXXX")
trap 'rm -rf "$build"' EXIT

"${CC:-cc}" -std=c99 -O2 -Wall -Wextra -Werror -Wno-unknown-pragmas -ffp-contract=off \
    -DWING_DSP=1 -I"$root/include" "$wing/iir1084.c" "$wing/iir1084_test.c" \
    "$root/src/mixer/eq1084.c" -lm -o "$build/iir1084"
"$build/iir1084"
