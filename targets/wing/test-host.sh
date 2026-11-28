#!/bin/sh
# SPDX-License-Identifier: GPL-3.0-only
set -eu

wing=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
root=$wing/../..
fx=$root/src/effects
if [ ! -f "$root/include/openaudiodsp/eq.h" ]; then
    echo 'WING strips require the shared kernels from OpenAudioDSP PR #1' >&2
    exit 1
fi
# sport.c's PLL setting is only right for the CLKIN the board profile declares.
clkin=$(sed -n 's/^#define WING_CLKIN_HZ \([0-9][0-9]*\)$/\1/p' "$wing/profile.h")
if ! grep -q "^  \"clkin_hz\": $clkin,\$" "$wing/dsp_board_profile.json"; then
    echo "WING_CLKIN_HZ ($clkin) differs from the board profile's clkin_hz" >&2
    exit 1
fi
build=$(mktemp -d "${TMPDIR:-/tmp}/openaudiodsp-wing.XXXXXX")
trap 'rm -rf "$build"' EXIT

# The host cannot run ADI EQ; abort rather than silently emulating it.
cat > "$build/filter.h" <<'EOF'
#include <stdlib.h>
static inline void biquad_trans(float *x, const float *c, float *s, int n, int bands) { abort(); }
EOF
for header in matrix vector stats window; do touch "$build/$header.h"; done
cat > "$build/builtins.h" <<'EOF'
inline float fclipf(float x, float limit) { return x > limit ? limit : x < -limit ? -limit : x; }
EOF
for kernel in gate compressor eq; do
    "${CC:-cc}" -O2 -Dpm= -I"$root/include" -I"$build" \
        -c "$root/src/mixer/$kernel.c" -o "$build/$kernel.o"
done

for dsp in 1 2 3 4; do
    set --
    if [ "$dsp" != 4 ]; then
        set -- -I"$root/include" "$wing/strips.cpp" "$build/gate.o" "$build/compressor.o" "$build/eq.o"
    else
        set -- -I"$build" -I"$wing" -I"$fx" "$wing/overdrive.cpp" "$fx/fxBase.cpp" "$fx/fxOverdrive.cpp"
    fi
    "${CC:-cc}" -std=c99 -O2 -DWING_DSP="$dsp" -c "$wing/runtime.c" -o "$build/runtime.o"
    "${CXX:-c++}" -O2 -Dpm= -DWING_TEST_HOST -DWING_DSP="$dsp" \
        "$wing/audio.cpp" "$wing/audio_test.cpp" "$build/runtime.o" "$@" -lm -o "$build/dsp$dsp"
    "$build/dsp$dsp"
    printf 'DSP%s WING block and WDSP vectors passed\n' "$dsp"
done
