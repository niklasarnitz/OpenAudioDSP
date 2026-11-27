#!/bin/sh
set -eu

root=$(CDPATH= cd -- "$(dirname -- "$0")/../.." && pwd)
build=$(mktemp -d "${TMPDIR:-/tmp}/openaudiodsp-host.XXXXXX")
trap 'rm -rf "$build"' EXIT
trap 'exit 1' HUP INT TERM

for kernel in fader gate compressor eq1084 eqp1a dbx160; do
    extra=
    # the 160 test also runs the stock batch, as DSP1 does
    [ "$kernel" = dbx160 ] && extra="$root/src/mixer/compressor.c"
    # CFLAGS intentionally splits into compiler arguments.
    "${CC:-cc}" -std=c99 -pedantic-errors -Wall -Wextra -Werror -Wno-unknown-pragmas \
        ${CFLAGS:--O2} -ffp-contract=off -UNDEBUG -I"$root/include" \
        "$root/src/mixer/$kernel.c" $extra "$root/tests/host/test_$kernel.c" \
        -lm -o "$build/test_$kernel"
    "$build/test_$kernel"
done

target="$root/targets/x32/dsp1/src"
"${CC:-cc}" -std=c99 -pedantic-errors -Wall -Wextra -Werror -Wno-unknown-pragmas \
    ${CFLAGS:--O2} -ffp-contract=off -UNDEBUG -I"$root/include" -I"$target" -I"$root/src/mixer" \
    "$root/src/mixer/eq1084.c" "$target/channel_eq1084.c" \
    "$root/tests/host/test_channel_eq1084.c" -lm -o "$build/test_channel_eq1084"
"$build/test_channel_eq1084"

"${CC:-cc}" -std=c99 -pedantic-errors -Wall -Wextra -Werror -Wno-unknown-pragmas \
    ${CFLAGS:--O2} -ffp-contract=off -UNDEBUG -I"$root/include" -I"$target" -I"$root/src/mixer" \
    "$root/src/mixer/eqp1a.c" "$target/channel_eqp1a.c" \
    "$root/tests/host/test_channel_eqp1a.c" -lm -o "$build/test_channel_eqp1a"
"$build/test_channel_eqp1a"
