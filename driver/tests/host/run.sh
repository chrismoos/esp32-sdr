#!/bin/sh
# SPDX-License-Identifier: Apache-2.0
# Builds and runs all host tests side by side.
here=$(cd "$(dirname "$0")" && pwd)
root=$here/../..
src=$root/components/esp32_radio/src
out=${RADIO_BUILD_DIR:-/var/tmp/esp32-sdr-driver}/host
mkdir -p "$out"
flags="-std=gnu11 -O2 -Wall -Wextra -Werror -Wno-int-to-pointer-cast -fsanitize=address,undefined
	-fno-sanitize-recover -I$here -I$here/stubs -iquote $src -I$root/components/esp32_radio/include"

one() {
	name=$1
	shift
	cc $flags -o "$out/test_$name" "$here/test_$name.c" "$@" -lm && timeout 60 "$out/test_$name" || { echo "FAIL $name"; exit 1; }
}

one plan "$src/plan.c" & a=$!
one rx_track "$src/rx_track.c" & b=$!
one rx "$src/rx.c" "$src/rx_track.c" & c=$!
one tx "$src/tx.c" & d=$!
one tx_continuous "$src/tx.c" & g=$!
python3 -B "$here/test_analysis.py" & e=$!
python3 -B "$here/test_boards.py" & f=$!
status=0
for job in $a $b $c $d $e $f $g; do
	wait "$job" || status=1
done
[ $status = 0 ] && echo "host tests: PASS" || echo "host tests: FAIL"
exit $status
