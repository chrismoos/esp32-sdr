#!/bin/sh
# SPDX-License-Identifier: Apache-2.0
# Builds the board test programs side by side, two jobs each, and checks the linked images.
# Needs an exported ESP-IDF environment. Usage: build.sh [rx|tx]
set -e
root=$(cd "$(dirname "$0")/.." && pwd)
out=${RADIO_BUILD_DIR:-/var/tmp/esp32-sdr-driver}

build_one() {
	dir=$out/$1
	mkdir -p "$dir"
	if ! {
		{ [ -f "$dir/build.ninja" ] ||
			nice cmake -G Ninja -DIDF_TARGET=esp32s3 -DSDKCONFIG="$dir/sdkconfig" -DCCACHE_ENABLE=0 \
				-S "$root/tests/boards/$1" -B "$dir"; } && nice ninja -C "$dir" -j 2
	} >"$dir/build.log" 2>&1; then
		grep -E 'error|Error|FAILED|undefined|ASSERT' "$dir/build.log" | head -30
		echo "build: FAIL $1, see $dir/build.log"
		return 1
	fi
	grep -E '(components/esp32_radio|tests/boards).*warning' "$dir/build.log" || true
	python3 "$root/tools/check_image.py" "$dir/radio_test_$1.elf"
}

if [ $# -gt 0 ]; then
	build_one "$1"
	exit
fi
build_one rx & rx=$!
build_one tx & tx=$!
status=0
wait $rx || status=1
wait $tx || status=1
exit $status
