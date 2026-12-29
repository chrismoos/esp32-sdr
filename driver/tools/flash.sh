#!/bin/sh
# SPDX-License-Identifier: Apache-2.0
# Usage: flash.sh [rx|tx], with an exported ESP-IDF environment. Writes the test programs, one board after the other, after a check of the MAC addresses.
only=$1
root=$(cd "$(dirname "$0")/.." && pwd)
out=${RADIO_BUILD_DIR:-/var/tmp/esp32-sdr-driver}
ports=$(cd "$root/tests/boards" && python3 -c "
import boards
rx, tx = boards.port_path('rx'), boards.port_path('tx')
boards.check_ports(rx, tx)
print(rx, tx)") || exit 1
set -- $ports
one() {
	echo "$(date '+%F %T') flash $1" >>"$out/resets.log"
	sync "$out/resets.log"
	cd "$out/$1" && timeout 90 python3 -m esptool --chip esp32s3 -p "$2" write-flash @flash_args >"$out/flash_$1.log" 2>&1 ||
		{ echo "FAIL flash $1"; tail -5 "$out/flash_$1.log"; exit 1; }
}
case ${only:-both} in
rx) one rx "$1" ;;
tx) one tx "$2" ;;
both) one rx "$1" && one tx "$2" ;;
esac && echo "flash: PASS"
