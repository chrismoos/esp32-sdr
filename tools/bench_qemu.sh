#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Builds the kernel benchmark and runs it in Espressif's emulator. Needs an exported ESP-IDF environment.
set -euo pipefail
renice -n 19 $$ > /dev/null
taskset -cp "${BENCH_CORES:-2,3}" $$ > /dev/null
root=$(cd "$(dirname "$0")/.." && pwd)
build=${BUILD:-/var/tmp/esp32-sdr-bench}
mkdir -p "$build"
cd "$root/firmware/bench"
{ idf.py -B "$build" -DSDKCONFIG="$build.sdkconfig" reconfigure && ninja -C "$build" -j2; } > "$build.log" 2>&1 || { grep -E " error: |Error" "$build.log" | cut -c1-300 | tail -20; exit 1; }
cd "$build"
python -m esptool --chip esp32s3 merge-bin --pad-to-size 4MB -o flash.bin @flash_args > /dev/null
rm -f serial.log
qemu-system-xtensa -nographic -machine esp32s3 -icount shift=0 -drive file=flash.bin,if=mtd,format=raw \
	-global driver=timer.esp32s3.timg,property=wdt_disable,value=true -serial file:serial.log -monitor none &
pid=$!
trap 'kill $pid 2>/dev/null || true' EXIT
for _ in $(seq 300); do
	grep -q "bench done" serial.log 2>/dev/null && break
	kill -0 $pid 2>/dev/null || break
	sleep 0.2
done
grep -a -A70 "counter:" serial.log || { tail -30 serial.log; exit 1; }
grep -aq "bench done" serial.log && ! grep -aq MISMATCH serial.log
