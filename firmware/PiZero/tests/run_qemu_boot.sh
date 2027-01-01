#!/bin/sh
# Builds the image with tests/qemu_boot_test.c inside and boots it under QEMU's raspi3b. Prints the log and
# exits 0 on PASS. Usage: tests/run_qemu_boot.sh [build-dir]
# QEMU_ARGS="-icount shift=0" makes an instruction take one cycle, for the CPU meter's figures.
set -e
cd "$(dirname "$0")/.."
B=${1:-build-qemu}
cmake -S . -B "$B" -G Ninja -DPIZERO_BOARD=zero2 -DPIZERO_QEMU_TEST=ON > /dev/null
cmake --build "$B" --target pizero_z4_qemu > "$B/build.log" 2>&1 || { tail -40 "$B/build.log"; exit 1; }
clang --target=aarch64-none-elf -c tests/qemu_boot64.S -o "$B/qemu_boot64.o"
# The ARM toolchain's objcopy does not read 64-bit ELF, so take .text out by its section header.
python3 - "$B/qemu_boot64.o" "$B/qemu_boot64.bin" << 'PY'
import struct, sys
d = open(sys.argv[1], "rb").read()
off, = struct.unpack_from("<Q", d, 0x28)
size, num, names = struct.unpack_from("<3H", d, 0x3A)
heads = [struct.unpack_from("<2I4Q", d, off + i * size) for i in range(num)]
text = next(h for h in heads if d[heads[names][4] + h[0]:].startswith(b".text\0"))
open(sys.argv[2], "wb").write(d[text[4]:text[4] + text[5]])
PY
LOG=${QEMU_LOG:-$B/qemu_boot.log}
: > "$LOG"
qemu-system-aarch64 -M raspi3b -display none -monitor none -no-reboot $QEMU_ARGS -serial "file:$LOG" \
    -device loader,file="$B/qemu_boot64.bin",addr=0x0,force-raw=on \
    -device loader,file="$B/pizero_z4_qemu.img",addr=0x8000,force-raw=on &
Q=$!
for i in $(seq 1 ${QEMU_SECONDS:-90}); do
    sleep 1
    if grep -q "^PASS\|^FAILED\|PANIC\|EXCEPTION" "$LOG" || ! kill -0 $Q 2> /dev/null; then
        break
    fi
done
kill $Q 2> /dev/null || true
cat "$LOG"
grep -q "^PASS" "$LOG"
