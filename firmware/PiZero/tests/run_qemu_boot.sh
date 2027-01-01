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
# A fresh card, started from twice: the second start must find what the first one saved.
F=$B/fatfs
cc -O1 -DFATFS_TEST_MKFS=1 -I"$F" -o "$B/mkcard" tests/mkcard.c "$F/ff.c" "$F/ffunicode.c"
"$B/mkcard" "$B/card.img" boot/config_card.txt

start() {
LOG=$1
CARD=$2
shift 2
: > "$LOG"
qemu-system-aarch64 -M raspi3b -display none -monitor none -no-reboot $QEMU_ARGS "$@" -serial "file:$LOG" \
    -drive "file=$CARD,if=sd,format=raw" \
    -device at24c-eeprom,bus=i2c-bus.1,address=0x50,rom-size=32768 \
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
wait $Q 2> /dev/null || true
cat "$LOG"
grep -q "^PASS" "$LOG"
}
# Beside it, a card with no file system on it: everything works, and settings last until the restart.
dd if=/dev/zero of="$B/blank.img" bs=1048576 count=64 2> /dev/null
start "${LOG%.log}_blank.log" "$B/blank.img" > /dev/null &
BLANK=$!
# And one where an instruction takes 4 ns, so that the PWM's edges come when the timer says.
"$B/mkcard" "$B/card_exact.img" boot/config_card.txt
start "${LOG%.log}_exact.log" "$B/card_exact.img" -icount shift=2 \
    -device loader,addr=0x01F00020,data=1,data-len=4 > /dev/null &
EXACT=$!
# And one that starts as the firmware update drive, with the marker a restart into it leaves in RAM.
"$B/mkcard" "$B/card_drive.img" boot/config_card.txt
start "${LOG%.log}_drive.log" "$B/card_drive.img" \
    -device loader,addr=0x01F00010,data=0xAAAFBBAB55504454,data-len=8 > /dev/null &
DRIVE=$!
BAD=0
(start "$LOG" "$B/card.img") && (start "${LOG%.log}2.log" "$B/card.img") || BAD=1
wait $BLANK || { cat "${LOG%.log}_blank.log"; BAD=1; }
wait $EXACT || { cat "${LOG%.log}_exact.log"; BAD=1; }
wait $DRIVE || { cat "${LOG%.log}_drive.log"; BAD=1; }
[ $BAD -eq 0 ]
grep "PWM\|^PASS" "${LOG%.log}_exact.log"
grep "no usable card\|^PASS" "${LOG%.log}_blank.log"
# What is on the card, read with the host's FatFs: the kernel sent, and a settings file of the right size.
"$B/mkcard" -x "$B/card.img" kernel.img "$B/card_kernel.img"
"$B/mkcard" -x "$B/card.img" dspi-settings.dat "$B/card_settings.dat"
[ "$(wc -c < "$B/card_kernel.img")" -eq 300001 ] && [ "$(wc -c < "$B/card_settings.dat")" -eq 262144 ]
# macOS's own check of the file system the firmware wrote to.
if [ -x /sbin/fsck_msdos ]; then
    START=$(python3 -c "import sys; print(int.from_bytes(open(sys.argv[1], 'rb').read(512)[454:458], 'little'))" "$B/card.img")
    dd if="$B/card.img" of="$B/card_part.img" bs=512 skip="$START" 2> /dev/null
    /sbin/fsck_msdos -n "$B/card_part.img"
fi
"$B/mkcard" -x "$B/card_drive.img" kernel.img "$B/drive_kernel.img"
head -c 200001 "$B/pizero_z4_qemu.img" | cmp - "$B/drive_kernel.img"
echo "PASS: two starts on one card, one on a blank card, one with exact time, one as the update drive"
