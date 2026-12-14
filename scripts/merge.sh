#!/usr/bin/env bash
# One flashable image at offset 0 for the ESP32-CAM (original ESP32: bootloader at 0x1000)
# -> docs/firmware/esp32-cam-tx.bin + version.json. Run after `pio run` in esp32-cam-tx/.
set -euo pipefail
cd "$(dirname "$0")/.."
B=esp32-cam-tx/.pio/build/esp32cam
BOOT_APP0=$(ls ~/.platformio/packages/framework-arduinoespressif32/tools/partitions/boot_app0.bin)
OUT=docs/firmware/esp32-cam-tx.bin
mkdir -p docs/firmware
python3 -m esptool --chip esp32 merge-bin -o "$OUT" \
  0x1000 "$B/bootloader.bin" 0x8000 "$B/partitions.bin" 0xe000 "$BOOT_APP0" 0x10000 "$B/firmware.bin"
COMMIT=$(git rev-parse --short HEAD 2>/dev/null || echo local)
printf '{"commit":"%s","date":"%s","size":%s}\n' "$COMMIT" "$(date -u +%Y-%m-%d)" "$(stat -c %s "$OUT")" > docs/firmware/version.json
echo "wrote $OUT"
