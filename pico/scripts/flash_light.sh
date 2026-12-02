#!/usr/bin/env bash
# One-time (and recovery) install of the light controller over SWD:
#   partition table at 0, light_bridge in slot A, slot B invalidated.
# The settings sector (0x1FF000: drone id, calibration) is not touched.
#
#   ./pico/scripts/flash_light.sh build/pico [probe-serial]
#
# Needs light_pt.bin and light_bridge.bin from `cmake --build <dir> --target
# light_bridge light_pt`. Afterwards the board updates over Wi-Fi with
# light_bridge_ota.bin. Do not `program` light_bridge.elf with OpenOCD on a
# partitioned board: it links at 0x10000000 and would overwrite the table.
set -euo pipefail
BUILD="${1:?usage: flash_light.sh <build dir> [probe serial]}"
SERIAL="${2:-}"
OPENOCD="${OPENOCD:-$HOME/pico/openocd-install/bin/openocd}"
SCRIPTS="${OPENOCD_SCRIPTS:-$HOME/pico/openocd-install/share/openocd/scripts}"
PT="$BUILD/light_pt.bin"
APP="$BUILD/light_bridge.bin"
for f in "$PT" "$APP"; do [ -f "$f" ] || { echo "missing $f" >&2; exit 1; }; done
SEL=()
[ -n "$SERIAL" ] && SEL=(-c "adapter serial $SERIAL")
exec "$OPENOCD" -s "$SCRIPTS" -f interface/cmsis-dap.cfg "${SEL[@]}" -c "adapter speed 5000" \
  -f target/rp2350.cfg \
  -c "init; reset halt" \
  -c "flash erase_address 0x10000000 0x2000" \
  -c "flash write_image $PT 0x10000000 bin" \
  -c "flash write_image erase $APP 0x10002000 bin" \
  -c "flash erase_address 0x100f2000 0x1000" \
  -c "verify_image $PT 0x10000000 bin" \
  -c "verify_image $APP 0x10002000 bin" \
  -c "reset run; shutdown"
