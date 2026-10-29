#!/usr/bin/env bash
set -euo pipefail
package_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo="$HOME/msqto_sitl/betaflight"
expected=4fc1520c5a5decddc8ef07ad57c0e766ea8747ba
actual="$(git -C "$repo" rev-parse HEAD)"
if [[ "$actual" != "$expected" ]]; then
  echo "Firmware source revision changed: $actual. Review the packet/frame adapter before using it."
  exit 1
fi
mkdir -p "$package_dir/runtime"
if [[ ! -e "$package_dir/runtime/eeprom.bin" && -f "$repo/eeprom.bin" ]]; then
  cp -- "$repo/eeprom.bin" "$package_dir/runtime/eeprom.bin"
fi
cd -- "$package_dir/runtime"
exec "$repo/obj/main/betaflight_SITL_SITL_GAZEBO.elf"
