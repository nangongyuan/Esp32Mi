#!/usr/bin/env bash
# Build (and optionally flash) Esp32Mi.
#
#   tools/flash.sh --build-only     compile only, print flash/RAM usage
#   tools/flash.sh                  compile + upload to the default port (COM3)
#   tools/flash.sh COM5             compile + upload to COM5
#   tools/flash.sh --monitor        compile + upload, then open a 115200 serial monitor
#
# Why no download-mode dance: this build uses USBMode=hwcdc, i.e. the ESP32-S3 USB-Serial-JTAG
# peripheral stays enumerated as a normal COM port and esptool can reset the chip over it. The
# port therefore never disappears, unlike a TinyUSB CDC build. If the chip is wedged anyway,
# hold BOOT for 3 s on a running firmware (it sets RTC_CNTL_FORCE_DOWNLOAD_BOOT and resets), or
# hold BOOT + tap reset.
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SKETCH="$ROOT"          # arduino-cli needs dir name == main .ino name (Esp32Mi)
BUILD="$ROOT/build"
PORT=""
BUILD_ONLY=0
MONITOR=0

# Prefer the arduino-cli shipped with the project, then a global install.
CLI="${ARDUINO_CLI:-}"
if [[ -z $CLI ]]; then
  if [[ -x "$ROOT/tools/bin/arduino-cli.exe" ]]; then CLI="$ROOT/tools/bin/arduino-cli.exe"
  elif [[ -x "$ROOT/tools/bin/arduino-cli" ]]; then CLI="$ROOT/tools/bin/arduino-cli"
  else CLI="arduino-cli"; fi
fi

while [[ $# -gt 0 ]]; do
  case "$1" in
    --build-only) BUILD_ONLY=1 ;;
    --monitor) MONITOR=1 ;;
    --port) PORT="${2:-}"; shift ;;
    -h|--help) sed -n '2,18p' "${BASH_SOURCE[0]}"; exit 0 ;;
    -*) echo "unknown flag: $1"; exit 2 ;;
    *) PORT="$1" ;;
  esac
  shift
done

if ! command -v "$CLI" >/dev/null 2>&1 && [[ ! -x $CLI ]]; then
  echo "arduino-cli not found. Set ARDUINO_CLI=/path/to/arduino-cli." >&2
  exit 1
fi

# hwcdc: the hardware USB-Serial-JTAG peripheral is the console, so the COM port survives a
# crash and esptool can always reach the ROM. Partition table comes from ./partitions.csv.
FQBN="esp32:esp32:esp32s3:USBMode=hwcdc,CDCOnBoot=cdc,FlashSize=16M,PSRAM=opi"

echo "== build  $FQBN"
mkdir -p "$BUILD"
# upload.maximum_size comes from the *menu* scheme (1.25 MB with the default 4 MB table), while
# partitions.csv gives app0 6 MB. Override the property so the size check matches the real
# partition instead of refusing a perfectly healthy 2 MB image later on.
# --build-path keeps the object files between runs: arduino-cli's default cache is a temp
# directory that gets thrown away, which turned every build into a 40+ minute core rebuild.
# Only the .bin/.elf in $BUILD are what esptool consumes, so artifacts and objects can live apart.
mkdir -p "$ROOT/.tmp/abuild"
"$CLI" compile -b "$FQBN" --build-path "$ROOT/.tmp/abuild" --output-dir "$BUILD" \
  --warnings default --build-property "upload.maximum_size=6291456" "$SKETCH"

[[ $BUILD_ONLY == 1 ]] && { echo "== build only, artifacts in $BUILD"; exit 0; }

if [[ -z $PORT ]]; then
  PORT="$(python - <<'PY'
import winreg
try:
    k = winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r"HARDWARE\DEVICEMAP\SERIALCOMM")
except OSError:
    raise SystemExit
out, i = [], 0
while True:
    try:
        _, v, _ = winreg.EnumValue(k, i)
    except OSError:
        break
    out.append(v)
    i += 1
print(out[0] if out else "")
PY
)"
  PORT="${PORT:-COM3}"
fi

echo "== upload to $PORT"
"$CLI" upload -b "$FQBN" -p "$PORT" --input-dir "$BUILD" "$SKETCH"
echo "== done. serial console: 115200 on $PORT ('help' for commands)"

if [[ $MONITOR == 1 ]]; then
  "$CLI" monitor -b "$FQBN" -p "$PORT" --config baudrate=115200
fi
