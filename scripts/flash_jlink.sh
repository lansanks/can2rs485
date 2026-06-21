#!/usr/bin/env bash
set -euo pipefail

DEVICE="${JLINK_DEVICE:-STM32G431CB}"
INTERFACE="${JLINK_INTERFACE:-SWD}"
SPEED="${JLINK_SPEED:-4000}"
FIRMWARE="${1:-build/DebugMake/stm32_project.elf}"

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
    cat <<EOF
Usage: $0 [firmware.hex|firmware.elf]

Environment overrides:
  JLINK_DEVICE     default: ${DEVICE}
  JLINK_INTERFACE  default: ${INTERFACE}
  JLINK_SPEED      default: ${SPEED}

Examples:
  $0
  $0 build/DebugMake/stm32_project.elf
  JLINK_SPEED=1000 $0
EOF
    exit 0
fi

if ! command -v JLinkExe >/dev/null 2>&1; then
    echo "JLinkExe not found in PATH." >&2
    exit 1
fi

if [[ ! -f "${FIRMWARE}" ]]; then
    echo "Firmware file not found: ${FIRMWARE}" >&2
    echo "Build first, for example: cmake --build build/DebugMake" >&2
    exit 1
fi

FIRMWARE_ABS="$(readlink -f "${FIRMWARE}")"
COMMAND_FILE="$(mktemp)"
trap 'rm -f "${COMMAND_FILE}"' EXIT

cat >"${COMMAND_FILE}" <<EOF
r
h
loadfile ${FIRMWARE_ABS}
r
g
q
EOF

echo "Flashing ${FIRMWARE_ABS}"
echo "J-Link device=${DEVICE}, interface=${INTERFACE}, speed=${SPEED} kHz"

JLinkExe \
    -device "${DEVICE}" \
    -if "${INTERFACE}" \
    -speed "${SPEED}" \
    -autoconnect 1 \
    -CommanderScript "${COMMAND_FILE}"
