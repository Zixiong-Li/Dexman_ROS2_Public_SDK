#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
RULE_SRC="${SCRIPT_DIR}/99-sri-ftsensor.rules"
RULE_DST="/etc/udev/rules.d/99-sri-ftsensor.rules"

if [[ ! -f "${RULE_SRC}" ]]; then
  echo "error: missing ${RULE_SRC}" >&2
  exit 1
fi

run() {
  if [[ "${EUID}" -eq 0 ]]; then
    "$@"
  else
    sudo "$@"
  fi
}

run install -m 0644 "${RULE_SRC}" "${RULE_DST}"
run udevadm control --reload-rules
run udevadm trigger

echo "installed ${RULE_DST}"
echo "reload+trigger done. unplug/replug the FT adapters if /dev/left_sri or /dev/right_sri did not appear."
