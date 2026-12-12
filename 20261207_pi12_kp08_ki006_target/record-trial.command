#!/bin/zsh
set -eu
cd -- "$(dirname -- "$0")"
shasum -a 256 -c SHA256SUMS.txt
if (( $# == 0 )); then
  read -r "target?Target temperature in Celsius [32.0]: "
  target="${target:-32.0}"
else
  target="$1"
fi
trial_python="$PWD/../../../261102_XIAO/TEG_scheduler/.venv/bin/python"
ports="$("$trial_python" detect_ports.py "${2:-}" "${3:-}")"
port_lines=("${(@f)ports}")
printf 'ESP32: %s\nnRF52840: %s\n' "${port_lines[1]}" "${port_lines[2]}"
exec "$trial_python" fan_trial.py run pi12_kp08_ki006_target \
  --target-c "$target" --esp "${port_lines[1]}" --nrf "${port_lines[2]}" \
  --baseline-c 41.914 --stable-current-start --baseline-timeout 1500 --output "$PWD/runs" \
  --firmware-bin "$PWD/firmware/pi12_kp08_ki006_target/TEG_Fan_Receiver.ino.bin"
