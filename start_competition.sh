#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CONFIG_FILE="${SCRIPT_DIR}/config/competition.yaml"
EXTRA_ARGS=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    -c|--config)
      if [[ $# -lt 2 ]]; then
        echo "Missing value for $1" >&2
        exit 1
      fi
      CONFIG_FILE="$2"
      shift 2
      ;;
    *)
      EXTRA_ARGS+=("$1")
      shift
      ;;
  esac
done

if [[ ! -f "${CONFIG_FILE}" ]]; then
  echo "Config file not found: ${CONFIG_FILE}" >&2
  exit 1
fi

export DEV_WS="${SCRIPT_DIR}"

source_setup() {
  local setup_file="$1"
  if [[ -f "${setup_file}" ]]; then
    set +u
    source "${setup_file}"
    set -u
  fi
}

source_setup /opt/ros/humble/setup.bash

if [[ -f "${SCRIPT_DIR}/install/setup.bash" ]]; then
  source_setup "${SCRIPT_DIR}/install/setup.bash"
else
  echo "Warning: ${SCRIPT_DIR}/install/setup.bash not found. Run colcon build first." >&2
fi

echo "Starting competition_bringup"
echo "Using config: ${CONFIG_FILE}"

# Export PWM channel for ultrasonic servo (pin 37 = GPIO28 = PWM2 hardware).
# Shipped ServoDriver does not auto-export; channel unexports on reboot.
if [[ ! -d /sys/class/pwm/pwmchip2/pwm0 ]] && [[ -w /sys/class/pwm/pwmchip2/export ]]; then
  echo 0 > /sys/class/pwm/pwmchip2/export 2>/dev/null || echo "Warning: PWM2 channel export failed" >&2
fi

ros2 launch competition_bringup competition_bringup.launch.py \
  params_file:="${CONFIG_FILE}" \
  "${EXTRA_ARGS[@]}"
