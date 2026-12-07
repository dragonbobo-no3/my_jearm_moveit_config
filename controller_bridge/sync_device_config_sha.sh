#!/usr/bin/env bash
# Sync DeviceConfig.yaml / BusConfig.yaml SHA-256 from 192.168.0.99 to:
#   1. Local ROS 2 config (config/hardware_mk2.yaml)
#   2. Local plugin source (controller_bridge/mk2_control_plugin.c & example json)
#   3. Remote bridge policy (/home/robot/Work/system/robot_config_new_left/mk2_control_bridge.json)
#   4. Remote compiled plugin (libMK2PhysicalControl.so, rebuilt & atomically installed)
#
# Usage:
#   bash /home/test/ros2_ws/src/my_jearm_moveit_config/controller_bridge/sync_device_config_sha.sh
#
# After running this script, restart RobotMain on 192.168.0.99, then launch MoveIt.

set -euo pipefail

ROBOT_USER="${MK2_ROBOT_USER:-robot}"
ROBOT_HOST="${MK2_ROBOT_HOST:-192.168.0.99}"
REMOTE="${ROBOT_USER}@${ROBOT_HOST}"
PROFILE_ROOT="/home/robot/Work/system/robot_config_new_left"
TARGET_DIR="${PROFILE_ROOT}/control_guarded_physical_diag_20261117_rearm3"

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PKG_DIR="$(cd -- "${SCRIPT_DIR}/.." && pwd)"
HARDWARE_YAML="${PKG_DIR}/config/hardware_mk2.yaml"
PLUGIN_C="${SCRIPT_DIR}/mk2_control_plugin.c"
CORE_C="${SCRIPT_DIR}/mk2_control_core.c"
CORE_H="${SCRIPT_DIR}/mk2_control_core.h"
EXAMPLE_JSON="${SCRIPT_DIR}/mk2_control_bridge.example.json"

CTRL_SOCK="/tmp/ssh_mk2_sync_$$.sock"
SSH_OPTS=(-o "ControlPath=${CTRL_SOCK}" -o ConnectTimeout=5)

cleanup() {
  ssh -O exit -o "ControlPath=${CTRL_SOCK}" "${REMOTE}" >/dev/null 2>&1 || true
  rm -f "${CTRL_SOCK}"
}
trap cleanup EXIT

echo "[1/5] Connecting to ${REMOTE} (enter SSH password once if prompted)..."
# Establish ControlMaster outside command substitution so ControlPersist never holds stdout open.
ssh -o ControlMaster=yes -o "ControlPath=${CTRL_SOCK}" -o ControlPersist=5m -o ConnectTimeout=5 -N -f "${REMOTE}"

HASH_OUT="$(ssh "${SSH_OPTS[@]}" "${REMOTE}" "
  set -euo pipefail
  sha256sum '${PROFILE_ROOT}/DeviceConfig.yaml' '${PROFILE_ROOT}/BusConfig.yaml'
")"

NEW_DEVICE_SHA="$(awk 'NR==1{print $1}' <<< "${HASH_OUT}")"
NEW_BUS_SHA="$(awk 'NR==2{print $1}' <<< "${HASH_OUT}")"

if [[ ! "${NEW_DEVICE_SHA}" =~ ^[0-9a-f]{64}$ ]] || [[ ! "${NEW_BUS_SHA}" =~ ^[0-9a-f]{64}$ ]]; then
  echo "ERROR: Invalid SHA-256 read from remote:" >&2
  echo "${HASH_OUT}" >&2
  exit 1
fi

echo "  DeviceConfig.yaml sha256 = ${NEW_DEVICE_SHA}"
echo "  BusConfig.yaml    sha256 = ${NEW_BUS_SHA}"

echo "[2/5] Updating local ROS 2 config & plugin source..."
python3 - "${HARDWARE_YAML}" "${PLUGIN_C}" "${EXAMPLE_JSON}" "${NEW_DEVICE_SHA}" "${NEW_BUS_SHA}" <<'PY'
import json
import re
import sys
from pathlib import Path

hw_yaml = Path(sys.argv[1])
plugin_c = Path(sys.argv[2])
example_json = Path(sys.argv[3])
new_dev_sha = sys.argv[4]
new_bus_sha = sys.argv[5]

# 1) hardware_mk2.yaml
text = hw_yaml.read_text(encoding="utf-8")
new_text, n = re.subn(r'(?m)^(\s*sha256:\s*)[0-9a-f]{64}(\s*)$', rf'\g<1>{new_dev_sha}\2', text, count=1)
if n != 1:
    raise RuntimeError(f"Failed to update sha256 in {hw_yaml}")
hw_yaml.write_text(new_text, encoding="utf-8")

# 2) mk2_control_plugin.c
text = plugin_c.read_text(encoding="utf-8")
text, n1 = re.subn(
    r'(const char \*device_sha = ")[0-9a-f]{64}(";)',
    rf'\g<1>{new_dev_sha}\2',
    text,
    count=1,
)
text, n2 = re.subn(
    r'(const char \*bus_sha = ")[0-9a-f]{64}(";)',
    rf'\g<1>{new_bus_sha}\2',
    text,
    count=1,
)
if n1 != 1 or n2 != 1:
    raise RuntimeError(f"Failed to update device_sha/bus_sha in {plugin_c} (n1={n1}, n2={n2})")
plugin_c.write_text(text, encoding="utf-8")

# 3) mk2_control_bridge.example.json (best-effort)
if example_json.exists():
    data = json.loads(example_json.read_text(encoding="utf-8"))
    if "device_config_sha256" in data:
        data["device_config_sha256"] = new_dev_sha
        example_json.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")

print("  Updated:", hw_yaml)
print("  Updated:", plugin_c)
if example_json.exists():
    print("  Updated:", example_json)
PY

echo "[3/5] Updating remote mk2_control_bridge.json on ${REMOTE}..."
ssh "${SSH_OPTS[@]}" "${REMOTE}" "
  set -euo pipefail
  BRIDGE_JSON='${PROFILE_ROOT}/mk2_control_bridge.json'
  TS=\$(date +%Y%m%d_%H%M%S)
  cp -a \"\${BRIDGE_JSON}\" \"\${BRIDGE_JSON}.bak_\${TS}\"
  TMP_JSON=\"\${BRIDGE_JSON}.tmp_\$\$\"
  python3 - \"\${BRIDGE_JSON}\" \"\${TMP_JSON}\" '${NEW_DEVICE_SHA}' <<'PY'
import json, sys
from pathlib import Path
src = Path(sys.argv[1])
dst = Path(sys.argv[2])
data = json.loads(src.read_text(encoding='utf-8'))
old = data.get('device_config_sha256', '')
data['device_config_sha256'] = sys.argv[3]
dst.write_text(json.dumps(data, indent=2) + '\n', encoding='utf-8')
print(f'  mk2_control_bridge.json: {old[:12]}... -> {sys.argv[3][:12]}...')
PY
  chmod 644 \"\${TMP_JSON}\"
  mv -f \"\${TMP_JSON}\" \"\${BRIDGE_JSON}\"
"

echo "[4/5] Uploading sources, rebuilding & installing libMK2PhysicalControl.so on ${REMOTE}..."
tar -C "${SCRIPT_DIR}" -cf - mk2_control_core.c mk2_control_core.h mk2_control_plugin.c | \
ssh "${SSH_OPTS[@]}" "${REMOTE}" "
  set -euo pipefail
  STAGE=/home/robot/mk2-sync-build
  rm -rf \"\${STAGE}\"
  mkdir -p \"\${STAGE}\"
  tar -C \"\${STAGE}\" -xf -

  INCLUDE='${PROFILE_ROOT}/internal/include'
  if [[ ! -f \"\${INCLUDE}/HYYRobotInterface.h\" ]]; then
    echo 'ERROR: Missing HYYRobotInterface.h in '\${INCLUDE} >&2
    exit 1
  fi

  JSON_INCLUDE=''
  for cand in /usr/include /home/robot/mk2-physical-build.m5N0JeOa /home/robot/mk2-clean-release-build.gIoApd; do
    if [[ -f \"\${cand}/json-c/json.h\" ]]; then
      JSON_INCLUDE=\"\${cand}\"
      break
    fi
  done
  if [[ -z \"\${JSON_INCLUDE}\" ]]; then
    JSON_H=\$(find /home/robot /usr -name 'json.h' 2>/dev/null | grep 'json-c/json.h' | head -n 1 || true)
    [[ -n \"\${JSON_H}\" ]] && JSON_INCLUDE=\$(dirname \"\$(dirname \"\${JSON_H}\")\")
  fi
  if [[ -z \"\${JSON_INCLUDE}\" ]]; then
    echo 'ERROR: Cannot find json-c/json.h on remote controller' >&2
    exit 1
  fi

  cd \"\${STAGE}\"
  /usr/bin/cc -std=c11 -O2 -Wall -Wextra -Werror -fPIC -shared -pthread \
    -DMK2_SIMULATION_ONLY=0 -DMK2_PHYSICAL_CONTROL=1 -DMK2_PHYSICAL_HANDOVER=0 \
    '-DPROFILE_ROOT=\"${PROFILE_ROOT}\"' \
    -I\"\${INCLUDE}\" -I\"\${JSON_INCLUDE}\" -I. \
    mk2_control_plugin.c mk2_control_core.c \
    -lRobotControl -l:libjson-c.so.5 -lzmq -lcrypto -lm \
    -Wl,-z,defs,-z,relro,-z,now \
    -o \"\${STAGE}/libMK2PhysicalControl.so\"

  nm -D \"\${STAGE}/libMK2PhysicalControl.so\" > \"\${STAGE}/symbols.txt\"
  if grep -Eq ' U (RobotStopRun|RobotPower|RobotPoweroff|ClearRobotError|robot_teach_|recover_robot_)' \"\${STAGE}/symbols.txt\"; then
    echo 'ERROR: Unexpected native mutation interface; refusing artifact' >&2
    exit 1
  fi
  for sym in RobotStop ServoStart ServoJoint ServoEnd RobotStopRecover; do
    grep -Eq \" U \${sym}\$\" \"\${STAGE}/symbols.txt\"
  done
  grep -Eq ' T PluginMain\$' \"\${STAGE}/symbols.txt\"

  TS=\$(date +%Y%m%d_%H%M%S)
  if [[ -f '${TARGET_DIR}/libMK2PhysicalControl.so' ]]; then
    cp -a '${TARGET_DIR}/libMK2PhysicalControl.so' '${TARGET_DIR}/libMK2PhysicalControl.so.bak_'\"\${TS}\"
  fi
  cp \"\${STAGE}/libMK2PhysicalControl.so\" '${TARGET_DIR}/libMK2PhysicalControl.so.tmp'
  chmod 775 '${TARGET_DIR}/libMK2PhysicalControl.so.tmp'
  mv -f '${TARGET_DIR}/libMK2PhysicalControl.so.tmp' '${TARGET_DIR}/libMK2PhysicalControl.so'
  sha256sum '${TARGET_DIR}/libMK2PhysicalControl.so'
"

echo "[5/5] Done!"
echo "-------------------------------------------------------------------"
echo "All 3 places synced to DeviceConfig.yaml sha256=${NEW_DEVICE_SHA}"
echo "Next steps:"
echo "  1. Restart RobotMain on ${ROBOT_HOST} so it loads the new libMK2PhysicalControl.so"
echo "  2. Launch MoveIt (lh_mk2.launch.py) on this PC"
echo "Note: If you changed joint limits/zero-offsets/MDH in DeviceConfig.yaml,"
echo "      also check axes[] in ${HARDWARE_YAML}."
echo "-------------------------------------------------------------------"
