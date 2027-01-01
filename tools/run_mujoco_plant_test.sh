#!/usr/bin/env bash
# Builds and runs tools/mujoco_plant_model_test.cpp. Exit 0 = pass, 1 = fail, 2 = no MuJoCo here.
set -u
cd "$(dirname "$0")/.." || exit 2
MUJOCO="${MUJOCO_DIR:-/opt/ros/jazzy/opt/mujoco_vendor}"
[ -f "$MUJOCO/include/mujoco/mujoco.h" ] \
  || { echo "MuJoCo not found in $MUJOCO (sudo apt install ros-jazzy-mujoco-vendor)" >&2; exit 2; }
SIM=rocko_env/rocko_env/hardware/sim
out="$(mktemp -d)"; trap 'rm -rf "$out"' EXIT
g++ -std=c++17 -O2 -Wall -Wextra -I "$SIM/include" -I rocko_env/rocko_env/hardware/sensors/bno055/include \
  -isystem "$MUJOCO/include" tools/mujoco_plant_model_test.cpp "$SIM/MujocoPlantModel.cpp" \
  -L "$MUJOCO/lib" -lmujoco -Wl,-rpath,"$MUJOCO/lib" -o "$out/test" || exit 1
"$out/test" "$SIM/mujoco"
