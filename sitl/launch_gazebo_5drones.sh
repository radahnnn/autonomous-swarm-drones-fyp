#!/usr/bin/env bash
# ==============================================================================
# Launch Gazebo Harmonic 3D Simulation with 5 Custom Cinewhoop Swarm Drones
# ==============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
source "${SCRIPT_DIR}/consolidated_env.sh"

export GZ_SIM_SYSTEM_PLUGIN_PATH="${ARDUPILOT_GAZEBO_DIR}/build:${GZ_SIM_SYSTEM_PLUGIN_PATH}"
export GZ_SIM_RESOURCE_PATH="${REPO_ROOT}/simulator/gazebo/models:${REPO_ROOT}/simulator/gazebo/worlds:${ARDUPILOT_GAZEBO_DIR}/models:${GZ_SIM_RESOURCE_PATH}"
export SDF_PATH="${REPO_ROOT}/simulator/gazebo/models:${ARDUPILOT_GAZEBO_DIR}/models:${SDF_PATH}"

WORLD_FILE="${REPO_ROOT}/simulator/gazebo/worlds/cinewhoop_5drones.sdf"

echo "================================================================="
echo "   Launching Gazebo Harmonic 3D Swarm World (5 Cinewhoops)      "
echo "   World: ${WORLD_FILE}"
echo "   - Drone 1 (Apex Leader):       Port 9002 (Pose:  0,  0, 0.05)"
echo "   - Drone 2 (Left Wing Inner):   Port 9012 (Pose: -3, -3, 0.05)"
echo "   - Drone 3 (Right Wing Inner):  Port 9022 (Pose:  3, -3, 0.05)"
echo "   - Drone 4 (Left Wing Outer):   Port 9032 (Pose: -6, -6, 0.05)"
echo "   - Drone 5 (Right Wing Outer):  Port 9042 (Pose:  6, -6, 0.05)"
echo "================================================================="

if [ ! -f "${WORLD_FILE}" ]; then
    echo "[ERROR] Gazebo world file not found at: ${WORLD_FILE}"
    exit 1
fi

if command -v ss >/dev/null 2>&1 && ss -H -lun | grep -Eq '127\.0\.0\.1:9002[[:space:]]'; then
    echo "[ERROR] A Gazebo drone link already owns port 9002. Close the existing Gazebo world before starting another."
    exit 1
fi

unset QT_QPA_PLATFORM_PLUGIN_PATH QT_PLUGIN_PATH QT_QPA_PLATFORMTHEME
gz sim -v4 -r "${WORLD_FILE}"
