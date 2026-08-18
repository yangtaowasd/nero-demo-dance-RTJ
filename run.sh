#!/usr/bin/env bash

# Build and launch the Nero dual-arm hardware dance from any working directory.
set -eo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="$(cd -- "${SCRIPT_DIR}/../.." && pwd)"
PACKAGE_NAME="neroarm_control"
ROS_DISTRO_NAME="${ROS_DISTRO:-humble}"
ROS_SETUP="/opt/ros/${ROS_DISTRO_NAME}/setup.bash"
CAN_BITRATE="${CAN_BITRATE:-1000000}"
NERO_INPUT_BACKEND="${NERO_INPUT_BACKEND:-}"
NERO_INPUT_DEVICE="${NERO_INPUT_DEVICE:-/dev/input/event3}"
BUILD_PACKAGE=true

# The repository contains tracked bytecode from an older checkout; keep runtime
# imports from modifying it.
export PYTHONDONTWRITEBYTECODE=1

usage() {
    cat <<EOF
Usage: ./run.sh [--no-build] [launch_argument:=value ...]

Builds the package and starts both real arms (left=can1, right=can0) with dance group 0.
WARNING: the default configuration enables physical arm motion.

Examples:
  ./run.sh
  ./run.sh dance_group:=2
  ./run.sh --no-build rviz:=false
  ./run.sh mode:=sim execute_motion:=false

Environment:
  ROS_DISTRO       ROS 2 distribution to use (default: humble)
  CAN_BITRATE      CAN bitrate for both arms (default: 1000000)
  NERO_INPUT_BACKEND  Input backend: evdev or x11 (default: prompt)
  NERO_INPUT_DEVICE   evdev keyboard path (default: /dev/input/event3)
EOF
}

select_input_backend() {
    local selection

    if [[ -z "${NERO_INPUT_BACKEND}" ]]; then
        if [[ ! -t 0 ]]; then
            echo "Error: no interactive terminal is available for input selection." >&2
            echo "Set NERO_INPUT_BACKEND=evdev or NERO_INPUT_BACKEND=x11." >&2
            exit 1
        fi

        echo "Select input backend:"
        echo "  1) Keyboard device (${NERO_INPUT_DEVICE})"
        echo "  2) Nomachine input (DISPLAY=${DISPLAY:-:0})"
        if ! read -r -p "Enter 1 or 2: " selection; then
            echo "Error: input selection was cancelled." >&2
            exit 1
        fi
        NERO_INPUT_BACKEND="${selection}"
    fi

    case "${NERO_INPUT_BACKEND,,}" in
        1|keyboard|evdev)
            NERO_INPUT_BACKEND="evdev"
            if [[ ! -e "${NERO_INPUT_DEVICE}" ]]; then
                echo "Error: input device was not found: ${NERO_INPUT_DEVICE}" >&2
                exit 1
            fi
            if [[ ! -r "${NERO_INPUT_DEVICE}" ]]; then
                if ! command -v sudo >/dev/null 2>&1; then
                    echo "Error: ${NERO_INPUT_DEVICE} is not readable and sudo is unavailable." >&2
                    exit 1
                fi
                echo "Granting read access to ${NERO_INPUT_DEVICE}..."
                sudo chmod a+r "${NERO_INPUT_DEVICE}"
            fi
            echo "Input backend: keyboard (${NERO_INPUT_DEVICE})"
            ;;
        2|x11)
            NERO_INPUT_BACKEND="x11"
            export DISPLAY="${DISPLAY:-:0}"
            if command -v xdpyinfo >/dev/null 2>&1 \
                && ! xdpyinfo -display "${DISPLAY}" >/dev/null 2>&1; then
                echo "Error: cannot connect to X11 display ${DISPLAY}." >&2
                exit 1
            fi
            echo "Input backend: X11 (DISPLAY=${DISPLAY})"
            ;;
        *)
            echo "Error: NERO_INPUT_BACKEND must be evdev or x11." >&2
            exit 1
            ;;
    esac

    export NERO_INPUT_BACKEND NERO_INPUT_DEVICE
}

LAUNCH_ARGS=()
for argument in "$@"; do
    case "${argument}" in
        --no-build)
            BUILD_PACKAGE=false
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            LAUNCH_ARGS+=("${argument}")
            ;;
    esac
done

select_input_backend

if [[ ! -f "${ROS_SETUP}" ]]; then
    echo "Error: ROS 2 setup file not found: ${ROS_SETUP}" >&2
    echo "Set ROS_DISTRO to an installed ROS 2 distribution and try again." >&2
    exit 1
fi

# ROS setup scripts are not guaranteed to be compatible with nounset.
# shellcheck disable=SC1090
source "${ROS_SETUP}"

if [[ "${BUILD_PACKAGE}" == true ]]; then
    if ! command -v colcon >/dev/null 2>&1; then
        echo "Error: colcon was not found. Install colcon and try again." >&2
        exit 1
    fi

    echo "[1/2] Building ${PACKAGE_NAME} in ${WORKSPACE_DIR}..."
    (
        cd "${WORKSPACE_DIR}"
        colcon build --symlink-install --packages-select "${PACKAGE_NAME}"
    )
fi

WORKSPACE_SETUP="${WORKSPACE_DIR}/install/setup.bash"
if [[ ! -f "${WORKSPACE_SETUP}" ]]; then
    echo "Error: workspace setup file not found: ${WORKSPACE_SETUP}" >&2
    echo "Run this script without --no-build first." >&2
    exit 1
fi

# shellcheck disable=SC1090
source "${WORKSPACE_SETUP}"
set -u

if ! ros2 pkg prefix "${PACKAGE_NAME}" >/dev/null 2>&1; then
    echo "Error: ${PACKAGE_NAME} is not available after sourcing the workspace." >&2
    exit 1
fi

if ! ros2 pkg prefix agx_arm_description >/dev/null 2>&1; then
    echo "Warning: agx_arm_description was not found; RViz arm meshes may be missing." >&2
    echo "Set AGX_ARM_SETUP=/path/to/agx_arm_ws/install/setup.bash if needed." >&2
fi

DEFAULT_LAUNCH_ARGS=(
    mode:=real
    dual:=true
    dance:=true
    dance_group:=0
    left_can_interface:=can1
    right_can_interface:=can0
    connect_on_start:=true
    auto_enable:=true
    execute_motion:=true
)
EFFECTIVE_LAUNCH_ARGS=()
for default_argument in "${DEFAULT_LAUNCH_ARGS[@]}"; do
    argument_name="${default_argument%%:=*}"
    argument_is_set=false
    for argument in "${LAUNCH_ARGS[@]}"; do
        if [[ "${argument}" == "${argument_name}:="* ]]; then
            argument_is_set=true
            break
        fi
    done
    if [[ "${argument_is_set}" == false ]]; then
        EFFECTIVE_LAUNCH_ARGS+=("${default_argument}")
    fi
done
EFFECTIVE_LAUNCH_ARGS+=("${LAUNCH_ARGS[@]}")

launch_argument_value() {
    local requested_name="$1"
    local argument
    for argument in "${EFFECTIVE_LAUNCH_ARGS[@]}"; do
        if [[ "${argument}" == "${requested_name}:="* ]]; then
            echo "${argument#*:=}"
            return 0
        fi
    done
    return 1
}

MODE="$(launch_argument_value mode)"
if [[ "${MODE,,}" == real ]]; then
    LEFT_CAN_INTERFACE="$(launch_argument_value left_can_interface)"
    RIGHT_CAN_INTERFACE="$(launch_argument_value right_can_interface)"

    if ! command -v ip >/dev/null 2>&1; then
        echo "Error: the ip command was not found; cannot configure CAN." >&2
        exit 1
    fi
    if ! command -v sudo >/dev/null 2>&1; then
        echo "Error: sudo was not found; cannot configure CAN." >&2
        exit 1
    fi
    if [[ ! "${CAN_BITRATE}" =~ ^[0-9]+$ ]] || [[ "${CAN_BITRATE}" == 0 ]]; then
        echo "Error: CAN_BITRATE must be a positive integer." >&2
        exit 1
    fi

    for can_interface in "${LEFT_CAN_INTERFACE}" "${RIGHT_CAN_INTERFACE}"; do
        if [[ ! -e "/sys/class/net/${can_interface}" ]]; then
            echo "Error: CAN interface ${can_interface} was not found." >&2
            echo "Configure the CAN interfaces before starting the real arms." >&2
            exit 1
        fi

        echo "Configuring ${can_interface} at ${CAN_BITRATE} bit/s..."
        sudo ip link set "${can_interface}" down
        sudo ip link set "${can_interface}" type can bitrate "${CAN_BITRATE}"
        sudo ip link set "${can_interface}" up
    done

    echo "Real-arm mapping: left=${LEFT_CAN_INTERFACE}, right=${RIGHT_CAN_INTERFACE}, bitrate=${CAN_BITRATE}"
    if [[ "$(launch_argument_value execute_motion)" == true ]]; then
        echo "WARNING: physical motion is ENABLED (dance group $(launch_argument_value dance_group))."
    fi
fi

echo "[2/2] Starting Nero arm demo (press Ctrl+C to stop)..."
exec ros2 launch "${PACKAGE_NAME}" neroarm.launch.py "${EFFECTIVE_LAUNCH_ARGS[@]}"
