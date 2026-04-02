#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_DIR="${WORKSPACE_DIR:-$SCRIPT_DIR}"

# Robot starting position (override via env vars)
START_X="${START_X:-0.0}"
START_Y="${START_Y:-0.0}"

# World file
WORLD_FILE="${WORLD_FILE:-${WORKSPACE_DIR}/lane_world.world}"

# Output directory for generated PNG images
OUTPUT_DIR="${OUTPUT_DIR:-${WORKSPACE_DIR}/output}"

# Timing
GAZEBO_STARTUP_WAIT="${GAZEBO_STARTUP_WAIT:-8}"
NODE_CAPTURE_DELAY="${NODE_CAPTURE_DELAY:-10.0}"

cleanup() {
  local exit_code=$?
  if [[ -n "${VIEWER_PID:-}" ]]; then
    kill "$VIEWER_PID" >/dev/null 2>&1 || true
  fi
  if [[ -n "${STATUS_PID:-}" ]]; then
    kill "$STATUS_PID" >/dev/null 2>&1 || true
  fi
  if [[ -n "${GAZEBO_PID:-}" ]]; then
    kill "$GAZEBO_PID" >/dev/null 2>&1 || true
  fi
  wait >/dev/null 2>&1 || true
  exit "$exit_code"
}
trap cleanup EXIT INT TERM

cd "$WORKSPACE_DIR"

# Source ROS (not safe under set -u)
set +u
source /opt/ros/humble/setup.bash
set -u

if [[ ! -f install/setup.bash ]]; then
  echo "Missing install/setup.bash. Build the workspace first:"
  echo "  colcon build --packages-select map_viewer"
  exit 1
fi

set +u
source install/setup.bash
set -u

# Load .env (GROQ_API_KEY)
if [[ -f .env ]]; then
  set -a
  source .env
  set +a
fi

if [[ -z "${GROQ_API_KEY:-}" ]]; then
  echo "Warning: GROQ_API_KEY not set. LLM annotation will be skipped."
fi

if [[ ! -f "$WORLD_FILE" ]]; then
  echo "World file not found: $WORLD_FILE"
  exit 1
fi

PARAMS_FILE="${WORKSPACE_DIR}/src/map_viewer/config/map_viewer_params.yaml"
if [[ ! -f "$PARAMS_FILE" ]]; then
  echo "Missing params file: $PARAMS_FILE"
  exit 1
fi

mkdir -p "$OUTPUT_DIR"

# Step 1: Launch Gazebo with the lane world + TurtleBot3 Burger
echo "Starting Gazebo + TurtleBot3 Burger at ($START_X, $START_Y)..."
ros2 launch map_viewer gazebo_lane.launch.py \
  world:="$WORLD_FILE" \
  x_pose:="$START_X" \
  y_pose:="$START_Y" &
GAZEBO_PID=$!

sleep "$GAZEBO_STARTUP_WAIT"

# Step 2: Run the map viewer node
echo "Starting map viewer node..."
ros2 run map_viewer map_viewer_node \
  --ros-args \
  --params-file "$PARAMS_FILE" \
  -p world_file_path:="$WORLD_FILE" \
  -p output_dir:="$OUTPUT_DIR" \
  -p capture_delay_sec:="$NODE_CAPTURE_DELAY" &
VIEWER_PID=$!

# Step 3: Stream status output
echo "Streaming /map_viewer_status..."
ros2 topic echo /map_viewer_status &
STATUS_PID=$!

echo "============================================="
echo "System running."
echo "  World:  $WORLD_FILE"
echo "  Robot:  ($START_X, $START_Y)"
echo "  Output: $OUTPUT_DIR"
echo "============================================="
echo "Images (map_base.png, map_annotated.png) will appear in $OUTPUT_DIR"
echo "Press Ctrl+C to stop."
wait
