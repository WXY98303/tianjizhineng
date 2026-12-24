#!/usr/bin/env bash
# Shared startup logic for the two fixed gripper zero modes.
set -euo pipefail

workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$workspace_dir"

if [[ "${1:-}" == "--help" || "${1:-}" == "-h" ]]; then
  cat <<'HELP'
Usage: ./run_all_first.sh|./run_all_second.sh [--build] [robot_launch_argument:=value ...]
run_all_first.sh  rehomes both grippers and enables them.
run_all_second.sh reuses existing gripper zeros and enables them.
Starts the dual-arm driver, feedback, control, and MQTT scene in the same session.
auto_clear_error:=true clears runtime faults once and restores prior enable with trusted zero (default false).
Robot launch arguments are forwarded to scripts/run_real_robot.sh. Scene parameter
defaults come from scene.launch.py; pass dry_run:=true for a preview.
Complete output is saved under log/runtime/<timestamp>_<mode>_<pid>/complete.log.
Set TIANJI_LOG_ROOT to override the log root. Repeated SDK workspace/J4 singularity
messages are summarized on screen only; the complete log retains every line.
HELP
  exit 0
fi

if [[ "${gripper_mode:-}" != first && "${gripper_mode:-}" != second ]]; then
  echo "Start through run_all_first.sh or run_all_second.sh." >&2
  exit 2
fi

if [[ "${TIANJI_SESSION_LOG_ACTIVE:-}" != 1 ]]; then
  exec python3 "$workspace_dir/scripts/session_log.py" --mode "$gripper_mode" -- \
    bash "$workspace_dir/scripts/run_all_common.sh" "$@"
fi

if [[ "${1:-}" == "--build" ]]; then
  export PATH="/usr/bin:$PATH"
  ros_setup="/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
  if [[ ! -f "$ros_setup" ]]; then
    echo "ROS setup not found: $ros_setup" >&2
    exit 1
  fi
  source "$ros_setup"
  colcon --log-base log build --base-paths src --packages-up-to gento_driver scene gripper \
    --build-base build --install-base install --symlink-install
  shift
fi

for package in gento_driver scene gripper; do
  if [[ ! -f "install/$package/share/$package/package.xml" ]]; then
    echo "Build first: $0 --build" >&2
    exit 1
  fi
done

gripper_args=()
robot_args=()
for arg in "$@"; do
  case "$arg" in
    auto_clear_error:=true|auto_clear_error:=false) gripper_args+=("$arg") ;;
    auto_clear_error:=*) echo "auto_clear_error must be true or false" >&2; exit 2 ;;
    *) robot_args+=("$arg") ;;
  esac
done

if [[ "$gripper_mode" == first ]]; then
  ./scripts/run_gripper_frist.sh "${gripper_args[@]}" &
else
  ./scripts/run_gripper_second.sh "${gripper_args[@]}" &
fi
gripper_pid=$!
robot_pid=''

cleanup() {
  trap - EXIT INT TERM
  local pids=("$gripper_pid")
  [[ -z "$robot_pid" ]] || pids+=("$robot_pid")
  kill -INT "${pids[@]}" 2>/dev/null || true
  wait "${pids[@]}" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

./scripts/run_real_robot.sh start_scene:=true "${robot_args[@]}" &
robot_pid=$!

set +e
wait -n "$gripper_pid" "$robot_pid"
result=$?
set -e
exit "$result"
