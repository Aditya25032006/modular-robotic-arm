#!/usr/bin/env bash
# Run the workcell using a private virtual X display for camera rendering.
set -e
project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$project_dir/env.sh"
if ! command -v Xvfb >/dev/null; then
  echo "Xvfb is required for this headless mode." >&2
  exit 1
fi
display_file="$(mktemp)"
Xvfb -displayfd 3 -screen 0 1280x1024x24 -nolisten tcp 3>"$display_file" &
xvfb_pid=$!
cleanup_display() {
  kill "$xvfb_pid" 2>/dev/null || true
  rm -f "$display_file"
}
trap cleanup_display EXIT
for attempt in {1..50}; do
  [[ -s "$display_file" ]] && break
  kill -0 "$xvfb_pid" 2>/dev/null || exit 1
  sleep 0.1
done
[[ -s "$display_file" ]] || { echo "Virtual display failed to start." >&2; exit 1; }
export DISPLAY=":$(cat "$display_file")"
export OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-1}"
ros2 launch modular_arm_sim workcell.launch.py gui:=false "$@"
