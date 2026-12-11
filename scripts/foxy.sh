#!/bin/bash
set -euo pipefail
repo_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export LOCAL_UID="$(id -u)"
export LOCAL_GID="$(id -g)"
cd "$repo_dir"
setup_camera() {
  export MONO_CAMERA_DEVICE="${MONO_CAMERA_DEVICE:-/dev/video0}"
  [[ -c "$MONO_CAMERA_DEVICE" ]] || { echo "Camera device missing: $MONO_CAMERA_DEVICE" >&2; exit 1; }
  export MONO_VIDEO_GID="$(stat -c '%g' "$MONO_CAMERA_DEVICE")"
}
case "${1:-shell}" in
  image) docker compose build foxy ;;
  build) docker compose run --rm foxy bash -c 'colcon build --symlink-install' ;;
  test) docker compose run --rm foxy bash -c 'colcon test --event-handlers console_direct+ && colcon test-result --verbose' ;;
  smoke) docker compose run --rm foxy python3 /ws/src/Robominton2026/scripts/smoke_test.py ;;
  camera-shell)
    setup_camera
    docker compose -f compose.yaml -f compose.camera.yaml run --rm foxy bash --rcfile /usr/local/bin/robominton-entrypoint
    ;;
  camera-gui) bash "$repo_dir/scripts/foxy.sh" gui --mono-camera capture:=true debug:=true "${@:2}" ;;
  throw-again) docker exec robominton-mono-throw /usr/local/bin/robominton-entrypoint ros2 service call /mono_fixture/throw std_srvs/srv/Trigger "{}" ;;
  throw-gui) MONO_THROW_CONTAINER=robominton-mono-throw bash "$repo_dir/scripts/foxy.sh" chase-gui motion:=throw camera_pitch:=0.6 camera_focal:=250.0 throw_time_scale:=0.15 "${@:2}" ;;
  throw-smoke) docker compose run --rm foxy python3 /ws/src/Robominton2026/scripts/mono_throw_smoke_test.py ;;
  world-smoke) docker compose run --rm foxy python3 /ws/src/Robominton2026/scripts/world_mode_smoke_test.py ;;
  chase-smoke) docker compose run --rm foxy python3 /ws/src/Robominton2026/scripts/mono_chase_smoke_test.py ;;
  chase) docker compose run --rm -T foxy ros2 launch --noninteractive robom1_mono_chase sim.launch.py rviz:=false "${@:2}" ;;
  chase-gui) bash "$repo_dir/scripts/foxy.sh" gui --mono-chase "${@:2}" ;;
  estimate-smoke) docker compose run --rm foxy python3 /ws/src/Robominton2026/scripts/estimation_smoke_test.py ;;
  estimate) docker compose run --rm foxy ros2 launch robom1_bringup estimation.launch.py rviz:=false "${@:2}" ;;
  estimate-gui) bash "$repo_dir/scripts/foxy.sh" gui --estimation "${@:2}" ;;
  sim) docker compose run --rm foxy ros2 launch robom1_bringup sim.launch.py rviz:=false "${@:2}" ;;
  gui)
    if [[ -z "${DISPLAY:-}" ]]; then
      echo 'DISPLAY is not set. Run this on the desktop host terminal.' >&2
      exit 1
    fi
    command -v xauth >/dev/null || { echo 'Install xauth on the host first.' >&2; exit 1; }
    export FOXY_XAUTHORITY="$(mktemp /tmp/robominton-foxy-xauth.XXXXXX)"
    trap 'rm -f "$FOXY_XAUTHORITY"' EXIT
    # Wildcard family lets this display cookie work with the container hostname.
    # The cookie is private and only this temporary file is mounted into Docker.
    xauth nlist "$DISPLAY" | sed 's/^..../ffff/' | xauth -f "$FOXY_XAUTHORITY" nmerge -
    if [[ ! -s "$FOXY_XAUTHORITY" ]]; then
      echo 'No X11 authentication cookie found for DISPLAY.' >&2
      exit 1
    fi
    launch_package=robom1_bringup
    launch_file=sim.launch.py
    if [[ "${2:-}" == '--estimation' ]]; then
      launch_file=estimation.launch.py
      shift
    fi
    if [[ "${2:-}" == '--mono-chase' ]]; then
      launch_package=robom1_mono_chase
      shift
    fi
    gui_compose=(docker compose -f compose.yaml -f compose.gui.yaml)
    if [[ "${2:-}" == '--mono-camera' ]]; then
      setup_camera
      launch_package=robom1_mono_chase
      launch_file=camera.launch.py
      gui_compose+=(-f compose.camera.yaml)
      shift
    fi
    gui_run=("${gui_compose[@]}" run --rm -T)
    if [[ -n "${MONO_THROW_CONTAINER:-}" ]]; then
      gui_run+=(--name "$MONO_THROW_CONTAINER")
    fi
    "${gui_run[@]}" foxy \
      ros2 launch --noninteractive "$launch_package" "$launch_file" rviz:=true "${@:2}"
    ;;
  shell) docker compose run --rm foxy bash --rcfile /usr/local/bin/robominton-entrypoint ;;
  *) echo 'Usage: bash scripts/foxy.sh {image|build|test|smoke|sim|gui|estimate|estimate-gui|estimate-smoke|chase|chase-gui|chase-smoke|throw-gui|throw-smoke|throw-again|world-smoke|camera-shell|camera-gui|shell}' >&2; exit 2 ;;
esac
