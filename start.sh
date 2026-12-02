#!/usr/bin/env bash
set -eo pipefail

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
cd "$root"
export PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python="$root/.venv-offline/bin/python"
ros_setup=${ROS_SETUP:-/opt/ros/humble/setup.bash}
domain=${INDOOR_ROS_DOMAIN_ID:-218}
dataset=synthetic_dynamic_warehouse_v1

usage() {
    cat <<'EOF'
Usage: ./start.sh [setup|build|test|demo [--dataset ID] [--headless] [--reference]|view RUN_ID [current|before_loop|after_loop]]
  setup   Install Python packages in this project's virtual environment.
  build   Build the ROS interface, perception workers and mapping nodes.
  test    Run the essential C++ controls on the installed build.
  demo    Process a bundled recording (default: synthetic_dynamic_warehouse_v1) and open RViz.
  view    Reopen a map snapshot from a completed local demo run.
EOF
}

source_ros() {
    if [[ ! -r "$ros_setup" ]]; then
        printf 'ROS 2 setup not found at %s. Set ROS_SETUP to your Humble setup script.\n' "$ros_setup" >&2
        return 1
    fi
    source "$ros_setup"
}

build_project() {
    source_ros
    export CMAKE_BUILD_PARALLEL_LEVEL=1 MAKEFLAGS=-j1
    # The runtime disables bytecode writes. Let setuptools install bytecode.
    unset PYTHONDONTWRITEBYTECODE
    colcon --log-base log build --base-paths . --packages-select indoor_sensing_msgs \
        --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
    source install/local_setup.bash
    colcon --log-base offline/log build --base-paths offline/src --build-base offline/build \
        --install-base offline/install --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release
    mkdir -p schema
    cp install/indoor_sensing_msgs/share/indoor_sensing_msgs/schema/indoor.desc schema/indoor.desc
}

activate_project() {
    if [[ ! -x "$python" || ! -r schema/indoor.desc || ! -r install/local_setup.bash || ! -r offline/install/local_setup.bash ]]; then
        printf '%s\n' 'Run ./start.sh setup and ./start.sh build first.' >&2
        return 1
    fi
    source_ros
    source install/local_setup.bash
    source offline/install/local_setup.bash
}

reserve_domain() {
    if [[ ! "$domain" =~ ^[1-9][0-9]{0,2}$ ]] || ((domain > 232)); then
        printf '%s\n' 'INDOOR_ROS_DOMAIN_ID must be between 1 and 232.' >&2
        return 1
    fi
    exec 9>"${TMPDIR:-/tmp}/indoorsensing-${UID}-${domain}.lock"
    flock -n 9 || { printf 'IndoorSensing is already using domain %s.\n' "$domain" >&2; return 1; }
    export ROS_DOMAIN_ID="$domain" ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
}

view_run() {
    local run=$1 snapshot=$2
    local viewer_log viewer_pid
    if [[ -z "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]]; then
        printf '%s\n' 'A graphical session is required. Use demo --headless to generate maps without RViz.' >&2
        return 1
    fi
    viewer_log=$(mktemp "${TMPDIR:-/tmp}/indoorsensing-view-XXXXXX.log")
    "$python" offline/tools/view_run.py --run-id "$run" --snapshot "$snapshot" --display-previews >"$viewer_log" 2>&1 &
    viewer_pid=$!
    trap "kill $viewer_pid 2>/dev/null || true; wait $viewer_pid 2>/dev/null || true" EXIT
    trap 'exit 130' INT
    trap 'exit 143' TERM
    printf 'Preparing RViz snapshot. Viewer log: %s\n' "$viewer_log"
    local deadline=$((SECONDS + 300))
    until grep -q 'Read-only archive topics latched' "$viewer_log"; do
        if ! kill -0 "$viewer_pid" 2>/dev/null || ((SECONDS >= deadline)); then
            cat "$viewer_log" >&2
            return 1
        fi
        sleep 1
    done
    rviz2 -d offline/demo/archive.rviz
    kill "$viewer_pid" 2>/dev/null || true
    wait "$viewer_pid" 2>/dev/null || true
    trap - EXIT INT TERM
}

run_demo() {
    local headless=false track=estimate selected_dataset="$dataset"
    while (($#)); do
        case "$1" in
            --headless) headless=true; shift ;;
            --reference) track=reference; shift ;;
            --dataset)
                if (($# < 2)); then usage >&2; return 2; fi
                selected_dataset=$2; shift 2 ;;
            *) usage >&2; return 2 ;;
        esac
    done
    activate_project
    reserve_domain
    local tag="${selected_dataset#synthetic_}"
    tag="${tag%_v1}"
    local id="${tag}-${track}-$(date -u +%Y%m%dT%H%M%S)-$$"
    printf 'Demo (%s, %s), run ID %s\n' "$selected_dataset" "$track" "$id"
    if [[ "$track" == estimate ]]; then
        printf 'Estimating motion for %s. Worker log: offline/runs/%s-source/worker.log\n' "$selected_dataset" "$id"
        "$python" offline/tools/estimate_offline.py --dataset-id "$selected_dataset" --run-id "$id-source"
    else
        printf 'Replaying reference observations for %s.\n' "$selected_dataset"
        PYTHONPATH="$root/offline/src/offline_inputs${PYTHONPATH:+:$PYTHONPATH}" \
            "$python" -m offline_inputs.reference --repo-root "$root" --dataset-id "$selected_dataset" --run-id "$id-source"
    fi
    printf '%s\n' 'Fusing point clouds and camera observations.'
    "$python" offline/tools/fuse_offline.py --source-run "$id-source" --run-id "$id-fusion"
    printf '%s\n' 'Running RTAB-Map and exporting the map.'
    local backend_flags=(--ros-domain-id "$domain" --cpp-native-adapter)
    if [[ "$selected_dataset" == synthetic_dynamic_warehouse_v1 ]]; then
        backend_flags+=(--persistence-filter)
    fi
    "$python" offline/tools/backend_offline.py --source-run "$id-fusion" --run-id "$id" "${backend_flags[@]}"
    printf 'Maps and trajectory: %s/offline/runs/%s\n' "$root" "$id"
    if "$headless"; then
        "$python" offline/tools/view_run.py --run-id "$id" --display-previews --check-only
    else
        view_run "$id" current
    fi
}

command=${1:-demo}
if (($#)); then shift; fi
case "$command" in
    setup)
        /usr/bin/python3 -m venv --system-site-packages .venv-offline
        "$python" -m pip install -r requirements.txt ;;
    build) build_project ;;
    test)
        source_ros
        source install/local_setup.bash
        source offline/install/local_setup.bash
        for build in build/indoor_sensing_msgs offline/build/offline_perception offline/build/offline_mapping; do
            test -f "$build/CTestTestfile.cmake"
            ctest --test-dir "$build" --parallel 1 --output-on-failure
        done ;;
    demo) run_demo "$@" ;;
    view)
        if (($# < 1 || $# > 2)); then usage >&2; exit 2; fi
        activate_project
        reserve_domain
        view_run "$1" "${2:-current}" ;;
    -h|--help|help) usage ;;
    *) usage >&2; exit 2 ;;
esac
