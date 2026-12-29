#!/usr/bin/env bash
# Independent offline sessions. No flight node, simulator overrides or external network.
set -euo pipefail
if [[ $# -lt 1 || ! -x "$1/Build/LinuxNoEditor/RMUA.sh" ]]; then
    echo 'Usage: bash tools/collect_ol1_routes.sh /path/to/simulator_12.0.0.5 [seed ...]' >&2
    exit 2
fi
sim=$(realpath "$1")
shift
if (($# == 0)); then set -- 123 123; fi
cd "$(dirname "$0")/.."
root=$PWD
image=rmua-gate-survey:vulkan
mkdir -p runs/route_survey
for seed in "$@"; do
    [[ $seed =~ ^[0-9]{1,10}$ ]] || exit 2
    run=$(mktemp -d "$root/runs/route_survey/seed$seed-$(date +%Y%m%d-%H%M%S)-XXXXXX")
    echo "$run"
    docker image inspect "$image" -f '{{.Id}}' > "$run/image.txt"
    git rev-parse HEAD > "$run/base.txt"
    sha256sum tools/collect_ol1_routes.sh > "$run/launcher.sha256"
    docker run --rm --pull never --init --network none --hostname "$(hostname)" \
        --user "$(id -u):$(id -g)" --shm-size 512m --ulimit core=0 \
        -e HOME=/tmp/rmua-home \
        -v "$sim:/sim:ro" -v "$root/configs/simulator_settings.json:/settings.json:ro" \
        -v "$root/tools/diagnostics/ol1_routes.py:/probe.py:ro" -v "$run:/out" \
        -w /sim "$image" bash -ec '
            mkdir -p "$HOME"
            source /opt/ros/noetic/setup.bash
            export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:11311
            unset ROS_HOSTNAME
            roscore >/out/ros.log 2>&1 &
            for i in {1..50}; do rosparam list >/dev/null 2>&1 && break; sleep .1; done
            rosparam list >/dev/null
            exec timeout 90 python3 -u /probe.py "$1"
        ' bash "$seed" 2>&1 | tee "$run/collector.log"
done
