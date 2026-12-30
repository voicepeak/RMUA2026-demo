#!/usr/bin/env bash
# Start a dedicated local simulator and stop only its own process groups before OCR.
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd "$root"
flight_args=()
if (( $# >= 2 )); then
    case ${!#} in
        --high-speed)
            flight_args=(--high-speed)
            set -- "${@:1:$#-1}"
            ;;
        --high-speed-monitor)
            flight_args=(--high-speed --monitor-flight-limits)
            set -- "${@:1:$#-1}"
            ;;
    esac
fi
if [[ $# -lt 1 || $# -gt 2 || ! ${2:-123} =~ ^[0-9]+$ ]]; then
    echo "Usage: bash tools/gate_survey.sh /path/to/simulator_12.0.0.5 [seed] [--high-speed|--high-speed-monitor]" >&2
    exit 2
fi
if [[ "${flight_args[1]:-}" == --monitor-flight-limits ]]; then
    /usr/bin/python3 -c 'import socket, sys; sys.exit(any(name != "lo" for _, name in socket.if_nameindex()))' || {
        echo 'High-speed monitoring requires a loopback-only container.' >&2
        exit 2
    }
fi
sim=$(cd -- "$1" && pwd)
seed=${2:-123}
[[ -x "$sim/Build/LinuxNoEditor/RMUA.sh" ]] || { echo 'Missing executable Build/LinuxNoEditor/RMUA.sh' >&2; exit 1; }
[[ -r /opt/ros/noetic/setup.bash ]] || { echo 'ROS Noetic is required.' >&2; exit 1; }
source /opt/ros/noetic/setup.bash
sim_prefix=()
if [[ -n ${RMUA_SIM_CPUS:-} ]]; then
    sim_prefix=(taskset -c "$RMUA_SIM_CPUS")
    "${sim_prefix[@]}" true || { echo 'Check taskset and RMUA_SIM_CPUS.' >&2; exit 2; }
fi
for cmd in xwd xwininfo tesseract roscore catkin_make setsid; do
    command -v "$cmd" >/dev/null || { echo "Missing $cmd, see docs/gate_survey.md" >&2; exit 1; }
done
xwininfo -root >/dev/null
tesseract --list-langs 2>&1 | grep -x eng >/dev/null || { echo 'Install tesseract-ocr-eng' >&2; exit 1; }
export ROS_MASTER_URI=http://127.0.0.1:11311 ROS_IP=127.0.0.1
unset ROS_HOSTNAME
/usr/bin/python3 - <<'PY'
import socket, tkinter, rospy, numpy
from PIL import Image
from evaluation.gate_survey import flight, capture
with socket.socket() as s:
    if s.connect_ex(('127.0.0.1', 11311)) == 0:
        raise SystemExit('Local port 11311 is busy. Close the old ROS scene first.')
PY
if pgrep -f '[R]MUA-Linux-Shipping' >/dev/null; then
    echo 'An RMUA simulator is already running. Close it before launching.' >&2
    exit 1
fi
ws="$root/.runtime_ws/gate_survey"
mkdir -p "$ws/src"
if [[ ! -e "$ws/src/airsim_ros" ]]; then
    ln -s "$root/interfaces/ros/airsim_ros" "$ws/src/airsim_ros"
fi
catkin_make -C "$ws" -DPYTHON_EXECUTABLE=/usr/bin/python3
source "$ws/devel/setup.bash"
/usr/bin/python3 -c 'from airsim_ros.msg import VelCmd'
run="$root/runs/gate_survey/seed$seed-$(date +%Y%m%d-%H%M%S)-$$"
mkdir -p "$root/runs/gate_survey"
mkdir "$run"
echo "Recording directory: $run"
game_config="$sim/Build/LinuxNoEditor/RMUA/Content/Configs/GameConfig.json"
if [[ -f "$game_config" ]]; then
    /usr/bin/python3 - "$game_config" "$run/game_config.json" "${flight_args[1]:-}" <<'PY'
import json
from pathlib import Path
import sys

source, target = map(Path, sys.argv[1:3])
raw = source.read_bytes()
config = json.loads(raw)
if config.get('IgnoreAllHitCollision') is True:
    if sys.argv[3] != '--monitor-flight-limits' or config.get('IgnoreOverTime') is not False:
        raise SystemExit('Collision-end override requires isolated practice with the official timeout.')
    print('Local practice: collisions do not end the simulator session.', flush=True)
target.write_bytes(raw)
PY
fi
ros_pid=
sim_pid=
cleanup() {
    for pid in "$sim_pid" "$ros_pid"; do
        if [[ -n "$pid" ]]; then
            kill -TERM -- "-$pid" 2>/dev/null || true
            for _ in {1..50}; do
                kill -0 -- "-$pid" 2>/dev/null || break
                sleep .1
            done
            if kill -0 -- "-$pid" 2>/dev/null; then
                echo "Process group $pid still active. Check the scene manually." >&2
            fi
        fi
    done
    sim_pid=
    ros_pid=
}
trap cleanup EXIT
trap 'exit 130' INT TERM
setsid roscore >"$run/ros.log" 2>&1 &
ros_pid=$!
for _ in {1..60}; do
    rosparam list >/dev/null 2>&1 && break
    sleep .1
done
kill -0 "$ros_pid" && rosparam list >/dev/null || { echo "Check $run/ros.log" >&2; exit 1; }
(
    cd "$sim"
    exec setsid "${sim_prefix[@]}" ./Build/LinuxNoEditor/RMUA.sh seed "$seed" -windowed -ResX=1280 -ResY=720 \
        -settings="$root/configs/simulator_settings.json"
) >"$run/simulator.log" 2>&1 &
sim_pid=$!
export SURVEY_SIM_PID="$sim_pid"
/usr/bin/python3 - <<'PY'
import os
import subprocess
import threading
import time

import rospy
from sensor_msgs.msg import Image

from evaluation.gate_survey.capture import window_id, screenshot

rospy.init_node('rmua_gate_survey_startup', anonymous=True)
camera_ready = threading.Event()
camera = rospy.Subscriber('/airsim_node/drone_1/front_left/Scene', Image,
                          lambda _: camera_ready.set(), queue_size=1, buff_size=2**24)
deadline = time.monotonic() + 45.
problem = 'no front camera frames'
try:
    while time.monotonic() < deadline:
        try:
            os.kill(int(os.environ['SURVEY_SIM_PID']), 0)
        except ProcessLookupError:
            raise SystemExit('Simulator exited during startup. Check simulator.log.') from None
        if not camera_ready.wait(.3):
            continue
        try:
            screenshot(window_id())
        except (RuntimeError, ValueError, subprocess.SubprocessError) as exc:
            problem = str(exc)
            time.sleep(.3)
        else:
            break
    else:
        raise SystemExit('Simulator startup timed out. Check simulator.log and X11: '+problem)
finally:
    camera.unregister()
PY
status=0
/usr/bin/python3 -m evaluation.gate_survey fly --seed "$seed" --run-dir "$run" --no-analyze "${flight_args[@]}" || status=$?
cleanup
if [[ -s "$run/trajectory.jsonl" && -s "$run/hud.jsonl" ]]; then
    /usr/bin/python3 -m evaluation.gate_survey analyze "$run"
fi
echo "Recording directory: $run"
exit "$status"
