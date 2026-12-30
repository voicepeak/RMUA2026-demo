#!/usr/bin/env bash
# Standalone, local simulator only. One publisher mode and ROS master per container.
set -eo pipefail
cd "$(dirname "$0")/../.."
if [[ $# -lt 2 || $# -gt 3 ]]; then
    echo "Usage: bash tools/diagnostics/ol1_stage.sh SIMULATOR_DIR pwm|pwm-track|pwm-gate|pwm-stage|vel [seed]" >&2
    exit 2
fi
sim=$(realpath "$1")
mode=$2
seed=${3:-123}
[[ "$mode" == pwm || "$mode" == pwm-track || "$mode" == pwm-gate || "$mode" == pwm-stage || "$mode" == vel ]] && [[ "$seed" =~ ^[0-9]+$ ]] || exit 2
[[ -x "$sim/Build/LinuxNoEditor/RMUA.sh" && -r "$XAUTHORITY" ]] || exit 2
exec 9>/tmp/rmua-next-simulator.lock
flock -n 9 || exit 1
if xwininfo -root -tree | grep -E '"RMUA[[:blank:]]*"'; then exit 1; fi
mkdir -p runs/ol1_stage
run=$(mktemp -d "$PWD/runs/ol1_stage/$mode-$seed-$(date +%Y%m%d-%H%M%S)-XXXX")
echo "$run"
image=rmua-gate-survey:vulkan
icd=/usr/share/vulkan/icd.d/nvidia_icd.json
git rev-parse HEAD > "$run/base.txt"
docker image inspect "$image" -f '{{.Id}}' > "$run/image.txt"
sha256sum tools/diagnostics/ol1_stage.sh configs/simulator_settings.json adapters/ros_noetic/pwm_experiment.py > "$run/inputs.sha256" || exit 1
if [[ $mode == pwm-track ]]; then
    OPENBLAS_NUM_THREADS=1 /usr/bin/python3 -m tools.diagnostics.pwm_migration prepare --out "$run"
    sha256sum control/trajectory_reference.py tools/diagnostics/pwm_migration.py configs/vehicle_identification.json \
        control/se3_controller/controller.py control/motor_allocator/allocator.py "$run/probe.npy" >>"$run/inputs.sha256"
elif [[ $mode == pwm-gate || $mode == pwm-stage ]]; then
    OPENBLAS_NUM_THREADS=1 /usr/bin/python3 -m tools.diagnostics.stage1_pwm prepare "$run" "$mode"
    sha256sum tools/diagnostics/stage1_pwm.py evaluation/metrics/stage_hud.py planning/spacetime_local/preview_heading.py planning/spacetime_local/curve_timing.py control/trajectory_reference.py \
        adapters/ros_noetic/flight_sensors.py evaluation/gate_survey/flight.py configs/vehicle_identification.json \
        control/se3_controller/controller.py control/motor_allocator/allocator.py "$run/stage.npy" >>"$run/inputs.sha256"
    cp tools/diagnostics/stage1_pwm.py "$run/"
elif [[ $mode == vel ]]; then
    OPENBLAS_NUM_THREADS=1 /usr/bin/python3 -m tools.diagnostics.stage1_vel prepare "$run"
    sha256sum tools/diagnostics/stage1_vel.py evaluation/gate_survey/flight.py "$run/reference.npy" >>"$run/inputs.sha256"
fi
docker run --rm --pull never --init --network none --hostname "$(hostname)" \
    --user "$(id -u):$(id -g)" --shm-size 512m --gpus all --ulimit core=0 \
    -e RMUA_SIM_CPUS -e DISPLAY -e XAUTHORITY=/xauthority -e HOME=/tmp/rmua-home -e OPENBLAS_NUM_THREADS=1 \
    -e NVIDIA_DRIVER_CAPABILITIES=graphics,display,utility,compute \
    -e VK_ICD_FILENAMES=/etc/vulkan/icd.d/nvidia_icd.json \
    -v "$icd:/etc/vulkan/icd.d/nvidia_icd.json:ro" \
    -v /tmp/.X11-unix:/tmp/.X11-unix:ro -v "$XAUTHORITY:/xauthority:ro" \
    -v "$PWD:/demo:ro" -v "$run:/out" -v "$sim:/sim:ro" -w /demo "$image" \
    bash -ec '
    mkdir -p "$HOME"
    source /opt/ros/noetic/setup.bash
    ws=/demo/.runtime_ws/gate_survey
    if [[ ! -f "$ws/devel/setup.bash" ]]; then
        ws=/tmp/stage_ws
        mkdir -p "$ws/src"
        ln -s /demo/interfaces/ros/airsim_ros "$ws/src/airsim_ros"
        catkin_make -C "$ws" -DPYTHON_EXECUTABLE=/usr/bin/python3 >/out/catkin.log
    fi
    source "$ws/devel/setup.bash"
    export ROS_MASTER_URI=http://127.0.0.1:11311 ROS_IP=127.0.0.1
    unset ROS_HOSTNAME
    cp /sim/Build/LinuxNoEditor/RMUA/Content/Configs/GameConfig.json /out/game_config.json
    /usr/bin/python3 -c "import json; c=json.load(open(\"/out/game_config.json\")); assert c[\"IgnoreAllHitCollision\"] is False and c[\"IgnoreOverTime\"] is False; from airsim_ros.msg import RotorPWM, VelCmd"
    setsid roscore >/out/ros.log 2>&1 &
    ros=$!
    for i in {1..60}; do rosparam list >/dev/null 2>&1 && break; sleep .1; done
    rosparam list >/dev/null
    sim_prefix=()
    if [[ -n ${RMUA_SIM_CPUS:-} ]]; then
        sim_prefix=(taskset -c "$RMUA_SIM_CPUS")
        "${sim_prefix[@]}" true || exit 2
    fi
    echo "${RMUA_SIM_CPUS:-default}" > /out/sim_cpus.txt
    (cd /sim && exec setsid "${sim_prefix[@]}" ./Build/LinuxNoEditor/RMUA.sh seed "$1" -windowed -ResX=1280 -ResY=720 -settings=/demo/configs/simulator_settings.json) >/out/simulator.log 2>&1 &
    sim=$!
    /usr/bin/python3 -c "import rospy; from sensor_msgs.msg import Image; rospy.init_node(\"stage_ready\"); rospy.wait_for_message(\"/airsim_node/drone_1/front_left/Scene\", Image, timeout=45)"
    sleep 1
    status=0
    if [[ $2 == pwm || $2 == pwm-track ]]; then
        profile=--departure-probe
        if [[ $2 == pwm-track ]]; then profile=--trajectory-probe; fi
        /usr/bin/python3 -m evaluation.metrics.hud_capture --run-dir /out >/out/hud.log 2>&1 &
        hud=$!
        timeout 35 /usr/bin/python3 -m adapters.ros_noetic.pwm_experiment --run-dir /out --hover-seconds 18 "$profile" --stationary-bootstrap >/out/control.log 2>&1 || status=$?
        touch /out/hud_stop
    elif [[ $2 == pwm-gate || $2 == pwm-stage ]]; then
        /usr/bin/python3 -m evaluation.metrics.stage_hud /out >/out/hud.log 2>&1 &
        hud=$!
        timeout 235 /usr/bin/python3 -m tools.diagnostics.stage1_pwm fly /out "$2" >/out/control.log 2>&1 || status=$?
        touch /out/hud_stop
    else
        timeout 240 /usr/bin/python3 -m tools.diagnostics.stage1_vel fly /out >/out/control.log 2>&1 || status=$?
    fi
    kill -TERM -- "-$sim" "-$ros" 2>/dev/null || true
    if [[ -n ${hud:-} ]]; then wait "$hud" || true; fi
    exit "$status"
    ' bash "$seed" "$mode"
