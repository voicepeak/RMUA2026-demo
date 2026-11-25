# RMUA RL policy (main branch)

This branch packages the trained RMUA vision policy, its deployment bridge, and the
reward-tuning changes used for the next training round. It is a development artifact:
it does not change the official PWM control line or simulator/scoring settings, and the
legacy bridge uses VEL plus `debug/pose_gt` for diagnostics only.

## Artifacts

| Path | Purpose |
| --- | --- |
| `policy/model_11100.onnx` | deployable ONNX policy (depth + state + hx -> body velocity) |
| `policy/model_11100.pt` | PyTorch checkpoint for resume/fine-tune |
| `policy/model_15550.pt` | best strong-continuation checkpoint (61.8% obstacle 2, 0.431m path error) |
| `policy/model_3300.pt` | joint PPO checkpoint from the RTX 4090 continuation |
| `policy/model_3300.onnx` | deployable joint actor with a six-value gate input |
| `bridge/` | standalone ROS Noetic package: LiDAR depth + ONNX -> `/vel_body_cmd` |
| `training/` | reward patch, high-compute configs, and training notes |
| `pipeline/` | portable training/evaluation cycle, supervisor, ONNX eval |
| `evaluation/` | deterministic 11100/14999 and 24h training results |
| `HANDOFF.md` | continuation notes for the next agent / high-compute run |

## model_3300 simulator integration

The RTX 4090 checkpoint continued from `joint-3060-u2501.pt`. Its saved
update is 3301. The checkpoint recipe specifies HITSZ revision
`9ac9657334817ad0bac6db3520bca59e5f864bf3` and a 100 ms control period.
`pipeline/export_joint_onnx.py` checks the export against native PPO actions
and hidden states over 12 steps. The checkpoint and export hashes are:

| Artifact | SHA-256 |
| --- | --- |
| `model_3300.pt` | `0eea6ee79885a15493d8e69398efe52d27e9da6d951901e51ba90f46624b4602` |
| `model_3300.onnx` | `568fbf5970a395c87d3b96c48545a9edfa06a6235aba96ff80d766c6aaad8f69` |

`evaluation/official_joint_probe.py` is a separate VEL simulator entry point.
It uses initial pose and IMU/GPS for state, LiDAR for depth, and the nearest
point and tangent on a world NED centerline for route features and yaw.
Sparse stereo supplies an optional gate observation. When a gate is
unavailable, the gate tensor is zero and the centerline still updates.
Beta's vertical takeoff hands off to the recurrent actor, which publishes
its XYZ velocity every 100 ms as `(vx, vy, -vz)` with `va=4`.

From the repository root, use a fresh official scene and ROS Noetic
environment with generated `airsim_ros` messages, NumPy, OpenCV, PyYAML
and ONNX Runtime. The centerline below comes from the HITSZ deployment
checkout and is derived from recorded reference flights.

```bash
mkdir -p runs/joint_continuous
python3 -m rl_policy.evaluation.official_joint_probe \
  --model rl_policy/policy/model_3300.onnx \
  --centerline /path/to/rmua_rl-native/deployments/path_point/1-3_center.yaml \
  --run-dir runs/joint_continuous --continuous
```

Use `--zero-gates` to keep the gate tensor zero for a controlled comparison.
Repeat `--centerline` in course order for successive route sections. The
runner uses a 3 m arrival tolerance at each shared endpoint. Without
`--continuous` the runner observes inputs without publishing. With
`--continuous`, `--duration` is optional.

The windowed official simulator (RMUA 12.0.0.5, seed 123) reached HUD score
30 with stereo gates and 31 with zero gate input in matched 78-second
tests. Both HUDs showed `State1` and `OutTime:0`. All 1,395 captured model
velocities matched the ROS payloads after Z conversion. An untimed run
with zero gate input passed the first stage and reached `State2` at score
64. It ended at the first turnaround after the reference heading changed
by about 180° while the aircraft was still moving at 8.2 m/s. Stage-specific
turnaround and factory meter tasks are pending. These runs used external
reference waypoints and are local simulator diagnostics.

The paired HITSZ CUDA test is reproduced by
`evaluation/evaluate_native_ppo.py --ppo-root … --hitsz-root … --out …`.
On `val192`, `model_3300` passed three gates in 132/192 scenes and
the HITSZ `v12` reference passed in 61/192 scenes.

## model_11100 policy interface

- depth: `[1, 1, 20, 80]`, normalized LiDAR panorama, far pixels clipped to 1.0
- state: `[1, 14]` = body velocity (3), target body velocity (3), body z in world (3),
  path offset norm (1), path offset direction (3), margin (1)
- hidden state: `[1, 192]` (SRU/GRU-style recurrent cell)
- output: `[1, 3]` body velocity
- VelCmd mapping used by the bridge: `vx=act[0]`, `vy=act[1]`, `vz=-act[2]`
  (VelCmd z is up-positive), yawRate in deg/s from path heading

## Deterministic evaluation

`1024` parallel environments, `600` steps, mean action, survival = reached the
150-step episode limit without collision/out-of-bound. Full rows are in
`evaluation/results.csv`.

| checkpoint | obstacle 2 | obstacle 3 | obstacle 4 |
| --- | --- | --- | --- |
| `model_11100` | 69.2% | 52.7% | 37.7% |
| `model_14999` (final) | 63.1% | 46.6% | 32.3% |

`model_11100` is better than the final checkpoint and is the one exported here.
Obstacle levels 3/4 were never trained by the curriculum; those columns are
zero-shot results.

## 24h training status

- No fine-tuned checkpoint beat `model_11100` on survival.
- Strong continuation peaked at `model_15550`: **61.8%** survival, **0.431m** path
  error. It briefly improved from 14000 but plateaued and fell.
- Moderate fine-tunes reached 0.47-0.52m path error but only 56-66% survival; they
  trade safety margin for path centering.
- The source `v12.onnx` scored **76.6%** in the 64-env protocol; its 1024-env
  comparison is still pending.
- The laptop ran batch 1024 because of 6 GB VRAM; the source config uses 4096, so
  the source is not a like-for-like reproduction. See `HANDOFF.md`.

## Provenance

- source: `https://github.com/HITSZcjh/rmua_rl.git`, commit `9ac9657334`
- training run: `2026-11-11_01-04-46`, PPO, 15000 iterations, batch 1024
- base model: `RL/checkpoint3699.pth` (in the source repo)
- reward changes for the next round: `training/patches/rl_offset_lateral_reward.patch`
- hashes and exact shapes: `metadata.json`

The 24-hour laptop loop is stopped. Best survival remains `model_11100`; the
strong-continuation checkpoint `15550` is kept as a reference but was not better on
survival. See `evaluation/24h_results.md` and `HANDOFF.md` for the next high-compute plan.

## Development smoke test (diagnostic)

Two short runs in the official UE4 simulator used the bridge with `debug/pose_gt` and VEL:

- `path_point/1-3_center.yaml`, target 6 m/s: flew about 700 m at 8-9 m/s with sub-meter
  path error, then stopped at the map ceiling because that path is higher than the
  official route.
- `route_1_3_ned.yaml`, target 8 m/s: passed the start, flew about 200 m at 2-4 m
  altitude, then stopped on a track obstacle.

These are diagnostic smoke tests, not a competition or acceptance result.

## Usage

Build and run the bridge:

```bash
export RL_POLICY_ROOT=<repo>/rl_policy
source /opt/ros/noetic/setup.bash
source <official_rmua_ws>/devel/setup.bash
cd <repo>/rl_policy/bridge
catkin_init_workspace src
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
roslaunch rl_policy_bridge rl_bridge.launch target_speed:=8.0
```

Start the official simulator first. The bridge subscribes to LiDAR and pose and publishes
`/airsim_node/drone_1/vel_body_cmd`.

## Known limitations

- Trained in the simplified `quadsim_cuda` environment; the official simulator has a much
  more aggressive velocity loop and a different track geometry. Expect a performance drop.
- Depth is a single-scan LiDAR projection; no motion compensation yet.
- The deployment bridge uses `debug/pose_gt` for state and is not a competition-legal
  localization path.
- The bridge contains a fixed-altitude/altitude-guard path for early testing; that is not
  part of the learned policy.
- VEL is used here because the policy outputs body velocity. The official main line stays
  on PWM; this branch is a training/diagnostic artifact.
- The policy's curriculum never advanced past obstacle level 2, so obstacle 3/4 results are
  zero-shot.
