"""Run the paired HITSZ simulation evaluation for a native PPO checkpoint."""

import argparse
import os
from pathlib import Path
import subprocess
import sys


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ppo-root", required=True, type=Path, help="ruma2026-PPO checkout")
    parser.add_argument("--hitsz-root", required=True, type=Path, help="HITSZ rmua_rl checkout")
    parser.add_argument("--out", required=True, type=Path, help="new output directory")
    parser.add_argument("--checkpoint", type=Path,
                        default=Path(__file__).resolve().parents[1] / "policy/model_3300.pt")
    parser.add_argument("--v12", type=Path, help="defaults to PPO_ROOT/.hitsz-repro/v12.onnx")
    parser.add_argument("--verify-repeat", action="store_true")
    args = parser.parse_args()

    ppo_root = args.ppo_root.resolve()
    hitsz_root = args.hitsz_root.resolve()
    checkpoint = args.checkpoint.resolve()
    v12 = (args.v12 or ppo_root / ".hitsz-repro/v12.onnx").resolve()
    for path in (ppo_root / "ruma_ppo/evaluation/harness.py",
                 hitsz_root / "RL/rl_env_wrapper.py", checkpoint, v12):
        if not path.is_file():
            parser.error(f"required file is missing: {path}")

    env = os.environ.copy()
    env["HITSZ_ROOT"] = str(hitsz_root)
    python_paths = [str(ppo_root), str(hitsz_root / "Env/src"), str(hitsz_root / "RL/rsl_rl")]
    if env.get("PYTHONPATH"):
        python_paths.append(env["PYTHONPATH"])
    env["PYTHONPATH"] = os.pathsep.join(python_paths)
    command = [
        sys.executable, "-m", "ruma_ppo.evaluation.harness", "--suite", "val192",
        "--native-ppo", str(checkpoint), "--v12", str(v12), "--out", str(args.out.resolve()),
    ]
    if args.verify_repeat:
        command.append("--verify-repeat")
    return subprocess.run(command, cwd=ppo_root, env=env, check=False).returncode


if __name__ == "__main__":
    sys.exit(main())
