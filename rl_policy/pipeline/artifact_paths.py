"""Resolve the shared artifact directory for the legacy RL training pipeline."""
import os
from pathlib import Path


SOURCE_DIR = Path(__file__).resolve().parent


def run_directory():
    configured = os.environ.get("RL_PIPELINE_RUN_DIR")
    if configured:
        return Path(configured).expanduser().resolve()

    legacy_artifacts = (
        "logs", "STOP", "results.csv", "SUMMARY.md", "best_metrics.json",
        "global_best.json", "global_best_policy.onnx", "GLOBAL_BEST.md",
    )
    if any((SOURCE_DIR / name).exists() for name in legacy_artifacts):
        return SOURCE_DIR
    return SOURCE_DIR.parents[1] / "runs" / "rl_training"


if __name__ == "__main__":
    print(run_directory())
