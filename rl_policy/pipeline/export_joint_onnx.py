"""Export the native joint PPO actor with an explicit recurrent state and gate input."""

import argparse
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ppo-root", required=True, type=Path)
    parser.add_argument("--hitsz-root", required=True, type=Path)
    parser.add_argument("--checkpoint", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    if args.output.exists():
        parser.error("output already exists")
    hitsz = args.hitsz_root.resolve()
    os.environ["HITSZ_ROOT"] = str(hitsz)
    sys.path[:0] = [str(args.ppo_root.resolve()), str(hitsz), str(hitsz / "RL/rsl_rl")]

    import numpy as np
    import onnxruntime as ort
    import torch
    from tensordict import TensorDict
    from ruma_ppo.training.hitsz_joint import GateActorCritic, OccupancyConfig

    torch.set_num_threads(1)
    checkpoint = torch.load(args.checkpoint, map_location="cpu", weights_only=True)
    recipe = checkpoint["recipe"]
    revision = subprocess.check_output(["git", "-C", str(hitsz), "rev-parse", "HEAD"], text=True).strip()
    if recipe["hitsz_commit"] != revision:
        parser.error("checkpoint and HITSZ revisions differ")
    if recipe["variant"] != "joint" or recipe["additions"].get("gate_future", {}).get("enabled"):
        parser.error("expected joint PPO without gate_future inputs")

    cfg = recipe["train"]["policy"].copy()
    cfg.pop("class_name")
    cfg["base_model_path"] = None
    model = GateActorCritic(
        None, recipe["train"]["obs_groups"], checkpoint["model_state_dict"]["actor_head.weight"].shape[0],
        occupancy=OccupancyConfig(**recipe["additions"]["occupancy"]), **cfg,
    ).eval()
    model.load_state_dict(checkpoint["model_state_dict"])
    if model.memory_a.num_layers != 1:
        parser.error("expected a single recurrent layer")

    class JointActor(torch.nn.Module):
        def __init__(self, policy):
            super().__init__()
            self.policy = policy

        def forward(self, depth, state, gate, hx):
            policy = self.policy
            encoder = policy.actor_encoder
            visual = encoder.stem(depth).flatten(1)
            features = encoder.act(visual + encoder.v_proj(state) + policy.actor_gate(gate))
            output, next_hx = policy.memory_a._forward_sequence(features.unsqueeze(0), hx.unsqueeze(0))
            hidden = output[0]
            forecast = policy.forecast(hidden)
            action = policy.actor_head(policy.act_fn(hidden)) + policy.forecast_velocity(forecast.sigmoid())
            return action, next_hx[0]

    names = ("depth", "state", "gate", "hx")
    outputs = ("act", "next_hx")
    generator = torch.Generator().manual_seed(123)
    hidden = torch.zeros(1, model.memory_a.hidden_dim)

    def sample():
        return (
            torch.rand(1, 1, model.actor_encoder.img_height, model.actor_encoder.img_width, generator=generator),
            torch.randn(1, model.actor_encoder.v_proj.in_features, generator=generator),
            torch.randn(1, model.actor_gate.in_features, generator=generator),
        )

    with torch.no_grad(), TemporaryDirectory(dir=args.output.parent) as temporary:
        exported = Path(temporary) / "policy.onnx"
        torch.onnx.export(JointActor(model), (*sample(), hidden), str(exported), opset_version=14,
                          input_names=names, output_names=outputs)
        actual_hx = hidden.numpy()
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        session = ort.InferenceSession(str(exported), options, providers=["CPUExecutionProvider"])
        for _ in range(12):
            samples = sample()
            obs = TensorDict(dict(zip(names, samples)), batch_size=[1])
            expected = model.act_inference(obs)
            feeds = dict(zip(names, (*(value.numpy() for value in samples), actual_hx)))
            action, actual_hx = session.run(list(outputs), feeds)
            np.testing.assert_allclose(action, expected.numpy(), rtol=1e-4, atol=1e-4)
            np.testing.assert_allclose(actual_hx, model.memory_a.hidden_state[0].numpy(), rtol=1e-4, atol=1e-4)
        exported.rename(args.output)
    print(f"{args.output}: 12 recurrent steps match native PPO")


if __name__ == "__main__":
    main()
