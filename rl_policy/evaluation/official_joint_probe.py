"""Compatibility entry point for the model_3300 VEL simulator probe."""
from rl_policy.runtime.official_joint_probe import POLICY_PERIOD_S, beta_takeoff_velocity, main, run
from rl_policy.runtime.vel_output import VEL_ACCELERATION, velocity_message


if __name__ == "__main__":
    raise SystemExit(main())
