import os
import torch.nn as nn
from stable_baselines3 import PPO
from stable_baselines3.common.callbacks import CheckpointCallback
from stable_baselines3.common.env_checker import check_env
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.vec_env import SubprocVecEnv
from balance_env import SelfBalanceRobotEnv

def main():
    os.makedirs("models", exist_ok=True)
    os.makedirs("tb_logs", exist_ok=True)

    env_kwargs = {
        "xml_path": "robot.xml",
        "max_steps": 2000,
        "use_pos_penalty": True,  # Flip to True for Phase 2 fine-tuning
    }

    # Quick Gymnasium API sanity check before spawning parallel workers
    check_env(SelfBalanceRobotEnv(**env_kwargs), warn=True)

    # Parallel CPU environments (required __main__ guard for Windows)
    n_envs = 8
    vec_env = make_vec_env(
        SelfBalanceRobotEnv,
        n_envs=n_envs,
        env_kwargs=env_kwargs,
        vec_env_cls=SubprocVecEnv,
    )

    checkpoint_cb = CheckpointCallback(
        save_freq=max(50_000 // n_envs, 1),
        save_path="./models/checkpoints/",
        name_prefix="ppo_balance",
    )

    model = PPO.load(
    "models/ppo_balance_phase1",
    env=vec_env,
    learning_rate=1e-4,  # Lower LR for stable fine-tuning
    tensorboard_log="./tb_logs/",
)

    model.learn(
        total_timesteps=500_000,
        callback=checkpoint_cb,
        tb_log_name="ppo_phase2",
    )
    model.save("models/ppo_balance_phase2")

    # model.save("models/ppo_balance_phase1")
    vec_env.close()


if __name__ == "__main__":
    main()