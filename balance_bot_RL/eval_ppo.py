import time

t0 = time.perf_counter()
print("1. Importing libraries...", flush=True)

import torch
torch.set_num_threads(1)  # Stops OpenMP thread overhead on tiny MLPs

import mujoco.viewer
from stable_baselines3 import PPO
from balance_env import SelfBalanceRobotEnv

print(f"2. Imports done ({time.perf_counter() - t0:.1f}s). Loading env...", flush=True)
# Keep render_mode=None so env.step() does not sync/sleep on every 5 ms step
env = SelfBalanceRobotEnv(xml_path="robot.xml", render_modes=None, max_steps=4000)

print(f"3. Env loaded ({time.perf_counter() - t0:.1f}s). Loading PPO model...", flush=True)
model = PPO.load("models/ppo_balance_phase1", device="cpu")

print(f"4. Model loaded ({time.perf_counter() - t0:.1f}s). Launching viewer...", flush=True)
obs, _ = env.reset()

dt = env.model.opt.timestep
render_every = 4  # 200 Hz physics / 4 = 50 Hz visual refresh
target_frame_time = dt * render_every
step_i = 0

with mujoco.viewer.launch_passive(env.model, env.data) as viewer:
    print(f"5. Viewer open ({time.perf_counter() - t0:.1f}s)!", flush=True)
    frame_start = time.perf_counter()

    while viewer.is_running():
        action, _ = model.predict(obs, deterministic=True)
        obs, reward, terminated, truncated, _ = env.step(action)
        step_i += 1

        if step_i % render_every == 0:
            viewer.sync()
            elapsed = time.perf_counter() - frame_start
            if elapsed < target_frame_time:
                time.sleep(target_frame_time - elapsed)
            frame_start = time.perf_counter()

        if terminated or truncated:
            obs, _ = env.reset()

env.close()