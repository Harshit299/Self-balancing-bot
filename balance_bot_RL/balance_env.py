import gymnasium as gym
import numpy as np
import mujoco as mj
import mujoco.viewer as mv
import time

class SelfBalanceRobotEnv(gym.Env):
    metadata = {"render_modes": ["human"], "render_fps": 160}

    def __init__(self, 
                 xml_path: str = "robot.xml",
                 render_modes: str | None = None,
                 max_steps: int = 2000,
                 max_tilt_rad: float = 0.6,
                 init_tilt: float = 0.06,
                 use_pos_penalty: bool = False):
        
        super(SelfBalanceRobotEnv, self).__init__()

        self.model = mj.MjModel.from_xml_path(xml_path)
        self.data = mj.MjData(self.model)
        self.dt = self.model.opt.timestep
        self.render_mode = self.render_mode
        self.max_steps = max_steps
        self.max_pitch_rad = max_tilt_rad
        self.init_pitch_range = init_tilt
        self.use_pos_penalty = use_pos_penalty
        self.viewer = None
        self.step_count = 0
        self.pitch_est = 0.0
        self.alpha = 0.98  # Complementary filter weight

        self.observation_space = gym.spaces.Box(low = -np.inf, high = np.inf, shape = (4,), dtype = np.float32)
        self.action_space = gym.spaces.Box(low = -1.0, high = 1.0, shape = (2,), dtype = np.float32)

    def _get_true_pitch(self) -> float:
        """Chassis pitch (rad) around +Y from the freejoint quaternion [w, x, y, z]."""
        w, x, y, z = self.data.qpos[3:7]
        sinp = np.clip(2.0 * (w * y - z * x), -1.0, 1.0)
        return float(np.arcsin(sinp))

    def _update_pitch_estimate(self) -> tuple[float, float]:
        """Complementary filter using simulated IMU accel & gyro (X-fwd, Y-left, Z-up)."""
        accel = self.data.sensor("imu_accel").data
        gyro = self.data.sensor("imu_gyro").data

        pitch_rate = float(gyro[1])  # Angular velocity around +Y
        # Forward pitch (+Y rotation) tilts +X downward -> ax = -g*sin(theta), az = g*cos(theta)
        pitch_accel = float(np.arctan2(-accel[0], accel[2]))

        self.pitch_est = (
            self.alpha * (self.pitch_est + pitch_rate * self.dt)
            + (1.0 - self.alpha) * pitch_accel
        )
        return self.pitch_est, pitch_rate

    def _get_obs(self, update_filter: bool = True) -> np.ndarray:
        if update_filter:
            pitch, pitch_rate = self._update_pitch_estimate()
        else:
            pitch = self.pitch_est
            pitch_rate = float(self.data.sensor("imu_gyro").data[1])

        w_left = float(self.data.sensor("left_enc_vel").data[0])
        w_right = float(self.data.sensor("right_enc_vel").data[0])
        return np.array([pitch, pitch_rate, w_left, w_right], dtype=np.float32)

    def reset(self, *, seed: int | None = None, options: dict | None = None):
        super().reset(seed=seed)
        mj.mj_resetData(self.model, self.data)
        self.step_count = 0

        # Apply small random initial pitch around +Y: quat = [cos(a/2), 0, sin(a/2), 0]
        init_pitch = float(
            self.np_random.uniform(-self.init_pitch_range, self.init_pitch_range)
        )
        self.data.qpos[3:7] = [
            np.cos(init_pitch / 2.0),
            0.0,
            np.sin(init_pitch / 2.0),
            0.0,
        ]
        mj.mj_forward(self.model, self.data)

        self.pitch_est = init_pitch
        obs = self._get_obs(update_filter=False)
        return obs, {}

    def step(self, action: np.ndarray):
        action = np.clip(action, -1.0, 1.0)
        self.data.ctrl[:] = action

        mj.mj_step(self.model, self.data)
        self.step_count += 1

        obs = self._get_obs(update_filter=True)
        pitch_est, pitch_rate, _, _ = obs
        true_pitch = self._get_true_pitch()

        # Reward function (Phase 1: upright + smooth effort)
        reward = (
            np.cos(true_pitch)
            - 0.01 * (pitch_rate ** 2)
            - 0.01 * float(np.sum(action ** 2))
        )

        # Phase 2: hold position & prevent spinning in place
        if self.use_pos_penalty:
            x, y = self.data.qpos[0], self.data.qpos[1]
            yaw_rate = self.data.qvel[5]
            reward -= 0.2 * (x ** 2 + y ** 2) + 0.05 * (yaw_rate ** 2)

        terminated = bool(abs(true_pitch) > self.max_pitch_rad)
        truncated = bool(self.step_count >= self.max_steps)

        if self.render_mode == "human":
            self.render()

        info = {"true_pitch": true_pitch, "pitch_est": pitch_est}
        return obs, float(reward), terminated, truncated, info

    def render(self):
        if self.viewer is None:
            self.viewer = mj.viewer.launch_passive(self.model, self.data)
        if self.viewer.is_running():
            self.viewer.sync()
            time.sleep(self.dt)

    def close(self):
        if self.viewer is not None:
            self.viewer.close()
            self.viewer = None