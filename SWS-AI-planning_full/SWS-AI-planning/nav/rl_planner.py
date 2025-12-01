from __future__ import annotations

import math
from typing import Tuple

import numpy as np
import yaml

from robot.kinematics import DifferentialDriveKinematics
from robot.sensors import SimpleLidar
from nav.q_learning import QLearningAgent
from nav.local_dwa import LocalDWA


class RLPlanner:
    """
    Bridges the world / robot simulation and the QLearningAgent.

    - Encodes (x, y) grid position into a discrete state index.
    - Defines discrete actions (forward, left, right, stop, backward).
    - Computes reward based on goal progress and collisions.
    """

    ACTIONS = [
        "FORWARD",
        "TURN_LEFT",
        "TURN_RIGHT",
        "STOP",
        "BACKWARD",
    ]

    def __init__(self, world, rl_config_path="config/rl_config.yaml", rl_model_path=None):
        self.world = world
        self.robot = DifferentialDriveKinematics(
            x=world.start[1] + 0.5,
            y=world.start[0] + 0.5,
            theta=0.0,
        )
        self.lidar = SimpleLidar(world)
        self.local_ctrl = LocalDWA()

        with open(rl_config_path, "r") as f:
            cfg = yaml.safe_load(f)

        self.grid_width = world.width
        self.grid_height = world.height
        self.num_states = self.grid_width * self.grid_height
        self.num_actions = len(self.ACTIONS)

        self.agent = QLearningAgent(
            num_states=self.num_states,
            num_actions=self.num_actions,
            alpha=cfg.get("alpha", 0.1),
            gamma=cfg.get("gamma", 0.99),
            epsilon=cfg.get("epsilon", 1.0),
            epsilon_min=cfg.get("epsilon_min", 0.05),
            epsilon_decay=cfg.get("epsilon_decay", 0.995),
        )

        # Load model if path provided and file exists
        if rl_model_path:
            import os
            if os.path.exists(rl_model_path):
                try:
                    self.agent.load(rl_model_path)
                    print(f"Loaded RL model from {rl_model_path}")
                except Exception as e:
                    print(f"Warning: Failed to load model from {rl_model_path}: {e}")

        self.last_state = self._pose_to_state_index(self.robot.pose())
        self.episode_reward = 0.0
        self.last_positions = []  # Track recent positions for stuck detection
        self.stuck_threshold = 0.1  # Distance threshold for stuck detection
        self.stuck_window = 10  # Number of steps to check for stuck

    # ------------------------------------------------------------------
    # State encoding / decoding
    # ------------------------------------------------------------------

    def _pose_to_cell(self, pose: Tuple[float, float, float]):
        x, y, _ = pose
        cell = (int(round(y)), int(round(x)))
        return cell

    def _pose_to_state_index(self, pose: Tuple[float, float, float]) -> int:
        y, x = self._pose_to_cell(pose)
        # clamp to map
        y = max(0, min(self.grid_height - 1, y))
        x = max(0, min(self.grid_width - 1, x))
        return y * self.grid_width + x

    # ------------------------------------------------------------------
    # Reward definition
    # ------------------------------------------------------------------

    def _compute_reward(self, pose, collided, reached_goal):
        # Distance-based shaping reward
        y, x, _ = pose
        gy, gx = self.world.goal
        dist = math.hypot(gx + 0.5 - x, gy + 0.5 - y)

        # Normal step penalty
        reward = -0.01

        # Reward for getting closer to the goal
        reward += 0.1 * (1.0 / (1.0 + dist))

        # Large penalty for collisions (let RL learn to avoid)
        if collided:
            reward += -5.0
        
        # Check for stuck (not moving significantly)
        self.last_positions.append((x, y))
        if len(self.last_positions) > self.stuck_window:
            self.last_positions.pop(0)
        
        if len(self.last_positions) >= self.stuck_window:
            first_pos = self.last_positions[0]
            last_pos = self.last_positions[-1]
            movement = math.hypot(last_pos[0] - first_pos[0], last_pos[1] - first_pos[1])
            if movement < self.stuck_threshold:
                reward += -0.5  # Penalty for being stuck
        
        if reached_goal:
            reward += 10.0

        return reward

    # ------------------------------------------------------------------
    # Main step
    # ------------------------------------------------------------------

    def step(self, dt=0.1, train=True):
        """
        One RL step: choose action, simulate, compute reward, update agent.

        Returns
        -------
        (v, omega, info)
        """
        pose = self.robot.pose()
        state = self._pose_to_state_index(pose)
        action_idx = self.agent.select_action(state, train=train)
        action = self.ACTIONS[action_idx]

        # Sample LiDAR
        lidar_distances = self.lidar.sense(*pose)

        # Map discrete action to (v, omega)
        v, omega = self._action_to_command(action, pose, lidar_distances)

        # Simulate robot
        self.robot.step(v, omega, dt)
        new_pose = self.robot.pose()
        collided = not self._is_cell_free(new_pose)
        reached_goal = self._is_at_goal(new_pose)

        reward = self._compute_reward(new_pose, collided, reached_goal)
        next_state = self._pose_to_state_index(new_pose)

        self.agent.observe(state, action_idx, reward, next_state, reached_goal or collided)
        self.episode_reward += reward
        self.last_state = next_state

        info = {
            "pose": new_pose,
            "collided": collided,
            "reached_goal": reached_goal,
            "reward": reward,
            "episode_reward": self.episode_reward,
        }

        return v, omega, info

    def _is_cell_free(self, pose):
        cell = self._pose_to_cell(pose)
        return self.world.is_free(cell)

    def _is_at_goal(self, pose):
        cell = self._pose_to_cell(pose)
        return cell == self.world.goal

    def _action_to_command(self, action, pose, lidar_distances):
        if action == "FORWARD":
            # Use local controller towards goal cell
            return self.local_ctrl.compute_control(pose, self.world.goal, lidar_distances)
        elif action == "BACKWARD":
            # Move backwards a bit
            v = -0.5
            omega = 0.0
            return v, omega
        elif action == "TURN_LEFT":
            return 0.0, 1.5
        elif action == "TURN_RIGHT":
            return 0.0, -1.5
        elif action == "STOP":
            return 0.0, 0.0
        else:
            return 0.0, 0.0

    def reset_episode(self):
        self.robot = DifferentialDriveKinematics(
            x=self.world.start[1] + 0.5,
            y=self.world.start[0] + 0.5,
            theta=0.0,
        )
        self.episode_reward = 0.0
        self.last_positions = []  # Reset stuck detection
        self.agent.start_episode()
        self.last_state = self._pose_to_state_index(self.robot.pose())
