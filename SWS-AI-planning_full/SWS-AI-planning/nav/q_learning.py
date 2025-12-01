from __future__ import annotations

import os
from typing import Any

import numpy as np

from .rl_agent import RLAgent


class QLearningAgent(RLAgent):
    """
    Tabular Q-learning agent with epsilon-greedy exploration.
    """

    def __init__(
        self,
        num_states: int,
        num_actions: int,
        alpha: float = 0.1,
        gamma: float = 0.99,
        epsilon: float = 1.0,
        epsilon_min: float = 0.05,
        epsilon_decay: float = 0.995,
        init_q: float = 0.0,
    ):
        super().__init__(num_actions=num_actions, gamma=gamma)
        if num_states <= 0:
            raise ValueError("num_states must be positive")
        self.num_states = int(num_states)
        self.alpha = float(alpha)
        self.epsilon = float(epsilon)
        self.epsilon_min = float(epsilon_min)
        self.epsilon_decay = float(epsilon_decay)

        self.q_table = np.full(
            (self.num_states, self.num_actions),
            fill_value=float(init_q),
            dtype=np.float32,
        )

    def _state_to_index(self, state: Any) -> int:
        if isinstance(state, (int, np.integer)):
            idx = int(state)
        else:
            raise TypeError(
                "QLearningAgent expects 'state' to be an int index. "
                "Use RLPlanner to encode (x, y, etc.) into a discrete index."
            )
        if not (0 <= idx < self.num_states):
            raise ValueError(f"state index {idx} out of range [0, {self.num_states})")
        return idx

    def _decay_epsilon(self) -> None:
        self.epsilon = max(self.epsilon_min, self.epsilon * self.epsilon_decay)

    def select_action(self, state: Any, train: bool = True) -> int:
        s = self._state_to_index(state)
        if train and np.random.rand() < self.epsilon:
            action = int(np.random.randint(self.num_actions))
        else:
            action = int(np.argmax(self.q_table[s]))
        self.global_step += 1
        return action

    def observe(
        self,
        state: Any,
        action: int,
        reward: float,
        next_state: Any,
        done: bool,
    ) -> None:
        s = self._state_to_index(state)
        s_next = self._state_to_index(next_state)
        if not (0 <= action < self.num_actions):
            raise ValueError(f"action {action} out of range [0, {self.num_actions})")

        q_sa = self.q_table[s, action]
        if done:
            target = float(reward)
        else:
            target = float(reward) + self.gamma * float(np.max(self.q_table[s_next]))
        self.q_table[s, action] = q_sa + self.alpha * (target - q_sa)
        self._decay_epsilon()

    def save(self, path: str) -> None:
        os.makedirs(os.path.dirname(path), exist_ok=True)
        np.savez_compressed(
            path,
            q_table=self.q_table,
            num_states=self.num_states,
            num_actions=self.num_actions,
            alpha=self.alpha,
            gamma=self.gamma,
            epsilon=self.epsilon,
            epsilon_min=self.epsilon_min,
            epsilon_decay=self.epsilon_decay,
        )

    def load(self, path: str) -> None:
        data = np.load(path)
        self.q_table = data["q_table"].astype(np.float32)
        self.num_states = int(data["num_states"])
        self.num_actions = int(data["num_actions"])
        self.alpha = float(data["alpha"])
        self.gamma = float(data["gamma"])
        self.epsilon = float(data["epsilon"])
        self.epsilon_min = float(data["epsilon_min"])
        self.epsilon_decay = float(data["epsilon_decay"])
