from __future__ import annotations

from abc import ABC, abstractmethod
from typing import Any, Dict


class RLAgent(ABC):
    """
    Base class for RL agents.

    Environment-agnostic: states and actions are represented by
    generic Python types, but actions are assumed to be integer indices.
    """

    def __init__(self, num_actions: int, gamma: float = 0.99, **hyperparams: Any):
        if num_actions <= 0:
            raise ValueError("num_actions must be positive")

        self.num_actions = int(num_actions)
        self.gamma = float(gamma)
        self.hyperparams: Dict[str, Any] = dict(hyperparams)
        self.global_step = 0
        self.episode_index = 0

    @abstractmethod
    def select_action(self, state: Any, train: bool = True) -> int:
        """Choose an action index for the given state."""
        raise NotImplementedError

    @abstractmethod
    def observe(
        self,
        state: Any,
        action: int,
        reward: float,
        next_state: Any,
        done: bool,
    ) -> None:
        """Observe a transition and update internal parameters."""
        raise NotImplementedError

    def start_episode(self) -> None:
        self.episode_index += 1

    def end_episode(self) -> None:
        pass

    def save(self, path: str) -> None:
        raise NotImplementedError(f"{self.__class__.__name__}.save() not implemented")

    def load(self, path: str) -> None:
        raise NotImplementedError(f"{self.__class__.__name__}.load() not implemented")
