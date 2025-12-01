from __future__ import annotations

from typing import Callable, Dict, List


class SwarmCommunicator:
    """
    Simple in-simulation message bus for multi-robot coordination.

    Message types:
        - POSITION_UPDATE
        - TASK_CLAIM
        - COLLISION_WARNING
    """

    def __init__(self):
        self.subscribers: Dict[str, List[Callable[[dict], None]]] = {
            "POSITION_UPDATE": [],
            "TASK_CLAIM": [],
            "COLLISION_WARNING": [],
        }

    def subscribe(self, msg_type: str, callback: Callable[[dict], None]):
        if msg_type not in self.subscribers:
            raise ValueError(f"Unknown message type: {msg_type}")
        self.subscribers[msg_type].append(callback)

    def _broadcast(self, msg_type: str, payload: dict):
        if msg_type not in self.subscribers:
            return
        for cb in self.subscribers[msg_type]:
            cb(payload)

    def publish_position(self, robot_id: int, pose):
        self._broadcast(
            "POSITION_UPDATE",
            {"robot_id": robot_id, "pose": pose},
        )

    def publish_task_claim(self, robot_id: int, task_id: int):
        self._broadcast(
            "TASK_CLAIM",
            {"robot_id": robot_id, "task_id": task_id},
        )

    def publish_collision_warning(self, robot_id: int, location):
        self._broadcast(
            "COLLISION_WARNING",
            {"robot_id": robot_id, "location": location},
        )
