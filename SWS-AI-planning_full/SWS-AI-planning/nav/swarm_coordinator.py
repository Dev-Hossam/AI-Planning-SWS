from __future__ import annotations

import math
from typing import Dict, List, Optional, Tuple

from robot.kinematics import DifferentialDriveKinematics
from robot.sensors import SimpleLidar
from nav.local_dwa import LocalDWA
from nav.communication import SwarmCommunicator


class TaskAllocator:
    """
    Coordinates task (goal) allocation among swarm robots.
    Uses greedy nearest-goal assignment via TASK_CLAIM messages.
    """

    def __init__(self, goals: List[Tuple[int, int]], communicator: SwarmCommunicator):
        self.goals = goals  # List of (y, x) goal cells
        self.communicator = communicator
        self.claimed_goals: Dict[int, int] = {}  # robot_id -> goal_index
        self.available_goals = set(range(len(goals)))

    def claim_nearest_goal(self, robot_id: int, robot_pose: Tuple[float, float, float]) -> Optional[Tuple[int, int]]:
        """
        Find and claim the nearest unclaimed goal for this robot.
        Returns the goal cell (y, x) or None if all goals are claimed.
        """
        x, y, _ = robot_pose
        
        # Find nearest available goal
        best_goal_idx = None
        best_dist = float('inf')
        
        for goal_idx in self.available_goals:
            gy, gx = self.goals[goal_idx]
            dist = math.hypot(gx + 0.5 - x, gy + 0.5 - y)
            if dist < best_dist:
                best_dist = dist
                best_goal_idx = goal_idx
        
        if best_goal_idx is not None:
            # Claim this goal
            self.claimed_goals[robot_id] = best_goal_idx
            self.available_goals.remove(best_goal_idx)
            self.communicator.publish_task_claim(robot_id, best_goal_idx)
            return self.goals[best_goal_idx]
        
        return None

    def get_assigned_goal(self, robot_id: int) -> Optional[Tuple[int, int]]:
        """Get the goal assigned to a robot, or None if not assigned."""
        goal_idx = self.claimed_goals.get(robot_id)
        if goal_idx is not None:
            return self.goals[goal_idx]
        return None

    def on_task_claim(self, robot_id: int, goal_idx: int):
        """Handle a TASK_CLAIM message from another robot."""
        if goal_idx in self.available_goals:
            self.available_goals.remove(goal_idx)
            self.claimed_goals[robot_id] = goal_idx


class SwarmRobot:
    """
    Encapsulates one robot in the swarm, with simple avoidance
    of other robots using shared positions.
    """

    def __init__(self, robot_id: int, world, communicator: SwarmCommunicator, robot_config=None, assigned_goal=None, task_allocator=None):
        self.robot_id = robot_id
        self.world = world
        self.comm = communicator
        self.task_allocator = task_allocator
        self.assigned_goal = assigned_goal  # (y, x) goal cell assigned to this robot

        # Place robots at slightly different starting cells
        start_offset = (robot_id, robot_id)
        sy = min(world.height - 2, world.start[0] + start_offset[0])
        sx = min(world.width - 2, world.start[1] + start_offset[1])

        self.robot = DifferentialDriveKinematics(x=sx + 0.5, y=sy + 0.5, theta=0.0)
        self.lidar = SimpleLidar(world)
        
        # Use config for LocalDWA if provided
        if robot_config:
            max_v = robot_config.get("max_v", 1.0)
            max_omega = robot_config.get("max_omega", 1.5)
            self.local_ctrl = LocalDWA(max_v=max_v, max_omega=max_omega)
        else:
            self.local_ctrl = LocalDWA()
        
        self.other_positions: Dict[int, Tuple[float, float, float]] = {}

        # Subscribe to position updates and task claims
        self.comm.subscribe("POSITION_UPDATE", self._on_position_update)
        if self.task_allocator:
            self.comm.subscribe("TASK_CLAIM", self._on_task_claim)

    def _on_position_update(self, msg: dict):
        rid = msg["robot_id"]
        if rid == self.robot_id:
            return
        self.other_positions[rid] = msg["pose"]

    def _on_task_claim(self, msg: dict):
        """Handle TASK_CLAIM message from another robot."""
        if self.task_allocator:
            self.task_allocator.on_task_claim(msg["robot_id"], msg["task_id"])

    def step(self, dt=0.1):
        pose = self.robot.pose()
        
        # Get target goal (assigned goal or default world goal)
        target_goal = self.assigned_goal if self.assigned_goal else self.world.goal
        
        # If no assigned goal and task allocator exists, try to claim one
        if not self.assigned_goal and self.task_allocator:
            claimed = self.task_allocator.claim_nearest_goal(self.robot_id, pose)
            if claimed:
                self.assigned_goal = claimed
                target_goal = claimed
            else:
                # Check if we have an assigned goal from allocator
                assigned = self.task_allocator.get_assigned_goal(self.robot_id)
                if assigned:
                    self.assigned_goal = assigned
                    target_goal = assigned
        
        lidar_distances = self.lidar.sense(*pose)
        v, omega = self.local_ctrl.compute_control(pose, target_goal, lidar_distances)

        # Simple repulsion from nearby robots
        for rid, other_pose in self.other_positions.items():
            ox, oy, _ = other_pose
            x, y, _ = pose
            dist = math.hypot(ox - x, oy - y)
            if dist < 1.0:
                # turn away
                omega += 1.0 if (oy - y) * (ox - x) >= 0 else -1.0

        self.robot.step(v, omega, dt)
        self.comm.publish_position(self.robot_id, self.robot.pose())
        return self.robot.pose()
