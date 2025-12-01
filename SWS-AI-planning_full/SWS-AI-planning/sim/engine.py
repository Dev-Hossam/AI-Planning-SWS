import math
from typing import Optional

import pygame
import yaml

from sim.world import World
from sim.actors import spawn_random_actors
from robot.kinematics import DifferentialDriveKinematics
from robot.sensors import SimpleLidar
from nav.a_star import a_star_search
from nav.local_dwa import LocalDWA
from nav.rl_planner import RLPlanner
from nav.task_fsm import TaskFSM
from nav.slam import OccupancyGridSLAM


CELL_SIZE = 20
WINDOW_MARGIN = 40
BG_COLOR = (30, 30, 30)
FREE_COLOR = (50, 50, 50)
OBST_COLOR = (120, 120, 120)
START_COLOR = (50, 200, 50)
GOAL_COLOR = (200, 50, 50)
ROBOT_COLOR = (50, 150, 250)
ACTOR_COLOR = (250, 200, 50)


class SingleRobotEngine:
    def __init__(self, mode="classical", render=True, baseline_config_path="config/baseline.yaml", rl_model_path=None, rl_auto_save=False, enable_slam=False):
        self.mode = mode
        self.render = render
        self.rl_model_path = rl_model_path
        self.rl_auto_save = rl_auto_save
        self.enable_slam = enable_slam

        # Load baseline config
        baseline_config = None
        try:
            with open(baseline_config_path, "r") as f:
                baseline_config = yaml.safe_load(f)
        except FileNotFoundError:
            print(f"Warning: {baseline_config_path} not found, using defaults")

        # Initialize world with config
        world_config = baseline_config.get("world", {}) if baseline_config else {}
        self.world = World(config=world_config)
        
        # Get robot config
        robot_config = baseline_config.get("robot", {}) if baseline_config else {}
        max_v = robot_config.get("max_v", 1.0)
        max_omega = robot_config.get("max_omega", 1.5)

        self.actors = spawn_random_actors(self.world, count=3)

        if mode == "rl":
            self.planner = RLPlanner(self.world, rl_model_path=rl_model_path)
            self.robot = self.planner.robot
            self.lidar = self.planner.lidar
        else:
            self.robot = DifferentialDriveKinematics(
                x=self.world.start[1] + 0.5,
                y=self.world.start[0] + 0.5,
                theta=0.0,
            )
            self.lidar = SimpleLidar(self.world)
            self.local_ctrl = LocalDWA(max_v=max_v, max_omega=max_omega)
            self.path = a_star_search(self.world, self.world.start, self.world.goal)
            self.path_index = 0
            self.fsm = TaskFSM()
            if self.path:
                self.fsm.start_navigation()

        # Initialize SLAM if enabled
        self.slam = None
        if enable_slam:
            self.slam = OccupancyGridSLAM(self.world)

        if self.render:
            w = self.world.width * CELL_SIZE + 2 * WINDOW_MARGIN
            h = self.world.height * CELL_SIZE + 2 * WINDOW_MARGIN
            self.screen = pygame.display.set_mode((w, h))
            pygame.display.set_caption(f"Smart Warehouse - mode: {self.mode}")
        else:
            self.screen = None

    def run(self):
        clock = pygame.time.Clock()
        running = True
        dt = 0.1

        while running:
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False

            # Step actors
            for actor in self.actors:
                actor.step()

            # Update SLAM if enabled
            if self.slam:
                pose = self.robot.pose()
                self.slam.update(pose)

            if self.mode == "rl":
                v, omega, info = self.planner.step(dt=dt, train=True)
                if info["reached_goal"]:
                    print("Goal reached! Episode reward:", info["episode_reward"])
                    # Auto-save model if enabled
                    if self.rl_auto_save and self.rl_model_path:
                        self.planner.agent.save(self.rl_model_path)
                        print(f"Model saved to {self.rl_model_path}")
                    self.planner.reset_episode()
            else:
                self._step_classical(dt)

            if self.render:
                self._draw()
                pygame.display.flip()
                clock.tick(30)

    # --------------------------------------------------------------
    # Classical planning step
    # --------------------------------------------------------------

    def _step_classical(self, dt):
        if not self.path or self.path_index >= len(self.path):
            return

        target_cell = self.path[self.path_index]
        pose = self.robot.pose()
        lidar = self.lidar.sense(*pose)
        v, omega = self.local_ctrl.compute_control(pose, target_cell, lidar)
        self.robot.step(v, omega, dt)

        # advance along path when close to target cell
        x, y, _ = self.robot.pose()
        ty, tx = target_cell
        cx = tx + 0.5
        cy = ty + 0.5
        if math.hypot(cx - x, cy - y) < 0.3:
            self.path_index += 1
            if self.path_index >= len(self.path):
                self.fsm.reach_goal()
                print("Goal reached via classical planner.")

    # --------------------------------------------------------------
    # Rendering
    # --------------------------------------------------------------

    def _draw_grid(self):
        for y in range(self.world.height):
            for x in range(self.world.width):
                rect = pygame.Rect(
                    WINDOW_MARGIN + x * CELL_SIZE,
                    WINDOW_MARGIN + y * CELL_SIZE,
                    CELL_SIZE,
                    CELL_SIZE,
                )
                if (y, x) == self.world.start:
                    color = START_COLOR
                elif (y, x) == self.world.goal:
                    color = GOAL_COLOR
                elif self.world.grid[y, x] == 1:
                    color = OBST_COLOR
                else:
                    color = FREE_COLOR
                pygame.draw.rect(self.screen, color, rect)

    def _draw_robot(self):
        x, y, theta = self.robot.pose()
        px = WINDOW_MARGIN + x * CELL_SIZE
        py = WINDOW_MARGIN + y * CELL_SIZE
        radius = CELL_SIZE // 3
        pygame.draw.circle(self.screen, ROBOT_COLOR, (int(px), int(py)), radius)
        # heading
        hx = px + radius * math.cos(theta)
        hy = py + radius * math.sin(theta)
        pygame.draw.line(self.screen, (255, 255, 255), (px, py), (hx, hy), 2)

    def _draw_actors(self):
        for actor in self.actors:
            y, x = actor.position
            px = WINDOW_MARGIN + (x + 0.5) * CELL_SIZE
            py = WINDOW_MARGIN + (y + 0.5) * CELL_SIZE
            r = CELL_SIZE // 3
            pygame.draw.circle(self.screen, ACTOR_COLOR, (int(px), int(py)), r)

    def _draw_slam_overlay(self):
        """Draw SLAM occupancy grid as semi-transparent overlay."""
        if not self.slam:
            return
        
        slam_map = self.slam.get_occupancy_grid()
        for y in range(self.world.height):
            for x in range(self.world.width):
                prob = slam_map[y, x]
                if prob > 0.3:  # Only draw if probability is significant
                    rect = pygame.Rect(
                        WINDOW_MARGIN + x * CELL_SIZE,
                        WINDOW_MARGIN + y * CELL_SIZE,
                        CELL_SIZE,
                        CELL_SIZE,
                    )
                    # Color: red for occupied (high prob), green for free (low prob)
                    if prob > 0.5:
                        color = (int(255 * prob), 0, 0, int(128 * prob))  # Red with transparency
                    else:
                        color = (0, int(255 * (1 - prob)), 0, int(128 * (1 - prob)))  # Green with transparency
                    # Create a surface for transparency
                    s = pygame.Surface((CELL_SIZE, CELL_SIZE))
                    s.set_alpha(int(128 * prob))
                    s.fill((int(255 * prob) if prob > 0.5 else 0, 0 if prob > 0.5 else int(255 * (1 - prob)), 0))
                    self.screen.blit(s, rect)

    def _draw(self):
        self.screen.fill(BG_COLOR)
        self._draw_grid()
        if self.slam:
            self._draw_slam_overlay()
        self._draw_actors()
        self._draw_robot()
