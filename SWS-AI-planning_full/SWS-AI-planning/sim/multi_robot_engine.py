import math

import pygame
import yaml

from sim.world import World
from sim.actors import spawn_random_actors
from nav.communication import SwarmCommunicator
from nav.swarm_coordinator import SwarmRobot, TaskAllocator
from nav.slam import OccupancyGridSLAM

CELL_SIZE = 20
WINDOW_MARGIN = 40
BG_COLOR = (30, 30, 30)
FREE_COLOR = (50, 50, 50)
OBST_COLOR = (120, 120, 120)
START_COLOR = (50, 200, 50)
GOAL_COLOR = (200, 50, 50)
ACTOR_COLOR = (250, 200, 50)
ROBOT_COLORS = [
    (50, 150, 250),
    (200, 100, 200),
    (100, 200, 100),
    (200, 200, 50),
]


class MultiRobotEngine:
    def __init__(self, render=True, num_robots=None, swarm_config_path="config/swarm_config.yaml", baseline_config_path="config/baseline.yaml", actors_config_path="config/actors.yaml", scenario="S6", enable_slam=False):
        self.render = render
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
        
        # Load scenario config
        scenario_config = None
        goals = None
        actor_count = 3
        try:
            with open(actors_config_path, "r") as f:
                actors_config = yaml.safe_load(f)
                if scenario in actors_config:
                    scenario_config = actors_config[scenario]
                    goals = scenario_config.get("goals")
                    actor_count = scenario_config.get("actors", {}).get("count", 3)
                    if num_robots is None:
                        num_robots = scenario_config.get("num_robots", 3)
        except FileNotFoundError:
            print(f"Warning: {actors_config_path} not found, using defaults")
        
        # Spawn actors
        self.actors = spawn_random_actors(self.world, count=actor_count)
        
        self.communicator = SwarmCommunicator()
        
        # Load num_robots from swarm config if not provided
        if num_robots is None:
            try:
                with open(swarm_config_path, "r") as f:
                    cfg = yaml.safe_load(f)
                num_robots = cfg.get("num_robots", 3)
            except FileNotFoundError:
                print(f"Warning: {swarm_config_path} not found, using default num_robots=3")
                num_robots = 3
        
        # Initialize task allocator if we have multiple goals (S6 scenario)
        self.task_allocator = None
        if goals and len(goals) > 0:
            self.task_allocator = TaskAllocator(goals, self.communicator)
        
        # Create robots with task allocator
        self.robots = [
            SwarmRobot(i, self.world, self.communicator, robot_config=robot_config, task_allocator=self.task_allocator) for i in range(num_robots)
        ]

        # Initialize SLAM if enabled (uses first robot's pose)
        self.slam = None
        if enable_slam:
            self.slam = OccupancyGridSLAM(self.world)

        if self.render:
            w = self.world.width * CELL_SIZE + 2 * WINDOW_MARGIN
            h = self.world.height * CELL_SIZE + 2 * WINDOW_MARGIN
            self.screen = pygame.display.set_mode((w, h))
            pygame.display.set_caption("Smart Warehouse - Swarm mode")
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

            poses = [robot.step(dt=dt) for robot in self.robots]

            # Update SLAM if enabled (using first robot's pose)
            if self.slam and len(poses) > 0:
                self.slam.update(poses[0])

            if self.render:
                self._draw(poses)
                pygame.display.flip()
                clock.tick(30)

    # --------------------------------------------------------------
    # Rendering helpers
    # --------------------------------------------------------------

    def _draw_grid(self):
        # Collect all goals (from task allocator if available, or default world goal)
        goals_to_draw = [self.world.goal]
        if self.task_allocator:
            goals_to_draw = self.task_allocator.goals
        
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
                elif (y, x) in goals_to_draw:
                    color = GOAL_COLOR
                elif self.world.grid[y, x] == 1:
                    color = OBST_COLOR
                else:
                    color = FREE_COLOR
                pygame.draw.rect(self.screen, color, rect)

    def _draw_robots(self, poses):
        for i, pose in enumerate(poses):
            x, y, theta = pose
            px = WINDOW_MARGIN + x * CELL_SIZE
            py = WINDOW_MARGIN + y * CELL_SIZE
            radius = CELL_SIZE // 3
            color = ROBOT_COLORS[i % len(ROBOT_COLORS)]
            pygame.draw.circle(self.screen, color, (int(px), int(py)), radius)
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
                    # Create a surface for transparency
                    s = pygame.Surface((CELL_SIZE, CELL_SIZE))
                    s.set_alpha(int(128 * prob))
                    s.fill((int(255 * prob) if prob > 0.5 else 0, 0 if prob > 0.5 else int(255 * (1 - prob)), 0))
                    self.screen.blit(s, rect)

    def _draw(self, poses):
        self.screen.fill(BG_COLOR)
        self._draw_grid()
        if self.slam:
            self._draw_slam_overlay()
        self._draw_actors()
        self._draw_robots(poses)
