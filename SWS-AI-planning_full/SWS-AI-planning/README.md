# Smart Warehouse Robot Simulation (RL + Swarm)

Educational reference implementation of a smart warehouse robot system using Python and Pygame.

Features:
- 2D grid-based warehouse world (30x30 by default)
- Single robot navigation with classical A* global planner
- Optionally: simple PRM and RRT stubs for experimentation
- Local obstacle avoidance (very simplified DWA-style)
- Tabular Q-learning RL agent for goal-directed navigation
- Multi-robot swarm mode with simple message-passing coordination
- YAML-based configuration for robot, RL, and swarm settings

Run modes:
- Classical planning: `python run.py --mode classical`
- Reinforcement Learning: `python run.py --mode rl`
- Swarm (multi-robot): `python run.py --mode swarm`

This code is intentionally compact and didactic rather than production-grade.
