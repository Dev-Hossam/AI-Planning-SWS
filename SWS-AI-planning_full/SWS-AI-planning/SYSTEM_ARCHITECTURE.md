# Smart Warehouse System - Architecture Documentation

## Overview

The Smart Warehouse Robot Simulation (SWS) is a Python-based simulation system for testing and developing robotic navigation algorithms. It supports classical path planning, reinforcement learning, and multi-robot swarm coordination in a 2D grid-based warehouse environment.

## System Architecture

### Directory Structure

```
SWS-AI-planning/
├── sim/                    # Simulation engine and world
│   ├── engine.py          # Single robot simulation engine
│   ├── multi_robot_engine.py  # Multi-robot swarm engine
│   ├── world.py           # Grid-based world representation
│   └── actors.py          # Dynamic obstacles (humans, forklifts)
├── robot/                 # Robot models
│   ├── kinematics.py      # Differential drive kinematic model
│   └── sensors.py         # LiDAR sensor implementation
├── nav/                    # Navigation algorithms
│   ├── a_star.py          # A* global path planner
│   ├── prm.py             # Probabilistic Roadmap planner
│   ├── rrt.py             # Rapidly-exploring Random Tree planner
│   ├── local_dwa.py       # Dynamic Window Approach local controller
│   ├── rl_agent.py        # Base RL agent abstract class
│   ├── q_learning.py      # Q-Learning implementation
│   ├── rl_planner.py      # RL planner wrapper
│   ├── task_fsm.py        # Task state machine
│   ├── communication.py    # Swarm message passing
│   ├── swarm_coordinator.py  # Swarm coordination and task allocation
│   └── slam.py            # Occupancy Grid SLAM
├── tools/                  # Utility modules
│   ├── logger.py          # CSV logging utilities
│   └── metrics.py         # Performance metrics
├── config/                 # Configuration files
│   ├── baseline.yaml      # Robot and world parameters
│   ├── rl_config.yaml      # RL hyperparameters
│   ├── swarm_config.yaml  # Swarm configuration
│   └── actors.yaml        # Scenario definitions
├── run.py                  # Main entry point
└── requirements.txt       # Python dependencies
```

## Core Components

### 1. Simulation Engine (`sim/`)

#### `engine.py` - SingleRobotEngine
- **Purpose**: Main simulation loop for single robot scenarios
- **Modes**: Classical planning, Reinforcement Learning
- **Key Features**:
  - Pygame-based visualization
  - Configurable via `baseline.yaml`
  - Optional SLAM visualization overlay
  - RL model save/load support

**Key Methods**:
- `__init__(mode, render, ...)`: Initialize engine with specified mode
- `run()`: Main simulation loop
- `_step_classical(dt)`: Execute classical planning step
- `_draw()`: Render visualization

#### `multi_robot_engine.py` - MultiRobotEngine
- **Purpose**: Multi-robot swarm simulation
- **Key Features**:
  - Supports S6 scenario with multiple goals
  - Task allocation via `TaskAllocator`
  - Configurable number of robots via `swarm_config.yaml`
  - Optional SLAM visualization

**Key Methods**:
- `__init__(render, num_robots, scenario, ...)`: Initialize swarm
- `run()`: Main simulation loop
- `_draw(poses)`: Render all robots and goals

#### `world.py` - World
- **Purpose**: 2D grid-based world representation
- **Structure**: 
  - Grid: 0 = free, 1 = obstacle
  - Configurable dimensions and obstacle density
- **Key Methods**:
  - `is_free(cell)`: Check if cell is traversable
  - `neighbors_8(cell)`: Get 8-connected neighbors
  - `in_bounds(cell)`: Boundary checking

#### `actors.py` - Dynamic Actors
- **Purpose**: Dynamic obstacles (humans, forklifts)
- **Implementation**: Random walk on free cells
- **Function**: `spawn_random_actors(world, count)`: Spawn dynamic actors

### 2. Robot Models (`robot/`)

#### `kinematics.py` - DifferentialDriveKinematics
- **Purpose**: Unicycle/differential drive kinematic model
- **State**: `(x, y, theta)` in continuous coordinates
- **Control**: `(v, omega)` linear and angular velocity
- **Key Methods**:
  - `step(v, omega, dt)`: Update robot pose
  - `pose()`: Get current pose

#### `sensors.py` - SimpleLidar
- **Purpose**: Ray-casting LiDAR sensor
- **Parameters**: max_range, num_beams, field of view
- **Key Methods**:
  - `sense(x, y, theta)`: Return distance array for each beam

### 3. Navigation Algorithms (`nav/`)

#### Classical Planners

**`a_star.py`** - A* Search
- Grid-based A* with 8-connected neighbors
- Returns path as list of cells

**`prm.py`** - Probabilistic Roadmap
- Samples free space, builds graph, uses A* on graph

**`rrt.py`** - Rapidly-exploring Random Tree
- Tree-based exploration for path finding

**`local_dwa.py`** - Dynamic Window Approach
- Local obstacle avoidance controller
- Configurable via `baseline.yaml` (max_v, max_omega)

#### Reinforcement Learning

**`rl_agent.py`** - RLAgent (Abstract Base Class)
- Defines interface for RL agents
- Methods: `select_action()`, `observe()`, `save()`, `load()`

**`q_learning.py`** - QLearningAgent
- Tabular Q-Learning with epsilon-greedy exploration
- State space: Discrete grid cells
- Action space: 5 discrete actions (FORWARD, TURN_LEFT, TURN_RIGHT, STOP, BACKWARD)
- Model persistence: Save/load `.npz` files

**`rl_planner.py`** - RLPlanner
- Bridges simulation and RL agent
- State encoding: Grid position → discrete index
- Reward function:
  - Step penalty: -0.01
  - Distance-based shaping: +0.1 * (1/(1+dist))
  - Collision penalty: -5.0
  - Stuck penalty: -0.5 (if not moving)
  - Goal reward: +10.0
- Collision recovery: Large penalty, let RL learn avoidance

#### Swarm Coordination

**`communication.py`** - SwarmCommunicator
- Message-passing protocol for robot coordination
- Message types:
  - `POSITION_UPDATE`: Robot pose broadcasts
  - `TASK_CLAIM`: Goal assignment claims
  - `COLLISION_WARNING`: Collision alerts
- Publish/subscribe pattern

**`swarm_coordinator.py`** - SwarmRobot & TaskAllocator

**TaskAllocator**:
- Coordinates goal assignment among robots
- Greedy nearest-goal assignment
- Tracks claimed goals via `TASK_CLAIM` messages

**SwarmRobot**:
- Individual robot in swarm
- Subscribes to position updates and task claims
- Navigates to assigned goal (or default world goal)
- Simple repulsion from nearby robots

#### SLAM

**`slam.py`** - OccupancyGridSLAM
- 2D occupancy grid mapping with known pose
- Log-odds model for cell probabilities
- Updates via LiDAR ray-casting
- Returns probability grid or binary map

### 4. Configuration System (`config/`)

#### `baseline.yaml`
```yaml
world:
  width: 30
  height: 30
  obstacle_prob: 0.1
robot:
  max_v: 1.0
  max_omega: 1.5
```

#### `rl_config.yaml`
```yaml
alpha: 0.1          # Learning rate
gamma: 0.99         # Discount factor
epsilon: 1.0         # Initial exploration
epsilon_min: 0.05    # Minimum exploration
epsilon_decay: 0.995 # Exploration decay
```

#### `swarm_config.yaml`
```yaml
num_robots: 3
```

#### `actors.yaml`
- Scenario definitions (S1, S6)
- S6: Multi-robot scenario with multiple goals
  - `goals`: List of (y, x) goal cells
  - `actors.count`: Number of dynamic actors
  - `num_robots`: Number of robots

## Data Flow

### Classical Planning Mode
```
World → A* Planner → Path → LocalDWA → Robot Control → Kinematics → Pose Update
```

### RL Mode
```
World → RLPlanner → QLearningAgent → Action → Robot Control → Reward → Agent Update
```

### Swarm Mode
```
World → MultiRobotEngine → TaskAllocator → SwarmRobot(s) → SwarmCommunicator → Coordination
```

## Usage Examples

### Classical Planning
```bash
python run.py --mode classical
```

### Reinforcement Learning
```bash
# Training
python run.py --mode rl --rl-model models/q_learning.npz --rl-save

# Evaluation (load trained model)
python run.py --mode rl --rl-model models/q_learning.npz --no-gui
```

### Swarm Mode
```bash
python run.py --mode swarm
```

### With SLAM Visualization
```bash
python run.py --mode classical --slam
python run.py --mode rl --slam
python run.py --mode swarm --slam
```

## Class Relationships

```
SingleRobotEngine
├── World
├── DynamicActor[] (from actors)
├── DifferentialDriveKinematics
├── SimpleLidar
├── LocalDWA (classical mode)
├── RLPlanner (RL mode)
│   └── QLearningAgent
└── OccupancyGridSLAM (optional)

MultiRobotEngine
├── World
├── DynamicActor[] (from actors)
├── SwarmCommunicator
├── TaskAllocator
├── SwarmRobot[]
│   ├── DifferentialDriveKinematics
│   ├── SimpleLidar
│   └── LocalDWA
└── OccupancyGridSLAM (optional)
```

## State Spaces

### RL State Space
- **Type**: Discrete
- **Size**: `width * height` (grid cells)
- **Encoding**: `y * width + x`

### Action Space
- **Type**: Discrete
- **Size**: 5 actions
- **Actions**: FORWARD, TURN_LEFT, TURN_RIGHT, STOP, BACKWARD

## Reward Function Details

1. **Step Penalty**: -0.01 per step (encourages efficiency)
2. **Distance Shaping**: +0.1 * (1/(1+dist)) (encourages progress)
3. **Collision Penalty**: -5.0 (strong discouragement)
4. **Stuck Penalty**: -0.5 (if movement < 0.1 units in 10 steps)
5. **Goal Reward**: +10.0 (completion reward)

## Task Allocation Algorithm

1. Each robot attempts to claim nearest unclaimed goal
2. Robot publishes `TASK_CLAIM` message
3. Other robots update their available goals list
4. Robot navigates to assigned goal
5. If all goals claimed, robots use default world goal

## SLAM Integration

- **Mode**: Optional visualization overlay
- **Update**: Each simulation step using robot pose and LiDAR
- **Visualization**: Semi-transparent color overlay
  - Red: High occupancy probability
  - Green: Low occupancy probability (free space)
- **Usage**: Debugging and visualization of mapping process

## Configuration Loading

All configuration files are loaded with fallback defaults:
- Missing files: Warning printed, defaults used
- Missing keys: Default values used
- Type validation: Automatic conversion where possible

## Performance Considerations

- **Discrete Environment**: Simple and efficient
- **Grid-based**: Fast collision checking
- **Tabular Q-Learning**: Memory efficient for small grids
- **No CSV Logging**: Removed for simplicity (as per requirements)

## Extension Points

1. **New RL Algorithms**: Implement `RLAgent` interface
2. **New Planners**: Add to `nav/` directory
3. **New Sensors**: Extend `robot/sensors.py`
4. **New Scenarios**: Add to `config/actors.yaml`
5. **New Robot Models**: Extend `robot/kinematics.py`

## Dependencies

- `pygame`: Visualization
- `numpy`: Numerical operations
- `pyyaml`: Configuration loading

## Future Enhancements

- Continuous state/action spaces for RL
- More sophisticated task allocation (auction-based, etc.)
- Multi-goal path planning
- Real-time performance metrics
- Network-based communication for distributed swarm

