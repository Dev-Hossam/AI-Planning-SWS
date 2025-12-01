import argparse
import pygame

from sim.engine import SingleRobotEngine
from sim.multi_robot_engine import MultiRobotEngine


def parse_args():
    parser = argparse.ArgumentParser(description="Smart Warehouse Robot Simulation")
    parser.add_argument(
        "--mode",
        choices=["classical", "rl", "swarm"],
        default="classical",
        help="Navigation mode (default: classical)",
    )
    parser.add_argument(
        "--no-gui",
        action="store_true",
        help="Run without rendering (for faster RL training)",
    )
    parser.add_argument(
        "--rl-model",
        type=str,
        default=None,
        help="Path to load/save RL model (.npz file). If file exists, loads it; otherwise saves to this path.",
    )
    parser.add_argument(
        "--rl-save",
        action="store_true",
        help="Auto-save RL model after each episode completion",
    )
    parser.add_argument(
        "--slam",
        action="store_true",
        help="Enable SLAM visualization overlay",
    )
    return parser.parse_args()


def main():
    args = parse_args()
    pygame.init()

    if args.mode in ("classical", "rl"):
        engine = SingleRobotEngine(
            mode=args.mode,
            render=not args.no_gui,
            rl_model_path=args.rl_model,
            rl_auto_save=args.rl_save,
            enable_slam=args.slam,
        )
    elif args.mode == "swarm":
        engine = MultiRobotEngine(render=not args.no_gui, enable_slam=args.slam)
    else:
        raise ValueError(f"Unknown mode: {args.mode}")

    engine.run()
    pygame.quit()


if __name__ == "__main__":
    main()
