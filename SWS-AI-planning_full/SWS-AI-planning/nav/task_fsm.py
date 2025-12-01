class TaskFSM:
    """
    Minimal task finite state machine:

        IDLE -> NAVIGATING -> AT_GOAL
    """

    IDLE = "IDLE"
    NAVIGATING = "NAVIGATING"
    AT_GOAL = "AT_GOAL"

    def __init__(self):
        self.state = self.IDLE

    def start_navigation(self):
        self.state = self.NAVIGATING

    def reach_goal(self):
        self.state = self.AT_GOAL

    def reset(self):
        self.state = self.IDLE
