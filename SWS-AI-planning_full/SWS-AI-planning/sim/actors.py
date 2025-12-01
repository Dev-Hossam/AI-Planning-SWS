import random


class DynamicActor:
    """
    Simple dynamic obstacle that randomly walks on free cells.
    """

    def __init__(self, world, position):
        self.world = world
        self.position = position

    def step(self):
        y, x = self.position
        candidates = self.world.neighbors_8((y, x)) + [(y, x)]
        self.position = random.choice(candidates)


def spawn_random_actors(world, count=3):
    actors = []
    attempts = 0
    while len(actors) < count and attempts < 1000:
        attempts += 1
        y = random.randint(1, world.height - 2)
        x = random.randint(1, world.width - 2)
        cell = (y, x)
        if world.is_free(cell) and cell not in (world.start, world.goal):
            actors.append(DynamicActor(world, cell))
    return actors
