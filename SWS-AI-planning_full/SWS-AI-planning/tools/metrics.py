import math


def path_length(path):
    if not path or len(path) < 2:
        return 0.0
    length = 0.0
    for (y1, x1), (y2, x2) in zip(path[:-1], path[1:]):
        length += math.hypot(x2 - x1, y2 - y1)
    return length
