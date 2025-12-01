import heapq
import math


def heuristic(a, b):
    (y1, x1) = a
    (y2, x2) = b
    return math.hypot(x2 - x1, y2 - y1)


def a_star_search(world, start, goal):
    """
    Grid-based A* using 8-connected neighbors.
    Returns a list of cells from start to goal (inclusive), or [] if no path.
    """
    frontier = []
    heapq.heappush(frontier, (0, start))
    came_from = {start: None}
    cost_so_far = {start: 0.0}

    while frontier:
        _, current = heapq.heappop(frontier)

        if current == goal:
            break

        for nxt in world.neighbors_8(current):
            new_cost = cost_so_far[current] + heuristic(current, nxt)
            if nxt not in cost_so_far or new_cost < cost_so_far[nxt]:
                cost_so_far[nxt] = new_cost
                priority = new_cost + heuristic(nxt, goal)
                heapq.heappush(frontier, (priority, nxt))
                came_from[nxt] = current

    if goal not in came_from:
        return []

    # Reconstruct path
    path = []
    cur = goal
    while cur is not None:
        path.append(cur)
        cur = came_from[cur]
    path.reverse()
    return path
