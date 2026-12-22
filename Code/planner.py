import heapq
import math

MOVES = [(-1,0),(1,0),(0,-1),(0,1),
         (-1,-1),(-1,1),(1,-1),(1,1)]

def heuristic(a, b):
    return math.hypot(a[0]-b[0], a[1]-b[1])

def cell_cost(cell, uncertainty, true_map):
    x, y = cell

    if true_map[x, y] == 1:
        return float("inf")

    u = uncertainty[x, y]

    # DO NOT fully block fog
    return 1.0 + 10.0 * u

def a_star(start, goal, uncertainty, true_map):
    h, w = uncertainty.shape

    open_set = [(0, start)]
    came_from = {}
    g = {start: 0}

    while open_set:
        _, current = heapq.heappop(open_set)

        if current == goal:
            return reconstruct(came_from, current)

        for dx, dy in MOVES:
            nx, ny = current[0]+dx, current[1]+dy
            if not (0 <= nx < h and 0 <= ny < w):
                continue

            cost = cell_cost((nx, ny), uncertainty, true_map)
            if cost == float("inf"):
                continue

            new_g = g[current] + cost
            if (nx, ny) not in g or new_g < g[(nx, ny)]:
                g[(nx, ny)] = new_g
                f = new_g + heuristic((nx, ny), goal)
                heapq.heappush(open_set, (f, (nx, ny)))
                came_from[(nx, ny)] = current

    return []

def reconstruct(came_from, cur):
    path = [cur]
    while cur in came_from:
        cur = came_from[cur]
        path.append(cur)
    return path[::-1]
