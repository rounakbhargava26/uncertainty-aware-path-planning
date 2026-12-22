import numpy as np
import matplotlib.pyplot as plt
import heapq
import time

# =====================
# ENVIRONMENT SETTINGS
# =====================
GRID_SIZE = 50
ROAD_COST = 0.5
OFFROAD_COST = 2.0
FOG_PENALTY = 5.0

# =====================
# CREATE MAPS
# =====================
grid = np.zeros((GRID_SIZE, GRID_SIZE))          # 0 = free, 1 = obstacle
road = np.zeros_like(grid)                       # 1 = road
fog = np.zeros_like(grid)                        # 1 = fog region

# Roads (horizontal corridor)
road[20:30, :] = 1

# Static obstacles
grid[25, 10:20] = 1
grid[22:28, 35] = 1
grid[22:28, 3] = 1

# Fog region
fog[10:25, 25:40] = 1

# =====================
# A* WITH UNCERTAINTY
# =====================
def heuristic(a, b):
    return abs(a[0] - b[0]) + abs(a[1] - b[1])

def a_star(start, goal):
    open_set = []
    heapq.heappush(open_set, (0, start))
    came_from = {}
    cost_so_far = {start: 0}

    while open_set:
        _, current = heapq.heappop(open_set)

        if current == goal:
            break

        for dx, dy in [(-1,0),(1,0),(0,-1),(0,1)]:
            nx, ny = current[0] + dx, current[1] + dy
            if 0 <= nx < GRID_SIZE and 0 <= ny < GRID_SIZE:
                if grid[nx, ny] == 1:
                    continue

                step_cost = 1
                step_cost += OFFROAD_COST if road[nx, ny] == 0 else ROAD_COST
                step_cost += FOG_PENALTY if fog[nx, ny] == 1 else 0

                new_cost = cost_so_far[current] + step_cost

                if (nx, ny) not in cost_so_far or new_cost < cost_so_far[(nx, ny)]:
                    cost_so_far[(nx, ny)] = new_cost
                    priority = new_cost + heuristic((nx, ny), goal)
                    heapq.heappush(open_set, (priority, (nx, ny)))
                    came_from[(nx, ny)] = current

    # Reconstruct path
    path = []
    node = goal
    while node != start:
        path.append(node)
        node = came_from.get(node)
        if node is None:
            return []
    path.append(start)
    path.reverse()
    return path

# =====================
# SIMULATION
# =====================
start = (25, 2)
goal = (25, 47)
vehicle_pos = start

plt.ion()
fig, ax = plt.subplots()

for step in range(200):
    ax.clear()

    # Dynamic obstacle (moving vehicle)
    grid[15 + step % 10, 30] = 1

    # Replan path
    path = a_star(vehicle_pos, goal)

    if len(path) > 1:
        vehicle_pos = path[1]

    # Plot environment
    ax.imshow(grid, cmap="gray")
    ax.imshow(road, cmap="Blues", alpha=0.3)
    ax.imshow(fog, cmap="Reds", alpha=0.3)

    if path:
        px, py = zip(*path)
        ax.plot(py, px, 'y')

    ax.plot(vehicle_pos[1], vehicle_pos[0], 'go', markersize=8)
    ax.plot(goal[1], goal[0], 'rx', markersize=10)

    ax.set_title("Uncertainty-Aware Dynamic Path Planning")
    ax.set_xticks([])
    ax.set_yticks([])

    plt.pause(0.1)

    if vehicle_pos == goal:
        print("Goal reached")
        break

plt.ioff()
plt.show()
