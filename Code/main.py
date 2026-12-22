import numpy as np
import matplotlib.pyplot as plt
from sensor import Sensor
from planner import a_star
from vehicle import Vehicle

# ---------------- MAP ----------------
grid = np.zeros((20,20))
grid[5:15,10] = 1
grid[12,3:12] = 1

start = (2,2)
goal  = (18,12)
fog_region = ((8,0),(18,12))

sensor = Sensor(grid, fog_level=0.4, fog_region=fog_region)
vehicle = Vehicle(start)

plt.ion()  # INTERACTIVE MODE
fig, ax = plt.subplots(figsize=(7,7))

for step in range(200):
    belief, uncertainty = sensor.sense((vehicle.x, vehicle.y))
    path = a_star((vehicle.x, vehicle.y), goal, uncertainty, grid)

    if len(path) < 2:
        print("No safe path found")
        break

    vehicle.move(path[1])

    # --------- DRAW ---------
    ax.clear()
    ax.imshow(grid, cmap="gray_r", origin="lower")

    # Fog overlay
    fog = np.zeros_like(grid)
    (x1,y1),(x2,y2) = fog_region
    fog[x1:x2+1, y1:y2+1] = 1
    ax.imshow(fog, cmap="Blues", alpha=0.3, origin="lower")

    # Path so far
    p = np.array(vehicle.path)
    ax.plot(p[:,1], p[:,0], 'r-', lw=2)

    ax.scatter(start[1], start[0], c='green', s=80)
    ax.scatter(goal[1], goal[0], c='red', s=80)
    ax.scatter(vehicle.y, vehicle.x, c='yellow', s=100)

    ax.set_title(f"Step {step}")
    plt.pause(0.15)

    if (vehicle.x, vehicle.y) == goal:
        print("Goal reached")
        break

plt.ioff()
plt.show()
