# Path Planning

A small Python simulation where a vehicle finds its way to a goal on a grid while one obstacle moves around and some areas are uncertain.

Normal A* treats every cell as either free or blocked. Here, areas the sensor is less sure about (far away cells and a foggy region) cost more to drive through but are still allowed. So the planner can pick between a short risky path and a longer safe one. The path is replanned at every step because the obstacle keeps moving.

![Demo](Images/Demonstration.jpg)

On a 20x20 grid the vehicle reached the goal in 51 steps without hitting anything and stayed in the safe corridor for most of the way.

## Files

- `Code/main.py` runs the simulation
- `Code/planner.py` is the A* planner
- `Code/sensor.py` and `Code/belief.py` model how sure the sensor is about each cell
- `Code/vehicle.py` moves the vehicle

To run it you need Python with numpy and matplotlib, then run `python main.py` from the Code folder.

Personal project (Nov to Dec 2025)
