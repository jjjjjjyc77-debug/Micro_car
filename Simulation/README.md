# FinalWork7.0 Hardware Algorithm Simulator

This simulator is a desktop visual test harness for the embedded navigation
logic in `Core/`: occupancy-grid SLAM, lightweight scan-to-map matching, A*,
and DWA.

Run from the `FinalWork7.0` project root:

```powershell
python .\Simulation\hardware_nav_sim.py
```

By default, the simulator uses the fixed 5x5 course from the project sketch:
each cell is 70 cm, the full maze is 3.5 m x 3.5 m, the start is the checked
bottom-row cell, and the goal is the crossed middle-left cell.

Useful options:

```powershell
python .\Simulation\hardware_nav_sim.py --seed 12345
python .\Simulation\hardware_nav_sim.py --random-maze
python .\Simulation\hardware_nav_sim.py --no-match
python .\Simulation\hardware_nav_sim.py --warmup 0
```

The optional random maze is tree-shaped, so it has dead ends and one main
solution path without loop closure.  The view overlays the true maze, SLAM map,
A* path, DWA local goal, true robot trajectory, and SLAM-estimated trajectory.
The default `--warmup 8` keeps the robot still for a few scans before motion so
the OGM can accumulate enough occupied cells; use `--warmup 0` to stress the
current start-up behavior.
