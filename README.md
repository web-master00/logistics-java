# MAPF Warehouse Simulator

A concurrent spatial reservation system that uses Java 21 virtual threads to solve multi-agent pathfinding (MAPF) in a warehouse without localized deadlocks.

Each automated guided vehicle (AGV) runs on its own virtual thread. Paths are planned in `(x, y, t)` space with time-space A*, and an atomic reservation table claims a cell for a future tick before a robot moves. Predicted collisions wait or replan instead of overlapping.

## What it covers

- **Dynamic warehouse topology.** Grid size, fleet size, and shelf or obstacle coordinates come from the CLI or Swing controls. No layout is baked into the binary.
- **One virtual thread per robot.** Every AGV plans, reserves, moves, delivers, and replans on `Executors.newVirtualThreadPerTaskExecutor()`.
- **Time-space A\*.** Robots reason about when a cell is free, not only whether it is walkable.
- **Atomic reservation table.** A `ConcurrentHashMap` maps `(x, y, timestamp)` to a robot id. A hop claims the target cell with `putIfAbsent`.

Useful as a prototype for swarm robotics, automated fulfillment centers, and fleet routing where many agents share narrow corridors.

## Requirements

- JDK 21 or newer

## Run

```bash
javac --release 21 MapfWarehouseSimulator.java
java MapfWarehouseSimulator --width 50 --height 50 --robots 24 --tick-ms 120
java MapfWarehouseSimulator --width 40 --height 30 --robots 12 \
     --obstacles "5,5;5,6;5,7;10,10;10,11"
```

Defaults are a 40×30 grid, 16 robots, a 120 ms tick, and seed `42`. Width and height must be between 8 and 120. The robot count must fit the grid, and the tick must be at least 40 ms.

With no CLI arguments, the program opens a Swing window for grid size, fleet size, obstacles, and playback.
