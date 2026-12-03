# Problem 3: Robot Vacuum Cleaner Navigation (C++)

## 1. Smart Home State-Space Graph & Heuristics
- **Start**: `Charging Station` (`0`)
- **Goal**: `Target Room` (`8`)
- **Default Battery Budget**: `4 moves` (matches optimal path length so suboptimal detours like DFS miss the energy goal)
- **Disconnected Test Room**: `Locked Attic` (`9`) (tests **Goal Unreachable**)

| Room ID | Room | `h(n)` (Est. Rooms Left) | Connected Rooms (Doors) |
|---|---|---|---|
| 0 | Charging Station | 4 | Guest Room, Hallway |
| 1 | Guest Room | 4 | Charging Station, Study Room |
| 2 | Study Room | 3 | Guest Room, Dining Room |
| 3 | Hallway | 3 | Charging Station, Kitchen, Living Room |
| 4 | Kitchen | 3 | Hallway, Dining Room |
| 5 | Living Room | 2 | Hallway, Dining Room, Master Bedroom |
| 6 | Dining Room | 2 | Study Room, Kitchen, Living Room, Master Bedroom |
| 7 | Master Bedroom | 1 | Living Room, Dining Room, Target Room |
| 8 | Target Room | 0 | Master Bedroom |
| 9 | Locked Attic | 999 | Isolated (tests unreachable goal) |

## 2. Which Algorithm Is Better for Problem 3?
- **Winner: A* Search**
  - Guarantees the **shortest path** (4 moves: `Charging Station -> Hallway -> Living Room -> Master Bedroom -> Target Room`) to save battery and minimize movement.
  - Explores **fewer rooms** and uses **less memory** than BFS by guiding the search with `h(n)`.
  - **DFS** uses low memory, but can take longer winding paths (`Charging Station -> Guest Room -> Study Room -> Dining Room -> Master Bedroom -> Target Room` = 5 moves) and exceed the battery limit!
  - **Greedy Best-First** is fast here, but does not guarantee optimal path length on arbitrary house layouts.

## 3. How to Compile & Run
```bash
g++ -std=c++17 -O2 main.cpp -o robot_vacuum
./robot_vacuum
```
