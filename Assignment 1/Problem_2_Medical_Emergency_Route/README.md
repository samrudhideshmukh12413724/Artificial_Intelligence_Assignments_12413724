# Problem 2: Medical Emergency Route Planning (C++)

## 1. Weighted City Road Network & Heuristics
- **Start**: `Ambulance Station` (`0`)
- **Goal**: `City Hospital` (`7`)
- **Emergency Deadline**: `25 minutes` (demonstrates when suboptimal algorithms **miss the emergency goal**)
- **Isolated Test Node**: `Isolated Island` (`8`) (demonstrates **Goal Unreachable**)

| Node ID | Intersection | `h(n)` (min) | Roads (Travel Cost in min) |
|---|---|---|---|
| 0 | Ambulance Station | 16 | Highway Exit (15), Central Square (4), Old Town (6) |
| 1 | Highway Exit | 10 | Ambulance Station (15), City Hospital (25) |
| 2 | Central Square | 12 | Ambulance Station (4), Market Road (5), River Bridge (12) |
| 3 | Old Town | 14 | Ambulance Station (6), Market Road (7), River Bridge (8) |
| 4 | Market Road | 8 | Central Square (5), Old Town (7), Metro Junction (4) |
| 5 | River Bridge | 9 | Central Square (12), Old Town (8), City Hospital (10) |
| 6 | Metro Junction | 4 | Market Road (4), City Hospital (5) |
| 7 | City Hospital | 0 | Highway Exit (25), River Bridge (10), Metro Junction (5) |
| 8 | Isolated Island | 999 | Isolated (tests unreachable goal) |

## 2. Which Algorithm Is Better for Problem 2?
- **Winner: A* Search**
  - **BFS** ignores edge weights and takes the 2-hop `Highway Exit` route (**40 min** — misses the 25-min deadline!).
  - **Greedy Best-First** gets fooled by `Highway Exit`'s low straight-line heuristic (`h=10`) and also takes **40 min**!
  - **UCS** finds the optimal **18-min** route (`Ambulance Station -> Central Square -> Market Road -> Metro Junction -> City Hospital`), but expands more nodes blindly.
  - **A*** finds the exact same optimal **18-min** route while expanding **fewer nodes** than UCS.

## 3. How to Compile & Run
```bash
g++ -std=c++17 -O2 main.cpp -o emergency_route
./emergency_route
```
