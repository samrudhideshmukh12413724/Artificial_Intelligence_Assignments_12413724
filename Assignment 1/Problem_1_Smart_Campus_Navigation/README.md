# Problem 1: Smart Campus Navigation System (C++)

## 1. Campus Map Representation & Heuristics
- **Start**: `Hostel` (`0`)
- **Goal**: `Library` (`5`)
- **Disconnected Test Node**: `Research Annex` (`6`) — can be selected in the menu to demonstrate **Goal Missed / Unreachable**.

| Node ID | Location | Heuristic `h(n)` (m) | Connected Paths |
|---|---|---|---|
| 0 | Hostel | 330 | Sports Complex (300m), Cafeteria (120m) |
| 1 | Cafeteria | 230 | Hostel (120m), Academic Block (150m), Auditorium (180m) |
| 2 | Sports Complex | 350 | Hostel (300m), Auditorium (250m), Library (400m) |
| 3 | Academic Block | 90 | Cafeteria (150m), Library (100m) |
| 4 | Auditorium | 200 | Sports Complex (250m), Cafeteria (180m), Library (220m) |
| 5 | Library | 0 | Sports Complex (400m), Academic Block (100m), Auditorium (220m) |
| 6 | Research Annex | 999 | Isolated (tests unreachable goal) |

## 2. Which Algorithm Is Better for Problem 1?
- **Best Overall (Weighted Distances): A* Search**
  - Uses `f(n) = g(n) + h(n)` so it guarantees the **true shortest route** (`Hostel -> Cafeteria -> Academic Block -> Library` = **370m**) while expanding fewer nodes than uninformed search.
- **If All Paths Have Equal Cost (Unweighted Hops): BFS**
  - Guarantees fewest hops (`Hostel -> Sports Complex -> Library` = 2 hops), though on real campus distances this is **700m** (suboptimal by 330m!).
- **DFS** explores deep detours (suboptimal) and can miss the goal when depth-limited.
- **Greedy Best-First** is fast, but ignores `g(n)` so it is not guaranteed optimal in general maps.

## 3. How to Compile & Run
```bash
g++ -std=c++17 -O2 main.cpp -o campus_nav
./campus_nav
```
