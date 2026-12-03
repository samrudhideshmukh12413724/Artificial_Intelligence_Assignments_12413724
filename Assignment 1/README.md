# AI Assignment 1: Uninformed and Informed Search Algorithms (C++)

## Folder Structure
- [Problem_1_Smart_Campus_Navigation](file:///c:/AI%20Assignment/Assignment%201/Problem_1_Smart_Campus_Navigation/main.cpp) — Campus route finding (`BFS`, `DFS`, `Greedy Best-First`, `A* Search`)
- [Problem_2_Medical_Emergency_Route](file:///c:/AI%20Assignment/Assignment%201/Problem_2_Medical_Emergency_Route/main.cpp) — Weighted ambulance routing (`BFS`, `UCS`, `Greedy Best-First`, `A* Search`)
- [Problem_3_Robot_Vacuum_Navigation](file:///c:/AI%20Assignment/Assignment%201/Problem_3_Robot_Vacuum_Navigation/main.cpp) — Smart home robot vacuum navigation (`BFS`, `DFS`, `Greedy Best-First`, `A* Search`)

## Overall Algorithm Comparison Template

| Criteria | BFS | DFS | UCS | Greedy Search | A* Search |
|---|---|---|---|---|---|
| **Type** | Uninformed | Uninformed | Uninformed | Informed | Informed |
| **Complete** | Yes | No* | Yes | No | Yes |
| **Optimal** | Yes* | No | Yes | No | Yes |
| **Memory Usage** | High | Low | High | Medium | High |
| **Search Speed** | Medium | Fast | Slow | Fast | Fast |
| **Uses Heuristic** | No | No | No | Yes | Yes |

\* *Notes: BFS is optimal only when all step costs are uniform (unweighted). DFS is not complete in infinite/cyclic spaces without cycle detection or depth bounds.*

## Best Algorithm Summary per Problem
1. **Problem 1 (Smart Campus Navigation)**: **A* Search** is best for finding the shortest campus walking distance (`370m`), while **BFS** is optimal only if all walkways are treated as equal-length hops.
2. **Problem 2 (Medical Emergency Route Planning)**: **A* Search** is best because it guarantees the fastest travel time (`18 min`, matching UCS) while expanding fewer nodes than UCS and avoiding the `40-min` trap that fools BFS and Greedy Search.
3. **Problem 3 (Robot Vacuum Cleaner Navigation)**: **A* Search** is best because it guarantees minimum energy/movement (`4 moves`) while exploring fewer rooms and using less memory than blind BFS.
