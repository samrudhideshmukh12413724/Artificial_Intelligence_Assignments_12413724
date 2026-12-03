#include <algorithm>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <limits>
#include <queue>
#include <stack>
#include <string>
#include <tuple>
#include <vector>

using namespace std;

struct Door {
    int to;
    bool locked = false;
};

struct VacuumResult {
    string algorithm;
    string type;
    bool goalReached = false;
    bool isOptimalLength = false;
    bool withinBattery = false;
    vector<int> path;
    int pathLength = 0; // number of room transitions (doors crossed)
    int nodesExplored = 0;
    size_t peakMemoryNodes = 0; // max frontier + visited
    double timeMicroseconds = 0.0;
    string timeComplexity;
    string note;
};

class SmartHomeGraph {
private:
    vector<string> rooms;
    vector<vector<Door>> adj;
    vector<int> estRoomsRemaining; // Heuristic h(n): estimated doors remaining to Target Room

    vector<int> reconstructPath(int start, int goal, const vector<int>& parent) const {
        vector<int> path;
        int curr = goal;
        while (curr != -1) {
            path.push_back(curr);
            if (curr == start) break;
            curr = parent[curr];
        }
        reverse(path.begin(), path.end());
        if (path.empty() || path.front() != start) return {};
        return path;
    }

public:
    SmartHomeGraph() {
        rooms = {
            "Charging Station", // 0 (Start)
            "Guest Room",       // 1
            "Study Room",       // 2
            "Hallway",          // 3
            "Kitchen",          // 4
            "Living Room",      // 5
            "Dining Room",      // 6
            "Master Bedroom",   // 7
            "Target Room",      // 8 (Goal - Sunroom / Target Suite)
            "Locked Attic"      // 9 (Disconnected room for testing Goal Missed)
        };
        int n = static_cast<int>(rooms.size());
        adj.resize(n);

        // Heuristic: estimated number of rooms remaining to Target Room (node 8)
        estRoomsRemaining = {
            4,   // Charging Station (optimal = 4)
            4,   // Guest Room (via Study -> Dining -> Master -> Target = 4)
            3,   // Study Room
            3,   // Hallway
            3,   // Kitchen
            2,   // Living Room
            2,   // Dining Room
            1,   // Master Bedroom
            0,   // Target Room (Goal)
            999  // Locked Attic (Unreachable)
        };

        // Doors connecting rooms (order chosen so DFS explores Guest Room detour first!)
        addDoor(0, 1); // Charging Station <-> Guest Room
        addDoor(0, 3); // Charging Station <-> Hallway
        addDoor(1, 2); // Guest Room <-> Study Room
        addDoor(2, 6); // Study Room <-> Dining Room
        addDoor(3, 4); // Hallway <-> Kitchen
        addDoor(3, 5); // Hallway <-> Living Room
        addDoor(4, 6); // Kitchen <-> Dining Room
        addDoor(5, 6); // Living Room <-> Dining Room
        addDoor(5, 7); // Living Room <-> Master Bedroom
        addDoor(6, 7); // Dining Room <-> Master Bedroom
        addDoor(7, 8); // Master Bedroom <-> Target Room
    }

    void addDoor(int u, int v) {
        adj[u].push_back({v, false});
        adj[v].push_back({u, false});
    }

    int size() const { return static_cast<int>(rooms.size()); }
    string getName(int idx) const { return rooms[idx]; }

    int getHeuristic(int node, int goal) const {
        if (goal == 8) return estRoomsRemaining[node];
        if (node == goal) return 0;
        return (node == 9 || goal == 9) ? 999 : 2;
    }

    void toggleDoorLock(int u, int v) {
        bool found = false;
        for (auto& d : adj[u]) {
            if (d.to == v) {
                d.locked = !d.locked;
                found = true;
            }
        }
        for (auto& d : adj[v]) {
            if (d.to == u) d.locked = !d.locked;
        }
        if (found) {
            cout << "  -> Door between " << rooms[u] << " and " << rooms[v] << " toggled.\n";
        } else {
            cout << "  -> No door exists between those two rooms.\n";
        }
    }

    void unlockAllDoors() {
        for (auto& doors : adj) {
            for (auto& d : doors) d.locked = false;
        }
        cout << "  -> All smart home doors unlocked.\n";
    }

    void displayHouseLayout(int start, int goal, int batteryLimit) const {
        cout << "\n================= SMART HOME STATE-SPACE GRAPH =================\n";
        cout << "Start: [" << start << "] " << rooms[start]
             << "  |  Goal: [" << goal << "] " << rooms[goal]
             << "  |  Battery Budget: " << batteryLimit << " moves\n\n";
        cout << left << setw(22) << "Room (ID)" << setw(15) << "h(n) (Rooms)" << "Connected Rooms (Doors)\n";
        cout << string(74, '-') << "\n";
        for (int i = 0; i < size(); ++i) {
            string label = "[" + to_string(i) + "] " + rooms[i];
            cout << left << setw(22) << label << setw(15) << getHeuristic(i, goal);
            bool first = true;
            for (const auto& d : adj[i]) {
                if (!first) cout << ", ";
                cout << rooms[d.to] << (d.locked ? " (LOCKED)" : "");
                first = false;
            }
            if (adj[i].empty()) cout << "(Isolated - No Doors)";
            cout << "\n";
        }
        cout << "================================================================\n";
    }

    int getShortestPathLength(int start, int goal) const {
        int n = size();
        vector<int> dist(n, -1);
        queue<int> q;
        dist[start] = 0;
        q.push(start);
        while (!q.empty()) {
            int u = q.front();
            q.pop();
            if (u == goal) return dist[u];
            for (const auto& d : adj[u]) {
                if (!d.locked && dist[d.to] == -1) {
                    dist[d.to] = dist[u] + 1;
                    q.push(d.to);
                }
            }
        }
        return -1;
    }

    VacuumResult runBFS(int start, int goal, int batteryLimit) const {
        auto t0 = chrono::high_resolution_clock::now();
        VacuumResult res;
        res.algorithm = "Breadth-First Search (BFS)";
        res.type = "Uninformed (Blind)";
        res.timeComplexity = "O(V + E)";

        int n = size();
        vector<bool> visited(n, false);
        vector<int> parent(n, -1);
        queue<int> q;

        visited[start] = true;
        q.push(start);
        size_t visitedCount = 1;
        res.peakMemoryNodes = q.size() + visitedCount;

        while (!q.empty()) {
            int u = q.front();
            q.pop();
            res.nodesExplored++;

            if (u == goal) {
                res.goalReached = true;
                break;
            }

            for (const auto& d : adj[u]) {
                if (!d.locked && !visited[d.to]) {
                    visited[d.to] = true;
                    visitedCount++;
                    parent[d.to] = u;
                    q.push(d.to);
                }
            }
            res.peakMemoryNodes = max(res.peakMemoryNodes, q.size() + visitedCount);
        }

        auto t1 = chrono::high_resolution_clock::now();
        res.timeMicroseconds = chrono::duration<double, micro>(t1 - t0).count();

        if (res.goalReached) {
            res.path = reconstructPath(start, goal, parent);
            res.pathLength = static_cast<int>(res.path.size()) - 1;
            int opt = getShortestPathLength(start, goal);
            res.isOptimalLength = (res.pathLength == opt);
            res.withinBattery = (res.pathLength <= batteryLimit);
            res.note = "Guaranteed shortest path, but explores many rooms (higher memory).";
        } else {
            res.note = "Target room unreachable (locked doors or isolated room).";
        }
        return res;
    }

    VacuumResult runDFS(int start, int goal, int batteryLimit, int depthLimit = -1) const {
        auto t0 = chrono::high_resolution_clock::now();
        VacuumResult res;
        res.algorithm = (depthLimit < 0)
                            ? "Depth-First Search (DFS)"
                            : "Depth-Limited DFS (Limit=" + to_string(depthLimit) + ")";
        res.type = "Uninformed (Blind)";
        res.timeComplexity = "O(V + E)";

        int n = size();
        vector<bool> visited(n, false);
        vector<int> parent(n, -1);
        stack<tuple<int, int, int>> st; // {room, depth, parent}
        st.push({start, 0, -1});
        size_t visitedCount = 0;

        while (!st.empty()) {
            auto [u, depth, p] = st.top();
            st.pop();

            if (visited[u]) continue;
            visited[u] = true;
            visitedCount++;
            parent[u] = p;
            res.nodesExplored++;
            res.peakMemoryNodes = max(res.peakMemoryNodes, st.size() + visitedCount);

            if (u == goal) {
                res.goalReached = true;
                break;
            }

            if (depthLimit >= 0 && depth >= depthLimit) continue;

            for (int i = static_cast<int>(adj[u].size()) - 1; i >= 0; --i) {
                const auto& d = adj[u][i];
                if (!d.locked && !visited[d.to]) {
                    st.push({d.to, depth + 1, u});
                }
            }
            res.peakMemoryNodes = max(res.peakMemoryNodes, st.size() + visitedCount);
        }

        auto t1 = chrono::high_resolution_clock::now();
        res.timeMicroseconds = chrono::duration<double, micro>(t1 - t0).count();

        if (res.goalReached) {
            res.path = reconstructPath(start, goal, parent);
            res.pathLength = static_cast<int>(res.path.size()) - 1;
            int opt = getShortestPathLength(start, goal);
            res.isOptimalLength = (res.pathLength == opt);
            res.withinBattery = (res.pathLength <= batteryLimit);
            res.note = res.isOptimalLength
                           ? "Reached shortest path."
                           : "Wasted robot battery on longer path (" + to_string(res.pathLength) + " vs optimal " + to_string(opt) + " moves)!";
        } else {
            res.note = (depthLimit >= 0) ? "MISSED GOAL due to depth limit (" + to_string(depthLimit) + ")!"
                                         : "Target room unreachable.";
        }
        return res;
    }

    VacuumResult runGreedy(int start, int goal, int batteryLimit) const {
        auto t0 = chrono::high_resolution_clock::now();
        VacuumResult res;
        res.algorithm = "Greedy Best-First Search";
        res.type = "Informed (Heuristic)";
        res.timeComplexity = "O(E log V)";

        int n = size();
        vector<bool> visited(n, false);
        vector<int> parent(n, -1);

        using GState = tuple<int, int, int>; // {h(n), room, parent}
        priority_queue<GState, vector<GState>, greater<GState>> pq;
        pq.push({getHeuristic(start, goal), start, -1});
        size_t visitedCount = 0;

        while (!pq.empty()) {
            auto [h, u, p] = pq.top();
            pq.pop();

            if (visited[u]) continue;
            visited[u] = true;
            visitedCount++;
            parent[u] = p;
            res.nodesExplored++;
            res.peakMemoryNodes = max(res.peakMemoryNodes, pq.size() + visitedCount);

            if (u == goal) {
                res.goalReached = true;
                break;
            }

            for (const auto& d : adj[u]) {
                if (!d.locked && !visited[d.to]) {
                    pq.push({getHeuristic(d.to, goal), d.to, u});
                }
            }
            res.peakMemoryNodes = max(res.peakMemoryNodes, pq.size() + visitedCount);
        }

        auto t1 = chrono::high_resolution_clock::now();
        res.timeMicroseconds = chrono::duration<double, micro>(t1 - t0).count();

        if (res.goalReached) {
            res.path = reconstructPath(start, goal, parent);
            res.pathLength = static_cast<int>(res.path.size()) - 1;
            int opt = getShortestPathLength(start, goal);
            res.isOptimalLength = (res.pathLength == opt);
            res.withinBattery = (res.pathLength <= batteryLimit);
            res.note = res.isOptimalLength
                           ? "Very fast! Heuristic led directly to shortest path here (not guaranteed in all layouts)."
                           : "Suboptimal path found due to greedy heuristic choice.";
        } else {
            res.note = "Target room unreachable.";
        }
        return res;
    }

    VacuumResult runAStar(int start, int goal, int batteryLimit) const {
        auto t0 = chrono::high_resolution_clock::now();
        VacuumResult res;
        res.algorithm = "A* Search";
        res.type = "Informed (Heuristic)";
        res.timeComplexity = "O(E log V)";

        int n = size();
        const int INF = numeric_limits<int>::max();
        vector<int> bestG(n, INF);
        vector<bool> closed(n, false);
        vector<int> parent(n, -1);

        using AState = tuple<int, int, int, int>; // {f(n), g(n), room, parent}
        priority_queue<AState, vector<AState>, greater<AState>> pq;
        bestG[start] = 0;
        pq.push({getHeuristic(start, goal), 0, start, -1});
        size_t closedCount = 0;

        while (!pq.empty()) {
            auto [f, g, u, p] = pq.top();
            pq.pop();

            if (closed[u]) continue;
            closed[u] = true;
            closedCount++;
            parent[u] = p;
            res.nodesExplored++;
            res.peakMemoryNodes = max(res.peakMemoryNodes, pq.size() + closedCount);

            if (u == goal) {
                res.goalReached = true;
                break;
            }

            for (const auto& d : adj[u]) {
                if (!d.locked && !closed[d.to]) {
                    int ng = g + 1; // Each door transition costs 1 unit of energy/move
                    if (ng < bestG[d.to]) {
                        bestG[d.to] = ng;
                        int nf = ng + getHeuristic(d.to, goal);
                        pq.push({nf, ng, d.to, u});
                    }
                }
            }
            res.peakMemoryNodes = max(res.peakMemoryNodes, pq.size() + closedCount);
        }

        auto t1 = chrono::high_resolution_clock::now();
        res.timeMicroseconds = chrono::duration<double, micro>(t1 - t0).count();

        if (res.goalReached) {
            res.path = reconstructPath(start, goal, parent);
            res.pathLength = static_cast<int>(res.path.size()) - 1;
            int opt = getShortestPathLength(start, goal);
            res.isOptimalLength = (res.pathLength == opt);
            res.withinBattery = (res.pathLength <= batteryLimit);
            res.note = "Minimizes energy/moves (guaranteed optimal) AND explores fewer rooms than BFS!";
        } else {
            res.note = "Target room unreachable.";
        }
        return res;
    }

    void printResult(const VacuumResult& res, int batteryLimit) const {
        cout << "\n------------------------------------------------------------\n";
        cout << "Algorithm       : " << res.algorithm << " [" << res.type << "]\n";
        if (!res.goalReached) {
            cout << "Goal Status     : [GOAL MISSED] Robot could not reach target room!\n";
        } else {
            cout << "Goal Status     : [REACHED ROOM] ";
            if (!res.withinBattery) {
                cout << "BATTERY DEPLETED! (" << res.pathLength << " > " << batteryLimit << " moves - MISSED ENERGY GOAL!)\n";
            } else if (!res.isOptimalLength) {
                cout << "SUBOPTIMAL (Extra energy consumed!)\n";
            } else {
                cout << "OPTIMAL ENERGY PATH!\n";
            }
            cout << "Path Taken      : ";
            for (size_t i = 0; i < res.path.size(); ++i) {
                cout << rooms[res.path[i]] << (i + 1 < res.path.size() ? " -> " : "");
            }
            cout << "\n";
            cout << "Path Length     : " << res.pathLength << " moves (doors)\n";
        }
        cout << "Nodes Explored  : " << res.nodesExplored << "\n";
        cout << "Memory Usage    : " << res.peakMemoryNodes << " nodes (peak frontier + visited)\n";
        cout << "Time Complexity : " << res.timeComplexity << " (" << fixed << setprecision(2) << res.timeMicroseconds << " us)\n";
        cout << "Analysis Note   : " << res.note << "\n";
        cout << "------------------------------------------------------------\n";
    }

    void compareAll(int start, int goal, int batteryLimit) const {
        vector<VacuumResult> results = {
            runBFS(start, goal, batteryLimit),
            runDFS(start, goal, batteryLimit),
            runGreedy(start, goal, batteryLimit),
            runAStar(start, goal, batteryLimit)
        };

        cout << "\n================== ROBOT VACUUM SEARCH COMPARISON ==================\n";
        cout << "Mission: " << rooms[start] << " ---> " << rooms[goal]
             << " (Battery Budget: " << batteryLimit << " moves)\n\n";
        cout << left << setw(27) << "Algorithm"
             << setw(18) << "Goal / Battery"
             << setw(9) << "Length"
             << setw(10) << "Explored"
             << setw(9) << "Memory"
             << setw(12) << "Complexity"
             << "Time(us)\n";
        cout << string(94, '-') << "\n";

        for (const auto& r : results) {
            string status;
            if (!r.goalReached) status = "MISSED (No Path)";
            else if (!r.withinBattery) status = "MISSED (Battery)";
            else status = "REACHED GOAL";

            string lenStr = r.goalReached ? to_string(r.pathLength) : "-";
            cout << left << setw(27) << r.algorithm
                 << setw(18) << status
                 << setw(9) << lenStr
                 << setw(10) << r.nodesExplored
                 << setw(9) << r.peakMemoryNodes
                 << setw(12) << r.timeComplexity
                 << fixed << setprecision(2) << r.timeMicroseconds << "\n";
        }
        cout << string(94, '-') << "\n";

        cout << "\nPaths:\n";
        for (const auto& r : results) {
            cout << " * " << r.algorithm << ": ";
            if (!r.goalReached) {
                cout << "[GOAL MISSED] " << r.note << "\n";
            } else {
                for (size_t i = 0; i < r.path.size(); ++i) {
                    cout << rooms[r.path[i]] << (i + 1 < r.path.size() ? " -> " : "");
                }
                cout << " (" << r.pathLength << " moves"
                     << (r.withinBattery ? ", Battery OK" : ", OUT OF BATTERY!") << ")\n";
            }
        }
        cout << "====================================================================\n";
    }

    void showBestAlgorithmAdvisor() const {
        cout << "\n=========== WHICH ALGORITHM IS BETTER FOR PROBLEM 3? ===========\n";
        cout << "WINNER: A* SEARCH\n\n";
        cout << "Comparison for Robot Vacuum Navigation:\n";
        cout << "1. A* SEARCH (Best Overall):\n";
        cout << "   - Guarantees the MINIMUM number of room moves (4 moves), saving\n";
        cout << "     battery and movement energy.\n";
        cout << "   - Uses h(n) (estimated rooms remaining) to explore FEWER rooms\n";
        cout << "     and use LESS memory than blind BFS.\n\n";
        cout << "2. BFS (Complete & Optimal for unweighted doors, but High Memory):\n";
        cout << "   - Finds the 4-move path too, but explores level-by-level blindly,\n";
        cout << "     touching almost every room in the house.\n\n";
        cout << "3. DFS (Low Memory, Poor Energy Efficiency):\n";
        cout << "   - May wander down Guest Room -> Study -> Dining -> Master -> Target\n";
        cout << "     or even longer detours, wasting battery.\n\n";
        cout << "4. GREEDY BEST-FIRST (Fast, Not Guaranteed Optimal):\n";
        cout << "   - Works fast when heuristic is accurate, but can get trapped in\n";
        cout << "     dead ends or longer hallways in complex floor plans.\n";
        cout << "================================================================\n";
    }
};

int readInt(const string& prompt, int minVal, int maxVal) {
    int val;
    while (true) {
        cout << prompt;
        if (cin >> val && val >= minVal && val <= maxVal) {
            return val;
        }
        cout << "Invalid input. Please enter a number between " << minVal << " and " << maxVal << ".\n";
        cin.clear();
        cin.ignore(numeric_limits<streamsize>::max(), '\n');
    }
}

int main() {
    SmartHomeGraph home;
    int startRoom = 0;    // Charging Station
    int goalRoom = 8;     // Target Room
    int batteryLimit = 4; // Exact optimal move budget to test battery exhaustion vs optimal!

    while (true) {
        cout << "\n==========================================================\n";
        cout << "  PROBLEM 3: ROBOT VACUUM CLEANER NAVIGATION (MENU)\n";
        cout << "==========================================================\n";
        cout << "Active Mission: [" << startRoom << "] " << home.getName(startRoom)
             << " --> [" << goalRoom << "] " << home.getName(goalRoom)
             << " (Battery Budget: " << batteryLimit << " moves)\n";
        cout << "----------------------------------------------------------\n";
        cout << "1. Display Smart Home Graph & Heuristic Values\n";
        cout << "2. Run BFS (Uninformed Search)\n";
        cout << "3. Run DFS (Uninformed Search)\n";
        cout << "4. Run Greedy Best-First Search (Informed Search)\n";
        cout << "5. Run A* Search (Informed Search)\n";
        cout << "6. Compare All 4 Algorithms (Explored, Memory, Length, Time)\n";
        cout << "7. Which Algorithm is Better? (Advisor & Analysis)\n";
        cout << "8. Test 'Goal Missed' / Battery Limit / Lock Door / Custom Rooms\n";
        cout << "0. Exit\n";
        cout << "----------------------------------------------------------\n";

        int choice = readInt("Enter your choice (0-8): ", 0, 8);

        if (choice == 0) {
            cout << "Robot returning to sleep mode. Goodbye!\n";
            break;
        } else if (choice == 1) {
            home.displayHouseLayout(startRoom, goalRoom, batteryLimit);
        } else if (choice == 2) {
            home.printResult(home.runBFS(startRoom, goalRoom, batteryLimit), batteryLimit);
        } else if (choice == 3) {
            home.printResult(home.runDFS(startRoom, goalRoom, batteryLimit), batteryLimit);
        } else if (choice == 4) {
            home.printResult(home.runGreedy(startRoom, goalRoom, batteryLimit), batteryLimit);
        } else if (choice == 5) {
            home.printResult(home.runAStar(startRoom, goalRoom, batteryLimit), batteryLimit);
        } else if (choice == 6) {
            home.compareAll(startRoom, goalRoom, batteryLimit);
        } else if (choice == 7) {
            home.showBestAlgorithmAdvisor();
        } else if (choice == 8) {
            cout << "\n--- TEST SCENARIOS (GOAL REACHED vs MISSED) ---\n";
            cout << "1. Change Start & Goal Room (Select [9] Locked Attic for UNREACHABLE GOAL)\n";
            cout << "2. Adjust Battery Move Budget (e.g., 3 moves -> ALL miss; 4 moves -> DFS fails!)\n";
            cout << "3. Run Depth-Limited DFS (Limit = 2 or 3 -> misses goal)\n";
            cout << "4. Lock / Unlock a Door Between Two Rooms\n";
            cout << "5. Reset Defaults (Charging Station -> Target Room, Battery = 4, Unlocked)\n";
            int sub = readInt("Select test option (1-5): ", 1, 5);
            if (sub == 1) {
                home.displayHouseLayout(startRoom, goalRoom, batteryLimit);
                startRoom = readInt("Enter Start Room ID (0-" + to_string(home.size() - 1) + "): ", 0, home.size() - 1);
                goalRoom = readInt("Enter Goal Room ID (0-" + to_string(home.size() - 1) + "): ", 0, home.size() - 1);
            } else if (sub == 2) {
                batteryLimit = readInt("Enter battery budget in moves (1-20): ", 1, 20);
            } else if (sub == 3) {
                int lim = readInt("Enter depth limit (0-10): ", 0, 10);
                home.printResult(home.runDFS(startRoom, goalRoom, batteryLimit, lim), batteryLimit);
            } else if (sub == 4) {
                home.displayHouseLayout(startRoom, goalRoom, batteryLimit);
                int u = readInt("Enter first room ID: ", 0, home.size() - 1);
                int v = readInt("Enter second room ID: ", 0, home.size() - 1);
                home.toggleDoorLock(u, v);
            } else if (sub == 5) {
                startRoom = 0;
                goalRoom = 8;
                batteryLimit = 4;
                home.unlockAllDoors();
            }
        }
    }
    return 0;
}
