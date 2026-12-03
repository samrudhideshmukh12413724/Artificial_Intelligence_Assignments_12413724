#include <algorithm>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <limits>
#include <queue>
#include <string>
#include <tuple>
#include <vector>

using namespace std;

struct Road {
    int to;
    int travelCost; // Travel time in minutes
    bool blocked = false;
};

struct EmergencyResult {
    string algorithm;
    string type;
    bool goalReached = false;
    bool isOptimalCost = false;
    bool withinDeadline = false;
    vector<int> path;
    int totalCost = 0;
    int hops = 0;
    int nodesExpanded = 0;
    size_t peakMemoryNodes = 0;
    double timeMicroseconds = 0.0;
    string note;
};

class CityRoadNetwork {
private:
    vector<string> intersections;
    vector<vector<Road>> adj;
    vector<int> straightLineHeuristic; // Estimated straight-line travel time (min) to City Hospital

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

    int computePathCost(const vector<int>& path) const {
        int total = 0;
        for (size_t i = 0; i + 1 < path.size(); ++i) {
            int u = path[i];
            int v = path[i + 1];
            for (const auto& r : adj[u]) {
                if (r.to == v && !r.blocked) {
                    total += r.travelCost;
                    break;
                }
            }
        }
        return total;
    }

public:
    CityRoadNetwork() {
        intersections = {
            "Ambulance Station", // 0 (Start)
            "Highway Exit",      // 1 (Looks close in straight-line h=10, but heavy traffic = 25 min!)
            "Central Square",    // 2
            "Old Town",          // 3
            "Market Road",       // 4
            "River Bridge",      // 5
            "Metro Junction",    // 6
            "City Hospital",     // 7 (Goal)
            "Isolated Island"    // 8 (Disconnected node for testing unreachable goal)
        };
        int n = static_cast<int>(intersections.size());
        adj.resize(n);

        // Admissible straight-line heuristic h(n) to City Hospital (node 7)
        straightLineHeuristic = {
            16,  // Ambulance Station (actual min = 18)
            10,  // Highway Exit (actual min = 25 -> misleads Greedy Search!)
            12,  // Central Square (actual min = 14)
            14,  // Old Town (actual min = 16)
            8,   // Market Road (actual min = 9)
            9,   // River Bridge (actual min = 10)
            4,   // Metro Junction (actual min = 5)
            0,   // City Hospital (Goal)
            999  // Isolated Island (Unreachable)
        };

        // Weighted undirected city roads (travel cost in minutes)
        addRoad(0, 1, 15); // Ambulance Station <-> Highway Exit (15)
        addRoad(0, 2, 4);  // Ambulance Station <-> Central Square (4)
        addRoad(0, 3, 6);  // Ambulance Station <-> Old Town (6)
        addRoad(1, 7, 25); // Highway Exit <-> City Hospital (25) => 2-hop route costs 40 min!
        addRoad(2, 4, 5);  // Central Square <-> Market Road (5)
        addRoad(2, 5, 12); // Central Square <-> River Bridge (12)
        addRoad(3, 4, 7);  // Old Town <-> Market Road (7)
        addRoad(3, 5, 8);  // Old Town <-> River Bridge (8)
        addRoad(4, 6, 4);  // Market Road <-> Metro Junction (4)
        addRoad(5, 7, 10); // River Bridge <-> City Hospital (10)
        addRoad(6, 7, 5);  // Metro Junction <-> City Hospital (5) => Optimal: 4+5+4+5 = 18 min!
    }

    void addRoad(int u, int v, int cost) {
        adj[u].push_back({v, cost, false});
        adj[v].push_back({u, cost, false});
    }

    int size() const { return static_cast<int>(intersections.size()); }
    string getName(int idx) const { return intersections[idx]; }

    int getHeuristic(int node, int goal) const {
        if (goal == 7) return straightLineHeuristic[node];
        if (node == goal) return 0;
        return (node == 8 || goal == 8) ? 999 : 3;
    }

    void toggleRoadBlock(int u, int v) {
        bool found = false;
        for (auto& r : adj[u]) {
            if (r.to == v) {
                r.blocked = !r.blocked;
                found = true;
            }
        }
        for (auto& r : adj[v]) {
            if (r.to == u) r.blocked = !r.blocked;
        }
        if (found) {
            cout << "  -> Road between " << intersections[u] << " and " << intersections[v] << " toggled.\n";
        } else {
            cout << "  -> No direct road between those intersections.\n";
        }
    }

    void resetAllRoads() {
        for (auto& roads : adj) {
            for (auto& r : roads) r.blocked = false;
        }
        cout << "  -> All city roads reopened.\n";
    }

    void displayNetwork(int start, int goal, int deadline) const {
        cout << "\n=================== CITY ROAD NETWORK ====================\n";
        cout << "Start: [" << start << "] " << intersections[start]
             << "  |  Goal: [" << goal << "] " << intersections[goal]
             << "  |  Critical Window: " << deadline << " min\n\n";
        cout << left << setw(24) << "Intersection (ID)" << setw(13) << "h(n) (min)" << "Connected Roads (Cost in min)\n";
        cout << string(76, '-') << "\n";
        for (int i = 0; i < size(); ++i) {
            string label = "[" + to_string(i) + "] " + intersections[i];
            cout << left << setw(24) << label << setw(13) << getHeuristic(i, goal);
            bool first = true;
            for (const auto& r : adj[i]) {
                if (!first) cout << ", ";
                cout << intersections[r.to] << "(" << r.travelCost << "m" << (r.blocked ? ", CLOSED" : "") << ")";
                first = false;
            }
            if (adj[i].empty()) cout << "(Isolated - No Roads)";
            cout << "\n";
        }
        cout << "==========================================================\n";
    }

    int getOptimalCost(int start, int goal) const {
        int n = size();
        const int INF = numeric_limits<int>::max();
        vector<int> dist(n, INF);
        priority_queue<pair<int, int>, vector<pair<int, int>>, greater<pair<int, int>>> pq;
        dist[start] = 0;
        pq.push({0, start});
        while (!pq.empty()) {
            auto [d, u] = pq.top();
            pq.pop();
            if (d > dist[u]) continue;
            for (const auto& r : adj[u]) {
                if (!r.blocked && dist[u] + r.travelCost < dist[r.to]) {
                    dist[r.to] = dist[u] + r.travelCost;
                    pq.push({dist[r.to], r.to});
                }
            }
        }
        return dist[goal];
    }

    EmergencyResult runBFS(int start, int goal, int deadline) const {
        auto t0 = chrono::high_resolution_clock::now();
        EmergencyResult res;
        res.algorithm = "Breadth-First Search (BFS)";
        res.type = "Uninformed (Blind)";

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
            res.nodesExpanded++;

            if (u == goal) {
                res.goalReached = true;
                break;
            }

            for (const auto& r : adj[u]) {
                if (!r.blocked && !visited[r.to]) {
                    visited[r.to] = true;
                    visitedCount++;
                    parent[r.to] = u;
                    q.push(r.to);
                }
            }
            res.peakMemoryNodes = max(res.peakMemoryNodes, q.size() + visitedCount);
        }

        auto t1 = chrono::high_resolution_clock::now();
        res.timeMicroseconds = chrono::duration<double, micro>(t1 - t0).count();

        if (res.goalReached) {
            res.path = reconstructPath(start, goal, parent);
            res.hops = static_cast<int>(res.path.size()) - 1;
            res.totalCost = computePathCost(res.path);
            int opt = getOptimalCost(start, goal);
            res.isOptimalCost = (res.totalCost == opt);
            res.withinDeadline = (res.totalCost <= deadline);
            res.note = res.isOptimalCost ? "Found optimal cost route."
                                         : "Ignores road weights! Took heavy-traffic 2-hop road (" + to_string(res.totalCost) + " vs optimal " + to_string(opt) + " min).";
        } else {
            res.note = "Hospital unreachable (all paths blocked or isolated).";
        }
        return res;
    }

    EmergencyResult runUCS(int start, int goal, int deadline) const {
        auto t0 = chrono::high_resolution_clock::now();
        EmergencyResult res;
        res.algorithm = "Uniform Cost Search (UCS)";
        res.type = "Uninformed (Weighted)";

        int n = size();
        const int INF = numeric_limits<int>::max();
        vector<int> bestG(n, INF);
        vector<bool> closed(n, false);
        vector<int> parent(n, -1);

        // Min-heap: {g(n), node, parent}
        using State = tuple<int, int, int>;
        priority_queue<State, vector<State>, greater<State>> pq;
        bestG[start] = 0;
        pq.push({0, start, -1});
        size_t closedCount = 0;

        while (!pq.empty()) {
            auto [g, u, p] = pq.top();
            pq.pop();

            if (closed[u]) continue;
            closed[u] = true;
            closedCount++;
            parent[u] = p;
            res.nodesExpanded++;
            res.peakMemoryNodes = max(res.peakMemoryNodes, pq.size() + closedCount);

            if (u == goal) {
                res.goalReached = true;
                break;
            }

            for (const auto& r : adj[u]) {
                if (!r.blocked && !closed[r.to]) {
                    int ng = g + r.travelCost;
                    if (ng < bestG[r.to]) {
                        bestG[r.to] = ng;
                        pq.push({ng, r.to, u});
                    }
                }
            }
            res.peakMemoryNodes = max(res.peakMemoryNodes, pq.size() + closedCount);
        }

        auto t1 = chrono::high_resolution_clock::now();
        res.timeMicroseconds = chrono::duration<double, micro>(t1 - t0).count();

        if (res.goalReached) {
            res.path = reconstructPath(start, goal, parent);
            res.hops = static_cast<int>(res.path.size()) - 1;
            res.totalCost = computePathCost(res.path);
            int opt = getOptimalCost(start, goal);
            res.isOptimalCost = (res.totalCost == opt);
            res.withinDeadline = (res.totalCost <= deadline);
            res.note = "Guaranteed optimal route, but expands more nodes blindly (no heuristic).";
        } else {
            res.note = "Hospital unreachable (all paths blocked or isolated).";
        }
        return res;
    }

    EmergencyResult runGreedy(int start, int goal, int deadline) const {
        auto t0 = chrono::high_resolution_clock::now();
        EmergencyResult res;
        res.algorithm = "Greedy Best-First Search";
        res.type = "Informed (Heuristic)";

        int n = size();
        vector<bool> visited(n, false);
        vector<int> parent(n, -1);

        // Min-heap: {h(n), node, parent}
        using GState = tuple<int, int, int>;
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
            res.nodesExpanded++;
            res.peakMemoryNodes = max(res.peakMemoryNodes, pq.size() + visitedCount);

            if (u == goal) {
                res.goalReached = true;
                break;
            }

            for (const auto& r : adj[u]) {
                if (!r.blocked && !visited[r.to]) {
                    pq.push({getHeuristic(r.to, goal), r.to, u});
                }
            }
            res.peakMemoryNodes = max(res.peakMemoryNodes, pq.size() + visitedCount);
        }

        auto t1 = chrono::high_resolution_clock::now();
        res.timeMicroseconds = chrono::duration<double, micro>(t1 - t0).count();

        if (res.goalReached) {
            res.path = reconstructPath(start, goal, parent);
            res.hops = static_cast<int>(res.path.size()) - 1;
            res.totalCost = computePathCost(res.path);
            int opt = getOptimalCost(start, goal);
            res.isOptimalCost = (res.totalCost == opt);
            res.withinDeadline = (res.totalCost <= deadline);
            res.note = res.isOptimalCost
                           ? "Reached optimal route quickly."
                           : "FOOLED by straight-line h(n) at Highway Exit! Ignored road cost (" + to_string(res.totalCost) + " vs optimal " + to_string(opt) + " min).";
        } else {
            res.note = "Hospital unreachable (all paths blocked or isolated).";
        }
        return res;
    }

    EmergencyResult runAStar(int start, int goal, int deadline) const {
        auto t0 = chrono::high_resolution_clock::now();
        EmergencyResult res;
        res.algorithm = "A* Search";
        res.type = "Informed (Heuristic)";

        int n = size();
        const int INF = numeric_limits<int>::max();
        vector<int> bestG(n, INF);
        vector<bool> closed(n, false);
        vector<int> parent(n, -1);

        // Min-heap: {f(n), g(n), node, parent}
        using AState = tuple<int, int, int, int>;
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
            res.nodesExpanded++;
            res.peakMemoryNodes = max(res.peakMemoryNodes, pq.size() + closedCount);

            if (u == goal) {
                res.goalReached = true;
                break;
            }

            for (const auto& r : adj[u]) {
                if (!r.blocked && !closed[r.to]) {
                    int ng = g + r.travelCost;
                    if (ng < bestG[r.to]) {
                        bestG[r.to] = ng;
                        int nf = ng + getHeuristic(r.to, goal);
                        pq.push({nf, ng, r.to, u});
                    }
                }
            }
            res.peakMemoryNodes = max(res.peakMemoryNodes, pq.size() + closedCount);
        }

        auto t1 = chrono::high_resolution_clock::now();
        res.timeMicroseconds = chrono::duration<double, micro>(t1 - t0).count();

        if (res.goalReached) {
            res.path = reconstructPath(start, goal, parent);
            res.hops = static_cast<int>(res.path.size()) - 1;
            res.totalCost = computePathCost(res.path);
            int opt = getOptimalCost(start, goal);
            res.isOptimalCost = (res.totalCost == opt);
            res.withinDeadline = (res.totalCost <= deadline);
            res.note = "Optimal route guaranteed AND expands fewer nodes than UCS!";
        } else {
            res.note = "Hospital unreachable (all paths blocked or isolated).";
        }
        return res;
    }

    void printResult(const EmergencyResult& res, int deadline) const {
        cout << "\n------------------------------------------------------------\n";
        cout << "Algorithm       : " << res.algorithm << " [" << res.type << "]\n";
        if (!res.goalReached) {
            cout << "Goal Status     : [GOAL MISSED] Hospital could not be reached!\n";
        } else {
            cout << "Goal Status     : [REACHED HOSPITAL] ";
            if (!res.withinDeadline) {
                cout << "WARNING: MISSED EMERGENCY DEADLINE (" << res.totalCost << " > " << deadline << " min)!\n";
            } else if (!res.isOptimalCost) {
                cout << "SUBOPTIMAL (Missed fastest route!)\n";
            } else {
                cout << "OPTIMAL & ON TIME!\n";
            }
            cout << "Route Taken     : ";
            for (size_t i = 0; i < res.path.size(); ++i) {
                cout << intersections[res.path[i]] << (i + 1 < res.path.size() ? " -> " : "");
            }
            cout << "\n";
            cout << "Total Cost      : " << res.totalCost << " minutes (" << res.hops << " roads)\n";
        }
        cout << "Nodes Expanded  : " << res.nodesExpanded << "\n";
        cout << "Peak Memory     : " << res.peakMemoryNodes << " nodes\n";
        cout << "Execution Time  : " << fixed << setprecision(2) << res.timeMicroseconds << " us\n";
        cout << "Analysis Note   : " << res.note << "\n";
        cout << "------------------------------------------------------------\n";
    }

    void compareAll(int start, int goal, int deadline) const {
        vector<EmergencyResult> results = {
            runBFS(start, goal, deadline),
            runUCS(start, goal, deadline),
            runGreedy(start, goal, deadline),
            runAStar(start, goal, deadline)
        };

        cout << "\n====================== EMERGENCY ROUTE COMPARISON ======================\n";
        cout << "Dispatch: " << intersections[start] << " ---> " << intersections[goal]
             << " (Critical Deadline: " << deadline << " min)\n\n";
        cout << left << setw(27) << "Algorithm"
             << setw(18) << "Goal / Deadline"
             << setw(11) << "Cost(min)"
             << setw(10) << "Expanded"
             << setw(9) << "Optimal?"
             << "Time(us)\n";
        cout << string(86, '-') << "\n";

        for (const auto& r : results) {
            string status;
            if (!r.goalReached) status = "MISSED (Unreach)";
            else if (!r.withinDeadline) status = "MISSED DEADLINE";
            else status = "REACHED ON TIME";

            string costStr = r.goalReached ? to_string(r.totalCost) : "-";
            string optStr = !r.goalReached ? "No" : (r.isOptimalCost ? "YES" : "No");
            cout << left << setw(27) << r.algorithm
                 << setw(18) << status
                 << setw(11) << costStr
                 << setw(10) << r.nodesExpanded
                 << setw(9) << optStr
                 << fixed << setprecision(2) << r.timeMicroseconds << "\n";
        }
        cout << string(86, '-') << "\n";

        cout << "\nDetailed Paths:\n";
        for (const auto& r : results) {
            cout << " * " << r.algorithm << ": ";
            if (!r.goalReached) {
                cout << "[MISSED GOAL] " << r.note << "\n";
            } else {
                for (size_t i = 0; i < r.path.size(); ++i) {
                    cout << intersections[r.path[i]] << (i + 1 < r.path.size() ? " -> " : "");
                }
                cout << " (" << r.totalCost << " min)\n";
            }
        }
        cout << "========================================================================\n";
    }

    void showBestAlgorithmAdvisor() const {
        cout << "\n=========== WHICH ALGORITHM IS BETTER FOR PROBLEM 2? ===========\n";
        cout << "WINNER: A* SEARCH\n\n";
        cout << "Why A* is the clear winner for Medical Emergency Routing:\n";
        cout << "1. OPTIMALITY (Saves Lives): City roads have unequal travel times.\n";
        cout << "   - BFS picks the 2-hop Highway Exit route (40 min - misses 25m window!).\n";
        cout << "   - Greedy gets fooled by Highway Exit's low h(n)=10 and ALSO takes\n";
        cout << "     40 min!\n";
        cout << "   - UCS and A* both find the true fastest 18-min route.\n\n";
        cout << "2. EFFICIENCY (Faster Dispatch): Comparing UCS vs A*:\n";
        cout << "   - UCS expands nodes blindly in all directions (more nodes).\n";
        cout << "   - A* uses the admissible straight-line heuristic to steer directly\n";
        cout << "     toward the Hospital, expanding FEWER nodes for the same optimal\n";
        cout << "     18-minute route!\n";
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
    CityRoadNetwork city;
    int startNode = 0; // Ambulance Station
    int goalNode = 7;  // City Hospital
    int deadline = 25; // Emergency window in minutes

    while (true) {
        cout << "\n==========================================================\n";
        cout << "  PROBLEM 2: MEDICAL EMERGENCY ROUTE PLANNING (MENU)\n";
        cout << "==========================================================\n";
        cout << "Active Dispatch: [" << startNode << "] " << city.getName(startNode)
             << " --> [" << goalNode << "] " << city.getName(goalNode)
             << " (Deadline: " << deadline << " min)\n";
        cout << "----------------------------------------------------------\n";
        cout << "1. Display City Road Network & Heuristic Values\n";
        cout << "2. Run BFS (Uninformed - Ignores Road Costs)\n";
        cout << "3. Run Uniform Cost Search / UCS (Uninformed - Weighted)\n";
        cout << "4. Run Greedy Best-First Search (Informed)\n";
        cout << "5. Run A* Search (Informed)\n";
        cout << "6. Compare All 4 Algorithms (Cost, Nodes, Deadline Check)\n";
        cout << "7. Which Algorithm is Better? (Advisor & Analysis)\n";
        cout << "8. Test 'Goal Missed' / Custom Start-Goal / Road Closures\n";
        cout << "0. Exit\n";
        cout << "----------------------------------------------------------\n";

        int choice = readInt("Enter your choice (0-8): ", 0, 8);

        if (choice == 0) {
            cout << "Exiting Medical Emergency Route Planner. Stay safe!\n";
            break;
        } else if (choice == 1) {
            city.displayNetwork(startNode, goalNode, deadline);
        } else if (choice == 2) {
            city.printResult(city.runBFS(startNode, goalNode, deadline), deadline);
        } else if (choice == 3) {
            city.printResult(city.runUCS(startNode, goalNode, deadline), deadline);
        } else if (choice == 4) {
            city.printResult(city.runGreedy(startNode, goalNode, deadline), deadline);
        } else if (choice == 5) {
            city.printResult(city.runAStar(startNode, goalNode, deadline), deadline);
        } else if (choice == 6) {
            city.compareAll(startNode, goalNode, deadline);
        } else if (choice == 7) {
            city.showBestAlgorithmAdvisor();
        } else if (choice == 8) {
            cout << "\n--- TEST SCENARIOS (GOAL REACHED vs MISSED) ---\n";
            cout << "1. Change Start & Goal (Choose [8] Isolated Island to see GOAL MISSED)\n";
            cout << "2. Change Emergency Time Deadline (e.g., 25 min -> BFS/Greedy MISS deadline!)\n";
            cout << "3. Block / Reopen a City Road (Simulate Accident / Road Closure)\n";
            cout << "4. Reset Defaults (Ambulance -> Hospital, 25 min, All Roads Open)\n";
            int sub = readInt("Select test option (1-4): ", 1, 4);
            if (sub == 1) {
                city.displayNetwork(startNode, goalNode, deadline);
                startNode = readInt("Enter Start ID (0-" + to_string(city.size() - 1) + "): ", 0, city.size() - 1);
                goalNode = readInt("Enter Goal ID (0-" + to_string(city.size() - 1) + "): ", 0, city.size() - 1);
            } else if (sub == 2) {
                deadline = readInt("Enter emergency deadline in minutes (5-120): ", 5, 120);
            } else if (sub == 3) {
                city.displayNetwork(startNode, goalNode, deadline);
                int u = readInt("Enter first intersection ID: ", 0, city.size() - 1);
                int v = readInt("Enter second intersection ID: ", 0, city.size() - 1);
                city.toggleRoadBlock(u, v);
            } else if (sub == 4) {
                startNode = 0;
                goalNode = 7;
                deadline = 25;
                city.resetAllRoads();
            }
        }
    }
    return 0;
}
