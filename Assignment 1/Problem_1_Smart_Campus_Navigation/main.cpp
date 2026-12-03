#include <algorithm>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <queue>
#include <set>
#include <sstream>
#include <stack>
#include <string>
#include <tuple>
#include <vector>

using namespace std;

struct Edge {
    int to;
    int distance; // meters
    bool blocked = false;
};

struct SearchResult {
    string algorithm;
    string type; // Uninformed / Informed
    bool goalReached = false;
    bool isOptimalDistance = false;
    bool isOptimalHops = false;
    vector<int> path;
    int totalDistance = 0;
    int hops = 0;
    int nodesExpanded = 0;
    size_t peakMemoryNodes = 0; // max frontier + visited
    double timeMicroseconds = 0.0;
    string note;
};

class CampusGraph {
private:
    vector<string> locations;
    vector<vector<Edge>> adj;
    vector<int> heuristicToLibrary; // Estimated straight-line distance to Library (m)

    // Helper for DFS recursion or iterative with depth limit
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

    int computePathDistance(const vector<int>& path) const {
        int total = 0;
        for (size_t i = 0; i + 1 < path.size(); ++i) {
            int u = path[i];
            int v = path[i + 1];
            for (const auto& e : adj[u]) {
                if (e.to == v && !e.blocked) {
                    total += e.distance;
                    break;
                }
            }
        }
        return total;
    }

public:
    CampusGraph() {
        locations = {
            "Hostel",          // 0
            "Cafeteria",       // 1
            "Sports Complex",  // 2
            "Academic Block",  // 3
            "Auditorium",      // 4
            "Library",         // 5
            "Research Annex"   // 6 (Disconnected / Restricted zone for testing missed goal)
        };
        int n = static_cast<int>(locations.size());
        adj.resize(n);

        // Straight-line heuristic estimates to Library (node 5)
        heuristicToLibrary = {
            330, // Hostel -> actual shortest 370m
            230, // Cafeteria -> actual shortest 250m
            350, // Sports Complex -> actual shortest 400m
            90,  // Academic Block -> actual shortest 100m
            200, // Auditorium -> actual shortest 220m
            0,   // Library (Goal)
            999  // Research Annex (unreachable)
        };

        // Undirected campus walkways
        addEdge(0, 2, 300); // Hostel <-> Sports Complex (300m)
        addEdge(0, 1, 120); // Hostel <-> Cafeteria (120m)
        addEdge(2, 4, 250); // Sports Complex <-> Auditorium (250m)
        addEdge(2, 5, 400); // Sports Complex <-> Library (400m) [Direct 2-hop, 700m total]
        addEdge(1, 3, 150); // Cafeteria <-> Academic Block (150m)
        addEdge(1, 4, 180); // Cafeteria <-> Auditorium (180m)
        addEdge(3, 5, 100); // Academic Block <-> Library (100m) [3-hop, 370m optimal!]
        addEdge(4, 5, 220); // Auditorium <-> Library (220m)
    }

    void addEdge(int u, int v, int dist) {
        adj[u].push_back({v, dist, false});
        adj[v].push_back({u, dist, false});
    }

    int size() const { return static_cast<int>(locations.size()); }
    string getName(int idx) const { return locations[idx]; }
    int getHeuristic(int node, int goal) const {
        if (goal == 5) return heuristicToLibrary[node];
        if (node == goal) return 0;
        // Fallback generic admissible estimate if custom goal chosen
        return (node == 6 || goal == 6) ? 999 : 50;
    }

    void toggleBlockEdge(int u, int v) {
        bool found = false;
        for (auto& e : adj[u]) {
            if (e.to == v) {
                e.blocked = !e.blocked;
                found = true;
            }
        }
        for (auto& e : adj[v]) {
            if (e.to == u) {
                e.blocked = !e.blocked;
            }
        }
        if (found) {
            cout << "  -> Path between " << locations[u] << " and " << locations[v] << " toggled.\n";
        } else {
            cout << "  -> No direct path exists between those two locations.\n";
        }
    }

    void resetAllBlocks() {
        for (auto& edges : adj) {
            for (auto& e : edges) e.blocked = false;
        }
        cout << "  -> All campus walkways restored (unblocked).\n";
    }

    void displayMap(int start, int goal) const {
        cout << "\n==================== SMART CAMPUS MAP ====================\n";
        cout << "Current Start: [" << start << "] " << locations[start]
             << "   |   Current Goal: [" << goal << "] " << locations[goal] << "\n\n";
        cout << left << setw(20) << "Location (ID)" << setw(15) << "h(n) to Goal" << "Connected Paths (Distance)\n";
        cout << string(72, '-') << "\n";
        for (int i = 0; i < size(); ++i) {
            string label = "[" + to_string(i) + "] " + locations[i];
            cout << left << setw(20) << label << setw(15) << getHeuristic(i, goal);
            bool first = true;
            for (const auto& e : adj[i]) {
                if (!first) cout << ", ";
                cout << locations[e.to] << "(" << e.distance << "m" << (e.blocked ? ", BLOCKED" : "") << ")";
                first = false;
            }
            if (adj[i].empty()) cout << "(No walkways - Isolated)";
            cout << "\n";
        }
        cout << "==========================================================\n";
    }

    // Optimal distance & hops oracle (Dijkstra & BFS) to verify whether another algorithm missed optimality
    pair<int, int> getOptimalMetrics(int start, int goal) const {
        int n = size();
        // Min distance via Dijkstra
        vector<int> dist(n, numeric_limits<int>::max());
        priority_queue<pair<int, int>, vector<pair<int, int>>, greater<pair<int, int>>> pq;
        dist[start] = 0;
        pq.push({0, start});
        while (!pq.empty()) {
            auto [d, u] = pq.top();
            pq.pop();
            if (d > dist[u]) continue;
            for (const auto& e : adj[u]) {
                if (!e.blocked && dist[u] + e.distance < dist[e.to]) {
                    dist[e.to] = dist[u] + e.distance;
                    pq.push({dist[e.to], e.to});
                }
            }
        }
        // Min hops via BFS
        vector<int> hops(n, -1);
        queue<int> q;
        hops[start] = 0;
        q.push(start);
        while (!q.empty()) {
            int u = q.front();
            q.pop();
            for (const auto& e : adj[u]) {
                if (!e.blocked && hops[e.to] == -1) {
                    hops[e.to] = hops[u] + 1;
                    q.push(e.to);
                }
            }
        }
        return {dist[goal], hops[goal]};
    }

    SearchResult runBFS(int start, int goal) const {
        auto t0 = chrono::high_resolution_clock::now();
        SearchResult res;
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

            for (const auto& e : adj[u]) {
                if (!e.blocked && !visited[e.to]) {
                    visited[e.to] = true;
                    visitedCount++;
                    parent[e.to] = u;
                    q.push(e.to);
                }
            }
            res.peakMemoryNodes = max(res.peakMemoryNodes, q.size() + visitedCount);
        }

        auto t1 = chrono::high_resolution_clock::now();
        res.timeMicroseconds = chrono::duration<double, micro>(t1 - t0).count();

        if (res.goalReached) {
            res.path = reconstructPath(start, goal, parent);
            res.hops = static_cast<int>(res.path.size()) - 1;
            res.totalDistance = computePathDistance(res.path);
            auto [optDist, optHops] = getOptimalMetrics(start, goal);
            res.isOptimalHops = (res.hops == optHops);
            res.isOptimalDistance = (res.totalDistance == optDist);
            res.note = res.isOptimalDistance ? "Optimal in both hops & distance."
                                             : "Optimal in hops ONLY, missed shortest distance (" + to_string(optDist) + "m)!";
        } else {
            res.note = "Goal unreachable from start location.";
        }
        return res;
    }

    SearchResult runDFS(int start, int goal, int depthLimit = -1) const {
        auto t0 = chrono::high_resolution_clock::now();
        SearchResult res;
        res.algorithm = (depthLimit < 0)
                            ? "Depth-First Search (DFS)"
                            : "Depth-Limited DFS (Limit=" + to_string(depthLimit) + ")";
        res.type = "Uninformed (Blind)";

        int n = size();
        vector<bool> visited(n, false);
        vector<int> parent(n, -1);
        // Stack holds {node, depth, parentNode}
        stack<tuple<int, int, int>> st;
        st.push({start, 0, -1});
        size_t visitedCount = 0;

        while (!st.empty()) {
            auto [u, depth, p] = st.top();
            st.pop();

            if (visited[u]) continue;
            visited[u] = true;
            parent[u] = p;
            visitedCount++;
            res.nodesExpanded++;
            res.peakMemoryNodes = max(res.peakMemoryNodes, st.size() + visitedCount);

            if (u == goal) {
                res.goalReached = true;
                break;
            }

            if (depthLimit >= 0 && depth >= depthLimit) {
                continue; // Pruned due to depth limit -> may miss goal!
            }

            // Push in reverse order so first neighbor is explored first
            for (int i = static_cast<int>(adj[u].size()) - 1; i >= 0; --i) {
                const auto& e = adj[u][i];
                if (!e.blocked && !visited[e.to]) {
                    st.push({e.to, depth + 1, u});
                }
            }
            res.peakMemoryNodes = max(res.peakMemoryNodes, st.size() + visitedCount);
        }

        auto t1 = chrono::high_resolution_clock::now();
        res.timeMicroseconds = chrono::duration<double, micro>(t1 - t0).count();

        if (res.goalReached) {
            res.path = reconstructPath(start, goal, parent);
            res.hops = static_cast<int>(res.path.size()) - 1;
            res.totalDistance = computePathDistance(res.path);
            auto [optDist, optHops] = getOptimalMetrics(start, goal);
            res.isOptimalHops = (res.hops == optHops);
            res.isOptimalDistance = (res.totalDistance == optDist);
            res.note = res.isOptimalDistance ? "Reached shortest path by chance."
                                             : "Suboptimal detour! Optimal is " + to_string(optDist) + "m.";
        } else {
            res.note = (depthLimit >= 0) ? "MISSED GOAL due to depth limit (" + to_string(depthLimit) + ") or blocked path!"
                                         : "Goal unreachable from start location.";
        }
        return res;
    }

    SearchResult runGreedy(int start, int goal) const {
        auto t0 = chrono::high_resolution_clock::now();
        SearchResult res;
        res.algorithm = "Greedy Best-First Search";
        res.type = "Informed (Heuristic)";

        int n = size();
        vector<bool> visited(n, false);
        vector<int> parent(n, -1);

        // Min-heap by {h(n), node, parentNode}
        using GState = tuple<int, int, int>;
        priority_queue<GState, vector<GState>, greater<GState>> pq;
        pq.push({getHeuristic(start, goal), start, -1});
        size_t visitedCount = 0;

        while (!pq.empty()) {
            auto [h, u, p] = pq.top();
            pq.pop();

            if (visited[u]) continue;
            visited[u] = true;
            parent[u] = p;
            visitedCount++;
            res.nodesExpanded++;
            res.peakMemoryNodes = max(res.peakMemoryNodes, pq.size() + visitedCount);

            if (u == goal) {
                res.goalReached = true;
                break;
            }

            for (const auto& e : adj[u]) {
                if (!e.blocked && !visited[e.to]) {
                    pq.push({getHeuristic(e.to, goal), e.to, u});
                }
            }
            res.peakMemoryNodes = max(res.peakMemoryNodes, pq.size() + visitedCount);
        }

        auto t1 = chrono::high_resolution_clock::now();
        res.timeMicroseconds = chrono::duration<double, micro>(t1 - t0).count();

        if (res.goalReached) {
            res.path = reconstructPath(start, goal, parent);
            res.hops = static_cast<int>(res.path.size()) - 1;
            res.totalDistance = computePathDistance(res.path);
            auto [optDist, optHops] = getOptimalMetrics(start, goal);
            res.isOptimalHops = (res.hops == optHops);
            res.isOptimalDistance = (res.totalDistance == optDist);
            res.note = res.isOptimalDistance ? "Heuristic guided directly to optimal route."
                                             : "Greedy followed low h(n) to suboptimal route (" + to_string(optDist) + "m is optimal).";
        } else {
            res.note = "Goal unreachable from start location.";
        }
        return res;
    }

    SearchResult runAStar(int start, int goal) const {
        auto t0 = chrono::high_resolution_clock::now();
        SearchResult res;
        res.algorithm = "A* Search";
        res.type = "Informed (Heuristic)";

        int n = size();
        const int INF = numeric_limits<int>::max();
        vector<int> gScore(n, INF);
        vector<bool> closed(n, false);
        vector<int> parent(n, -1);

        // Min-heap: {f(n), g(n), node}
        using State = tuple<int, int, int>;
        priority_queue<State, vector<State>, greater<State>> pq;

        gScore[start] = 0;
        pq.push({getHeuristic(start, goal), 0, start});
        size_t closedCount = 0;

        while (!pq.empty()) {
            auto [f, g, u] = pq.top();
            pq.pop();

            if (closed[u]) continue;
            closed[u] = true;
            closedCount++;
            res.nodesExpanded++;
            res.peakMemoryNodes = max(res.peakMemoryNodes, pq.size() + closedCount);

            if (u == goal) {
                res.goalReached = true;
                break;
            }

            for (const auto& e : adj[u]) {
                if (e.blocked || closed[e.to]) continue;
                int tentativeG = g + e.distance;
                if (tentativeG < gScore[e.to]) {
                    gScore[e.to] = tentativeG;
                    parent[e.to] = u;
                    int fNew = tentativeG + getHeuristic(e.to, goal);
                    pq.push({fNew, tentativeG, e.to});
                }
            }
            res.peakMemoryNodes = max(res.peakMemoryNodes, pq.size() + closedCount);
        }

        auto t1 = chrono::high_resolution_clock::now();
        res.timeMicroseconds = chrono::duration<double, micro>(t1 - t0).count();

        if (res.goalReached) {
            res.path = reconstructPath(start, goal, parent);
            res.hops = static_cast<int>(res.path.size()) - 1;
            res.totalDistance = computePathDistance(res.path);
            auto [optDist, optHops] = getOptimalMetrics(start, goal);
            res.isOptimalHops = (res.hops == optHops);
            res.isOptimalDistance = (res.totalDistance == optDist);
            res.note = "Optimal shortest distance guaranteed using f(n) = g(n) + h(n).";
        } else {
            res.note = "Goal unreachable from start location.";
        }
        return res;
    }

    void printResult(const SearchResult& res) const {
        cout << "\n------------------------------------------------------------\n";
        cout << "Algorithm      : " << res.algorithm << " [" << res.type << "]\n";
        if (res.goalReached) {
            cout << "Goal Status    : [REACHED] ";
            if (res.isOptimalDistance)
                cout << "OPTIMAL ROUTE FOUND!\n";
            else
                cout << "SUBOPTIMAL (Reached goal, but missed shortest path!)\n";

            cout << "Route Taken    : ";
            for (size_t i = 0; i < res.path.size(); ++i) {
                cout << locations[res.path[i]];
                if (i + 1 < res.path.size()) cout << " -> ";
            }
            cout << "\n";
            cout << "Total Distance : " << res.totalDistance << " meters (" << res.hops << " hops)\n";
        } else {
            cout << "Goal Status    : [MISSED / NOT REACHED]\n";
            cout << "Route Taken    : None\n";
        }
        cout << "Nodes Expanded : " << res.nodesExpanded << "\n";
        cout << "Peak Memory    : " << res.peakMemoryNodes << " nodes\n";
        cout << "Execution Time : " << fixed << setprecision(2) << res.timeMicroseconds << " us\n";
        cout << "Analysis Note  : " << res.note << "\n";
        cout << "------------------------------------------------------------\n";
    }

    void compareAll(int start, int goal) const {
        vector<SearchResult> results = {
            runBFS(start, goal),
            runDFS(start, goal),
            runGreedy(start, goal),
            runAStar(start, goal)
        };

        cout << "\n====================== ALGORITHM COMPARISON ======================\n";
        cout << "Route Query: " << locations[start] << "  --->  " << locations[goal] << "\n\n";
        cout << left << setw(27) << "Algorithm"
             << setw(14) << "Goal Status"
             << setw(10) << "Dist(m)"
             << setw(7) << "Hops"
             << setw(10) << "Expanded"
             << setw(9) << "Optimal?"
             << "Time(us)\n";
        cout << string(86, '-') << "\n";

        for (const auto& r : results) {
            string status = r.goalReached ? "REACHED" : "MISSED";
            string distStr = r.goalReached ? to_string(r.totalDistance) : "-";
            string hopsStr = r.goalReached ? to_string(r.hops) : "-";
            string optStr = !r.goalReached ? "No" : (r.isOptimalDistance ? "YES" : "No");
            cout << left << setw(27) << r.algorithm
                 << setw(14) << status
                 << setw(10) << distStr
                 << setw(7) << hopsStr
                 << setw(10) << r.nodesExpanded
                 << setw(9) << optStr
                 << fixed << setprecision(2) << r.timeMicroseconds << "\n";
        }
        cout << string(86, '-') << "\n";

        cout << "\nDetailed Routes:\n";
        for (const auto& r : results) {
            cout << " * " << r.algorithm << ": ";
            if (!r.goalReached) {
                cout << "[GOAL MISSED] " << r.note << "\n";
            } else {
                for (size_t i = 0; i < r.path.size(); ++i) {
                    cout << locations[r.path[i]] << (i + 1 < r.path.size() ? " -> " : "");
                }
                cout << " (" << r.totalDistance << "m)\n";
            }
        }
        cout << "==================================================================\n";
    }

    void showBestAlgorithmAdvisor() const {
        cout << "\n=========== WHICH ALGORITHM IS BETTER FOR PROBLEM 1? ===========\n";
        cout << "1. BEST OVERALL FOR REAL CAMPUS NAVIGATION -> A* SEARCH\n";
        cout << "   - Why: Campus paths have different distances (100m to 400m).\n";
        cout << "   - A* combines actual distance g(n) + estimated distance h(n),\n";
        cout << "     guaranteeing the true shortest route (Hostel -> Cafeteria ->\n";
        cout << "     Academic Block -> Library = 370m) with minimal node expansions.\n\n";
        cout << "2. BEST IF ALL PATHS HAVE EQUAL LENGTH (UNWEIGHTED) -> BFS\n";
        cout << "   - Why: BFS guarantees fewest hops (2 hops: Hostel -> Sports\n";
        cout << "     Complex -> Library), but fails to minimize distance (700m!).\n\n";
        cout << "3. WHY NOT DFS?\n";
        cout << "   - DFS uses low memory, but takes suboptimal detours and can\n";
        cout << "     miss the goal if depth-limited or trapped without cycle checks.\n\n";
        cout << "4. WHY NOT GREEDY BEST-FIRST?\n";
        cout << "   - Greedy is fast, but ignores path cost g(n) so it is NOT\n";
        cout << "     guaranteed to find the shortest path in general campus maps.\n";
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
    CampusGraph campus;
    int startNode = 0; // Hostel
    int goalNode = 5;  // Library

    while (true) {
        cout << "\n==========================================================\n";
        cout << "  PROBLEM 1: SMART CAMPUS NAVIGATION SYSTEM (MENU)\n";
        cout << "==========================================================\n";
        cout << "Active Route: [" << startNode << "] " << campus.getName(startNode)
             << "  -->  [" << goalNode << "] " << campus.getName(goalNode) << "\n";
        cout << "----------------------------------------------------------\n";
        cout << "1. Display Campus Graph & Heuristic Values\n";
        cout << "2. Run BFS (Uninformed Search)\n";
        cout << "3. Run DFS (Uninformed Search)\n";
        cout << "4. Run Greedy Best-First Search (Informed Search)\n";
        cout << "5. Run A* Search (Informed Search)\n";
        cout << "6. Compare All 4 Algorithms (Goal & Optimality Check)\n";
        cout << "7. Which Algorithm is Better? (Advisor & Analysis)\n";
        cout << "8. Test 'Goal Missed' / Custom Start-Goal / Block Path\n";
        cout << "0. Exit\n";
        cout << "----------------------------------------------------------\n";

        int choice = readInt("Enter your choice (0-8): ", 0, 8);

        if (choice == 0) {
            cout << "Exiting Smart Campus Navigation System. Goodbye!\n";
            break;
        } else if (choice == 1) {
            campus.displayMap(startNode, goalNode);
        } else if (choice == 2) {
            campus.printResult(campus.runBFS(startNode, goalNode));
        } else if (choice == 3) {
            campus.printResult(campus.runDFS(startNode, goalNode));
        } else if (choice == 4) {
            campus.printResult(campus.runGreedy(startNode, goalNode));
        } else if (choice == 5) {
            campus.printResult(campus.runAStar(startNode, goalNode));
        } else if (choice == 6) {
            campus.compareAll(startNode, goalNode);
        } else if (choice == 7) {
            campus.showBestAlgorithmAdvisor();
        } else if (choice == 8) {
            cout << "\n--- TEST SCENARIOS (REACHED vs MISSED GOAL) ---\n";
            cout << "1. Change Start & Goal Locations (Select [6] Research Annex to test MISSED GOAL)\n";
            cout << "2. Run Depth-Limited DFS (Limit = 2 hops -> misses 3-hop optimal goal if direct path blocked)\n";
            cout << "3. Block / Unblock a Campus Walkway\n";
            cout << "4. Reset Default (Hostel -> Library, All Paths Open)\n";
            int sub = readInt("Select test option (1-4): ", 1, 4);
            if (sub == 1) {
                campus.displayMap(startNode, goalNode);
                startNode = readInt("Enter Start Location ID (0-" + to_string(campus.size() - 1) + "): ", 0, campus.size() - 1);
                goalNode = readInt("Enter Goal Location ID (0-" + to_string(campus.size() - 1) + "): ", 0, campus.size() - 1);
                cout << "Updated query to: " << campus.getName(startNode) << " -> " << campus.getName(goalNode) << "\n";
            } else if (sub == 2) {
                int lim = readInt("Enter depth limit (e.g., 1 or 2): ", 0, 10);
                campus.printResult(campus.runDFS(startNode, goalNode, lim));
            } else if (sub == 3) {
                campus.displayMap(startNode, goalNode);
                int u = readInt("Enter first location ID: ", 0, campus.size() - 1);
                int v = readInt("Enter second location ID: ", 0, campus.size() - 1);
                campus.toggleBlockEdge(u, v);
            } else if (sub == 4) {
                startNode = 0;
                goalNode = 5;
                campus.resetAllBlocks();
            }
        }
    }
    return 0;
}
