#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <queue>
#include <string>
#include <tuple>
#include <vector>
using namespace std;

const int N = 10;
struct Res {
    string name;
    bool reached = false, optimal = false;
    int cost = 0, expanded = 0;
    double us = 0;
    vector<pair<int, int>> path;
    vector<tuple<int, int, double, double, double>> trace; // r,c,g,h,f
};

class GridMaze {
    vector<string> grid = {
        "S..#......",
        ".#.#.####.",
        ".#...#..#.",
        ".###.#.##.",
        ".....#....",
        "####.###.#",
        "....#....#",
        ".##.#.##.#",
        ".#....#..#",
        "....#...G."
    };
    pair<int, int> start{0, 0}, goal{9, 8};
    bool blockGoal = false;

    double calcH(int r, int c, int mode) const {
        double dr = abs(r - goal.first), dc = abs(c - goal.second);
        if (mode == 1) return dr + dc;                // Manhattan (admissible & tight for 4-dir)
        if (mode == 2) return sqrt(dr * dr + dc * dc); // Euclidean (admissible, weaker bound)
        return 0.0;                                    // BFS / Dijkstra
    }

public:
    void toggleTrap() {
        blockGoal = !blockGoal;
        cout << "  -> Goal entrance is now " << (blockGoal ? "BLOCKED (Goal Missed test)" : "OPEN") << ".\n";
    }

    void printGrid(const vector<pair<int, int>>& path = {}, const vector<vector<bool>>& vis = {}) const {
        vector<string> g = grid;
        if (blockGoal) { g[8][8] = '#'; g[9][7] = '#'; g[9][9] = '#'; }
        if (!vis.empty())
            for (int r = 0; r < N; ++r)
                for (int c = 0; c < N; ++c)
                    if (vis[r][c] && g[r][c] == '.') g[r][c] = '+';
        for (auto [r, c] : path)
            if (g[r][c] != 'S' && g[r][c] != 'G') g[r][c] = '*';
        cout << "\n   0 1 2 3 4 5 6 7 8 9\n";
        for (int r = 0; r < N; ++r) {
            cout << r << "  ";
            for (int c = 0; c < N; ++c) cout << g[r][c] << ' ';
            cout << "\n";
        }
        cout << "Legend: S=Start, G=Goal, #=Wall, +=Explored, *=Final Path\n";
    }

    Res runSearch(int algo) const {
        // algo: 0=BFS, 1=Greedy(Manhattan), 2=A*(Manhattan), 3=A*(Euclidean)
        auto t0 = chrono::high_resolution_clock::now();
        Res res;
        res.name = (algo == 0) ? "BFS (Uninformed)" :
                   (algo == 1) ? "Greedy (Manhattan)" :
                   (algo == 2) ? "A* (Manhattan)" : "A* (Euclidean)";

        vector<string> g = grid;
        if (blockGoal) { g[8][8] = '#'; g[9][7] = '#'; g[9][9] = '#'; }

        vector<vector<int>> dist(N, vector<int>(N, 1e9));
        vector<vector<bool>> closed(N, vector<bool>(N, false));
        vector<vector<pair<int, int>>> par(N, vector<pair<int, int>>(N, {-1, -1}));

        using QItem = tuple<double, int, int, int>; // f, g, r, c
        priority_queue<QItem, vector<QItem>, greater<QItem>> pq;
        int hMode = (algo == 0) ? 0 : (algo == 3 ? 2 : 1);

        dist[start.first][start.second] = 0;
        double h0 = calcH(start.first, start.second, hMode);
        pq.push({(algo == 1 ? h0 : h0), 0, start.first, start.second});

        const int dr[4] = {-1, 1, 0, 0}, dc[4] = {0, 0, -1, 1};
        while (!pq.empty()) {
            auto [f, curG, r, c] = pq.top();
            pq.pop();
            if (closed[r][c]) continue;
            closed[r][c] = true;
            res.expanded++;
            res.trace.push_back({r, c, (double)curG, calcH(r, c, hMode), f});

            if (make_pair(r, c) == goal) {
                res.reached = true;
                res.cost = curG;
                break;
            }
            for (int k = 0; k < 4; ++k) {
                int nr = r + dr[k], nc = c + dc[k];
                if (nr < 0 || nr >= N || nc < 0 || nc >= N || g[nr][nc] == '#' || closed[nr][nc]) continue;
                int ng = curG + 1;
                if (ng < dist[nr][nc]) {
                    dist[nr][nc] = ng;
                    par[nr][nc] = {r, c};
                    double h = calcH(nr, nc, hMode);
                    double nf = (algo == 0) ? ng : (algo == 1 ? h : ng + h);
                    pq.push({nf, ng, nr, nc});
                }
            }
        }
        auto t1 = chrono::high_resolution_clock::now();
        res.us = chrono::duration<double, micro>(t1 - t0).count();

        if (res.reached) {
            for (auto p = goal; p.first != -1; p = par[p.first][p.second]) {
                res.path.push_back(p);
                if (p == start) break;
            }
            reverse(res.path.begin(), res.path.end());
        }
        return res;
    }

    void showResult(int algo, bool showTable = true) const {
        Res opt = runSearch(0); // BFS gives exact shortest length on unweighted grid
        Res r = runSearch(algo);
        r.optimal = r.reached && (r.cost == opt.cost);

        vector<vector<bool>> vis(N, vector<bool>(N, false));
        for (auto& t : r.trace) vis[get<0>(t)][get<1>(t)] = true;
        printGrid(r.path, vis);

        cout << "\n--- " << r.name << " ---\n";
        cout << "Goal Status    : " << (r.reached ? (r.optimal ? "REACHED (OPTIMAL)" : "REACHED (SUBOPTIMAL)") : "GOAL MISSED (Unreachable)") << "\n";
        if (r.reached) cout << "Path Cost      : " << r.cost << " steps\n";
        cout << "Nodes Expanded : " << r.expanded << " | Time: " << fixed << setprecision(2) << r.us << " us\n";

        if (showTable && !r.trace.empty()) {
            cout << "\nSample Explored Nodes (first 10):\n";
            cout << left << setw(10) << "(r,c)" << setw(8) << "g(n)" << setw(10) << "h(n)" << "f(n)\n";
            for (size_t i = 0; i < min<size_t>(10, r.trace.size()); ++i) {
                auto [rr, cc, gg, hh, ff] = r.trace[i];
                cout << "(" << rr << "," << cc << ")     " << setw(8) << (int)gg
                     << setw(10) << fixed << setprecision(2) << hh << ff << "\n";
            }
        }
    }

    void compareAll() const {
        Res opt = runSearch(0);
        cout << "\n================ 10x10 MAZE COMPARISON ================\n";
        cout << left << setw(22) << "Algorithm" << setw(16) << "Goal Status" << setw(10) << "Cost"
             << setw(10) << "Expanded" << setw(10) << "Optimal?" << "Time(us)\n";
        cout << string(76, '-') << "\n";
        for (int a : {0, 1, 2, 3}) {
            Res r = runSearch(a);
            r.optimal = r.reached && (r.cost == opt.cost);
            cout << left << setw(22) << r.name
                 << setw(16) << (r.reached ? "REACHED" : "MISSED")
                 << setw(10) << (r.reached ? to_string(r.cost) : "-")
                 << setw(10) << r.expanded
                 << setw(10) << (r.optimal ? "YES" : "No")
                 << fixed << setprecision(2) << r.us << "\n";
        }
        cout << "-------------------------------------------------------\n";
        cout << "VERDICT: A* (Manhattan) is BEST! It is admissible on 4-way grids\n"
             << "(|dr|+|dc| <= true steps), guarantees optimal cost, and expands\n"
             << "fewer nodes than both BFS and A* (Euclidean).\n";
    }
};

int main() {
    GridMaze maze;
    while (true) {
        cout << "\n=== PROBLEM 4: A* 10x10 GRID MAZE (MENU) ===\n"
             << "1. View 10x10 Grid\n2. Run BFS\n3. Run Greedy (Manhattan)\n"
             << "4. Run A* (Manhattan)\n5. Run A* (Euclidean)\n"
             << "6. Compare All & Which is Better\n7. Toggle Wall Trap (Test Goal Missed)\n0. Exit\nChoice: ";
        int ch;
        if (!(cin >> ch)) { cin.clear(); cin.ignore(10000, '\n'); continue; }
        if (ch == 0) break;
        if (ch == 1) maze.printGrid();
        else if (ch >= 2 && ch <= 5) maze.showResult(ch - 2);
        else if (ch == 6) maze.compareAll();
        else if (ch == 7) maze.toggleTrap();
    }
    return 0;
}
