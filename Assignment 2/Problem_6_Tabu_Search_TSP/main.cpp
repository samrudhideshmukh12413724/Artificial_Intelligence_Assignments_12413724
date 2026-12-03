#include <algorithm>
#include <chrono>
#include <deque>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>
#include <vector>
using namespace std;

class TSPSolver {
    vector<string> cities = {"Pune", "Mumbai", "Nashik", "Shirdi", "Satara", "Kolhapur"};
    // Symmetric distance matrix (km) with a genuine local-optimum trap for Hill Climbing
    vector<vector<int>> dist = {
        {  0, 377, 107,  62, 190, 175}, // Pune
        {377,   0, 164, 121, 102, 396}, // Mumbai
        {107, 164,   0, 329,  94, 352}, // Nashik
        { 62, 121, 329,   0, 266,  66}, // Shirdi
        {190, 102,  94, 266,   0,  65}, // Satara
        {175, 396, 352,  66,  65,   0}  // Kolhapur
    };
    vector<int> initTour = {0, 1, 2, 3, 4, 5}; // Starts at 1376 km; HC stalls at 681 km, Tabu finds 566 km!
    int optCost = 0;
    vector<int> optTour;

public:
    TSPSolver() {
        // Compute exact global optimum over (6-1)! = 120 tours for verification
        vector<int> p = {0, 1, 2, 3, 4, 5};
        optCost = INT_MAX;
        do {
            int c = tourCost(p);
            if (c < optCost) { optCost = c; optTour = p; }
        } while (next_permutation(p.begin() + 1, p.end()));
    }

    int tourCost(const vector<int>& t) const {
        int sum = 0;
        for (size_t i = 0; i < t.size(); ++i)
            sum += dist[t[i]][t[(i + 1) % t.size()]];
        return sum;
    }

    void printTour(const vector<int>& t) const {
        for (int idx : t) cout << cities[idx] << " -> ";
        cout << cities[t[0]];
    }

    void showProblem() const {
        cout << "\n=== 6-CITY TSP DISTANCE MATRIX (km) ===\n";
        cout << left << setw(11) << "City";
        for (const auto& c : cities) cout << setw(9) << c;
        cout << "\n" << string(65, '-') << "\n";
        for (int i = 0; i < 6; ++i) {
            cout << left << setw(11) << cities[i];
            for (int j = 0; j < 6; ++j) cout << setw(9) << dist[i][j];
            cout << "\n";
        }
        cout << "Initial Tour : "; printTour(initTour); cout << " (" << tourCost(initTour) << " km)\n";
        cout << "Global Opt.  : "; printTour(optTour); cout << " (" << optCost << " km)\n";
    }

    pair<vector<int>, int> runHillClimbing(bool verbose = true) const {
        auto t0 = chrono::high_resolution_clock::now();
        vector<int> cur = initTour;
        int curCost = tourCost(cur), iters = 0;
        if (verbose) cout << "\n--- Steepest-Ascent Hill Climbing ---\nIter 0: " << curCost << " km\n";
        while (true) {
            int bestCost = curCost, bi = -1, bj = -1;
            for (int i = 1; i < 6; ++i)
                for (int j = i + 1; j < 6; ++j) {
                    vector<int> nxt = cur;
                    swap(nxt[i], nxt[j]);
                    int nc = tourCost(nxt);
                    if (nc < bestCost) { bestCost = nc; bi = i; bj = j; }
                }
            if (bi == -1) break; // Stuck at local optimum!
            swap(cur[bi], cur[bj]);
            curCost = bestCost;
            iters++;
            if (verbose) {
                cout << "Iter " << iters << " (swap " << cities[cur[bi]] << "," << cities[cur[bj]] << "): " << curCost << " km\n";
            }
        }
        auto t1 = chrono::high_resolution_clock::now();
        double us = chrono::duration<double, micro>(t1 - t0).count();
        if (verbose) {
            cout << "Final Tour  : "; printTour(cur); cout << " (" << curCost << " km)\n";
            cout << "Goal Status : " << (curCost == optCost ? "OPTIMAL REACHED!" : "MISSED OPTIMAL (Stuck at Local Optimum!)") << "\n";
            cout << "Time        : " << fixed << setprecision(2) << us << " us\n";
        }
        return {cur, curCost};
    }

    pair<vector<int>, int> runTabuSearch(int tenure = 3, int maxIter = 12, bool verbose = true) const {
        auto t0 = chrono::high_resolution_clock::now();
        vector<int> cur = initTour, best = initTour;
        int curCost = tourCost(cur), bestCost = curCost;
        deque<pair<int, int>> tabu; // stores forbidden city-id pairs {u, v}

        auto isTabu = [&](int u, int v) {
            if (u > v) swap(u, v);
            for (auto& p : tabu) if (p.first == u && p.second == v) return true;
            return false;
        };

        if (verbose) cout << "\n--- Tabu Search (Tenure=" << tenure << ", MaxIter=" << maxIter << ") ---\n";
        for (int it = 1; it <= maxIter; ++it) {
            int candCost = INT_MAX, bi = -1, bj = -1;
            bool aspiration = false;
            for (int i = 1; i < 6; ++i)
                for (int j = i + 1; j < 6; ++j) {
                    vector<int> nxt = cur;
                    swap(nxt[i], nxt[j]);
                    int nc = tourCost(nxt);
                    int u = min(cur[i], cur[j]), v = max(cur[i], cur[j]);
                    bool tab = isTabu(u, v);
                    // Aspiration criterion: allow tabu move if it beats global bestCost!
                    if ((!tab || nc < bestCost) && nc < candCost) {
                        candCost = nc; bi = i; bj = j; aspiration = tab;
                    }
                }
            if (bi == -1) break;
            int u = min(cur[bi], cur[bj]), v = max(cur[bi], cur[bj]);
            swap(cur[bi], cur[bj]);
            curCost = candCost;
            tabu.push_back({u, v});
            if ((int)tabu.size() > tenure) tabu.pop_front();
            if (curCost < bestCost) { bestCost = curCost; best = cur; }

            if (verbose) {
                cout << "Iter " << setw(2) << it << " | Move: (" << cities[u] << "," << cities[v] << ")"
                     << (aspiration ? "[ASP] " : "      ")
                     << "| Cur=" << curCost << " Best=" << bestCost << " | Tabu={";
                for (size_t k = 0; k < tabu.size(); ++k)
                    cout << "(" << cities[tabu[k].first].substr(0, 3) << "-" << cities[tabu[k].second].substr(0, 3) << ")"
                         << (k + 1 < tabu.size() ? "," : "");
                cout << "}\n";
            }
        }
        auto t1 = chrono::high_resolution_clock::now();
        double us = chrono::duration<double, micro>(t1 - t0).count();
        if (verbose) {
            cout << "Best Tour   : "; printTour(best); cout << " (" << bestCost << " km)\n";
            cout << "Goal Status : " << (bestCost == optCost ? "OPTIMAL REACHED!" : "SUBOPTIMAL (Budget exhausted)") << "\n";
            cout << "Time        : " << fixed << setprecision(2) << us << " us\n";
        }
        return {best, bestCost};
    }

    void compare() const {
        auto [hcTour, hcCost] = runHillClimbing(false);
        auto [tbTour, tbCost] = runTabuSearch(3, 12, false);
        cout << "\n================ TSP COMPARISON (6 CITIES) ================\n";
        cout << left << setw(22) << "Algorithm" << setw(12) << "Best Cost" << setw(14) << "Global Opt" << "Goal Status\n";
        cout << string(68, '-') << "\n";
        cout << left << setw(22) << "Hill Climbing" << setw(12) << hcCost << setw(14) << optCost
             << (hcCost == optCost ? "REACHED OPTIMAL" : "MISSED (Local Opt)") << "\n";
        cout << left << setw(22) << "Tabu Search (T=3)" << setw(12) << tbCost << setw(14) << optCost
             << (tbCost == optCost ? "REACHED OPTIMAL" : "MISSED") << "\n";
        cout << "-----------------------------------------------------------\n";
        cout << "VERDICT: Tabu Search is BETTER! Unlike Hill Climbing (which stops at\n"
             << "any local optimum), Tabu Search accepts non-improving moves and uses\n"
             << "short-term memory (tabu list + aspiration) to prevent cycling.\n";
    }
};

int main() {
    TSPSolver tsp;
    while (true) {
        cout << "\n=== PROBLEM 6: TABU SEARCH 6-CITY TSP (MENU) ===\n"
             << "1. Display Distance Matrix & Initial/Optimal Tour\n"
             << "2. Run Hill Climbing (Baseline)\n"
             << "3. Run Tabu Search (Tenure=3, MaxIter=12)\n"
             << "4. Compare Tabu vs Hill Climbing & Which is Better\n"
             << "5. Test Custom Tabu Tenure / Small Budget (Goal Missed Test)\n0. Exit\nChoice: ";
        int ch;
        if (!(cin >> ch)) { cin.clear(); cin.ignore(10000, '\n'); continue; }
        if (ch == 0) break;
        if (ch == 1) tsp.showProblem();
        else if (ch == 2) tsp.runHillClimbing(true);
        else if (ch == 3) tsp.runTabuSearch(3, 12, true);
        else if (ch == 4) tsp.compare();
        else if (ch == 5) {
            int ten, it;
            cout << "Enter Tabu Tenure (e.g. 2) and Max Iterations (e.g. 2 for Goal Missed): ";
            if (cin >> ten >> it) tsp.runTabuSearch(ten, it, true);
            else { cin.clear(); cin.ignore(10000, '\n'); }
        }
    }
    return 0;
}
