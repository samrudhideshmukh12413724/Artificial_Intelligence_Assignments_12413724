#include <algorithm>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>
using namespace std;

struct CSPStats {
    string method;
    bool solved = false;
    int assignments = 0;
    int backtracks = 0;
    double us = 0;
    vector<int> sol;
};

class MapColoringCSP {
    vector<string> regions = {"North", "South", "East", "Central", "Coastal", "Highland", "West"};
    vector<vector<int>> adj = {
        {3, 6},       // 0 North
        {4, 6},       // 1 South
        {5},          // 2 East
        {0, 4, 5, 6}, // 3 Central
        {1, 3, 5},    // 4 Coastal
        {2, 3, 4},    // 5 Highland
        {0, 1, 3}     // 6 West
    };
    vector<string> colors = {"Red", "Green", "Blue", "Yellow"};
    int numColors = 3; // 3-colorable! Set to 2 for UNSAT (Goal Missed) test.

    bool isConsistent(int var, int col, const vector<int>& assign) const {
        for (int nb : adj[var])
            if (assign[nb] == col) return false;
        return true;
    }

    int pickVar(const vector<int>& assign, const vector<vector<bool>>& dom, bool useMRV) const {
        if (!useMRV) {
            for (int i = 0; i < (int)regions.size(); ++i)
                if (assign[i] == -1) return i;
            return -1;
        }
        int best = -1, bestDom = 1e9;
        for (int i = 0; i < (int)regions.size(); ++i) {
            if (assign[i] != -1) continue;
            int cnt = count(dom[i].begin(), dom[i].begin() + numColors, true);
            if (cnt < bestDom) { bestDom = cnt; best = i; }
        }
        return best;
    }

    bool backtrack(vector<int>& assign, vector<vector<bool>>& dom, bool useFC, bool useMRV, CSPStats& st) const {
        int var = pickVar(assign, dom, useMRV);
        if (var == -1) return true; // All assigned!

        for (int c = 0; c < numColors; ++c) {
            if (useFC && !dom[var][c]) continue;
            if (!isConsistent(var, c, assign)) continue;

            assign[var] = c;
            st.assignments++;

            vector<vector<bool>> savedDom;
            bool ok = true;
            if (useFC) {
                savedDom = dom;
                for (int nb : adj[var]) {
                    if (assign[nb] == -1 && dom[nb][c]) {
                        dom[nb][c] = false;
                        int rem = count(dom[nb].begin(), dom[nb].begin() + numColors, true);
                        if (rem == 0) { ok = false; break; } // Domain wipeout detected early!
                    }
                }
            }
            if (ok && backtrack(assign, dom, useFC, useMRV, st)) return true;

            if (useFC) dom = savedDom;
            assign[var] = -1;
            st.backtracks++;
        }
        return false;
    }

public:
    void setNumColors(int k) {
        numColors = k;
        cout << "  -> Domain size set to " << k << " color(s)"
             << (k <= 2 ? " (Odd triangle present -> UNSATISFIABLE / Goal Missed test!)" : " (Satisfiable)") << ".\n";
    }

    void showFormulation() const {
        cout << "\n=== CSP FORMULATION: 7-REGION MAP COLORING ===\n";
        cout << "Variables (X): ";
        for (size_t i = 0; i < regions.size(); ++i) cout << regions[i] << (i + 1 < regions.size() ? ", " : "\n");
        cout << "Domain (D)   : {";
        for (int i = 0; i < numColors; ++i) cout << colors[i] << (i + 1 < numColors ? ", " : "}\n");
        cout << "Constraints  : Adjacent regions must have different colors (X_i != X_j)\n";
        cout << "\nConstraint Graph Adjacency:\n";
        for (size_t i = 0; i < regions.size(); ++i) {
            cout << "  " << left << setw(10) << regions[i] << " -> ";
            for (size_t j = 0; j < adj[i].size(); ++j)
                cout << regions[adj[i][j]] << (j + 1 < adj[i].size() ? ", " : "");
            cout << "\n";
        }
    }

    CSPStats run(bool useFC, bool useMRV) const {
        auto t0 = chrono::high_resolution_clock::now();
        CSPStats st;
        st.method = (!useFC && !useMRV) ? "Plain Backtracking" :
                    (useFC && !useMRV)  ? "Backtracking + FC" :
                                          "Backtracking + FC + MRV";
        int n = (int)regions.size();
        vector<int> assign(n, -1);
        vector<vector<bool>> dom(n, vector<bool>(4, true));
        st.solved = backtrack(assign, dom, useFC, useMRV, st);
        st.sol = assign;
        auto t1 = chrono::high_resolution_clock::now();
        st.us = chrono::duration<double, micro>(t1 - t0).count();
        return st;
    }

    void printStats(const CSPStats& st) const {
        cout << "\n--- " << st.method << " ---\n";
        cout << "Goal Status : " << (st.solved ? "SOLUTION FOUND (All constraints satisfied)" : "GOAL MISSED (No valid coloring exists!)") << "\n";
        cout << "Assignments : " << st.assignments << " | Backtracks: " << st.backtracks
             << " | Time: " << fixed << setprecision(2) << st.us << " us\n";
        if (st.solved) {
            cout << "Coloring    : ";
            for (size_t i = 0; i < regions.size(); ++i)
                cout << regions[i] << "=" << colors[st.sol[i]] << (i + 1 < regions.size() ? ", " : "\n");
        }
    }

    void compareAll() const {
        vector<CSPStats> list = {run(false, false), run(true, false), run(true, true)};
        cout << "\n================ CSP SOLVER COMPARISON ================\n";
        cout << left << setw(25) << "Method" << setw(14) << "Goal Status" << setw(13) << "Assignments"
             << setw(12) << "Backtracks" << "Time(us)\n";
        cout << string(72, '-') << "\n";
        for (const auto& s : list) {
            cout << left << setw(25) << s.method
                 << setw(14) << (s.solved ? "SOLVED" : "MISSED")
                 << setw(13) << s.assignments
                 << setw(12) << s.backtracks
                 << fixed << setprecision(2) << s.us << "\n";
        }
        cout << "-------------------------------------------------------\n";
        cout << "VERDICT: Backtracking + Forward Checking + MRV is BEST!\n"
             << "Forward Checking prunes dead-end domains early, and MRV (fail-first)\n"
             << "picks the most constrained region first, minimizing backtracks.\n";
    }
};

int main() {
    MapColoringCSP csp;
    while (true) {
        cout << "\n=== PROBLEM 7: CSP MAP COLORING (MENU) ===\n"
             << "1. Display CSP Formulation & Constraint Graph\n"
             << "2. Run Plain Backtracking\n"
             << "3. Run Backtracking + Forward Checking\n"
             << "4. Run Backtracking + Forward Checking + MRV\n"
             << "5. Compare All 3 & Which is Better\n"
             << "6. Toggle Colors (3 Colors SAT vs 2 Colors UNSAT -> Goal Missed Test)\n0. Exit\nChoice: ";
        int ch;
        if (!(cin >> ch)) { cin.clear(); cin.ignore(10000, '\n'); continue; }
        if (ch == 0) break;
        if (ch == 1) csp.showFormulation();
        else if (ch == 2) csp.printStats(csp.run(false, false));
        else if (ch == 3) csp.printStats(csp.run(true, false));
        else if (ch == 4) csp.printStats(csp.run(true, true));
        else if (ch == 5) csp.compareAll();
        else if (ch == 6) {
            int k;
            cout << "Enter number of colors (2 for UNSAT/Missed, 3 for SAT): ";
            if (cin >> k && (k >= 2 && k <= 4)) csp.setNumColors(k);
            else { cin.clear(); cin.ignore(10000, '\n'); }
        }
    }
    return 0;
}
