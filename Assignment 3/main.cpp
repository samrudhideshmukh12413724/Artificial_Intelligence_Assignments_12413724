#include <algorithm>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>
using namespace std;

struct CSPResult {
    string method;
    bool solved = false;
    int assignments = 0;
    int backtracks = 0;
    double us = 0.0;
    vector<int> sol;
};

class FourRegionCSP {
    vector<string> vars = {"A", "B", "C", "D"};
    vector<string> colors = {"Red", "Green", "Blue"};
    // Constraints: A!=B, A!=C, B!=C, B!=D, C!=D
    vector<vector<int>> adj = {
        {1, 2},    // A -> B, C
        {0, 2, 3}, // B -> A, C, D
        {0, 1, 3}, // C -> A, B, D
        {1, 2}     // D -> B, C
    };
    int numColors = 3;
    bool extraEdgeAD = false; // Adding A!=D creates K4 clique -> impossible with 3 colors!

    bool isConsistent(int var, int col, const vector<int>& assign) const {
        for (int nb : adj[var])
            if (assign[nb] == col) return false;
        if (extraEdgeAD && ((var == 0 && assign[3] == col) || (var == 3 && assign[0] == col)))
            return false;
        return true;
    }

    int pickVar(const vector<int>& assign, const vector<vector<bool>>& dom, bool useMRV) const {
        if (!useMRV) {
            for (int i = 0; i < 4; ++i)
                if (assign[i] == -1) return i;
            return -1;
        }
        int best = -1, bestCnt = 1e9;
        for (int i = 0; i < 4; ++i) {
            if (assign[i] != -1) continue;
            int cnt = count(dom[i].begin(), dom[i].begin() + numColors, true);
            if (cnt < bestCnt) { bestCnt = cnt; best = i; }
        }
        return best;
    }

    bool backtrack(vector<int>& assign, vector<vector<bool>>& dom, bool useFC, bool useMRV,
                   CSPResult& res, bool trace) const {
        int var = pickVar(assign, dom, useMRV);
        if (var == -1) return true; // All 4 regions colored

        for (int c = 0; c < numColors; ++c) {
            if (useFC && !dom[var][c]) continue;
            if (!isConsistent(var, c, assign)) continue;

            assign[var] = c;
            res.assignments++;
            if (trace) cout << "  Assign " << vars[var] << " = " << colors[c] << "\n";

            auto saved = dom;
            bool ok = true;
            if (useFC) {
                for (int nb : adj[var]) {
                    if (assign[nb] == -1 && dom[nb][c]) {
                        dom[nb][c] = false;
                        if (count(dom[nb].begin(), dom[nb].begin() + numColors, true) == 0) {
                            ok = false;
                            if (trace) cout << "    [FC Wipeout] " << vars[nb] << " has 0 colors left!\n";
                            break;
                        }
                    }
                }
                if (ok && extraEdgeAD && (var == 0 || var == 3)) {
                    int other = (var == 0 ? 3 : 0);
                    if (assign[other] == -1 && dom[other][c]) {
                        dom[other][c] = false;
                        if (count(dom[other].begin(), dom[other].begin() + numColors, true) == 0) ok = false;
                    }
                }
            }
            if (ok && backtrack(assign, dom, useFC, useMRV, res, trace)) return true;

            if (trace) cout << "  [Backtrack] Undo " << vars[var] << " = " << colors[c] << "\n";
            dom = saved;
            assign[var] = -1;
            res.backtracks++;
        }
        return false;
    }

public:
    void showFormulation() const {
        cout << "\n=== CSP FORMULATION (4-REGION MAP COLORING) ===\n";
        cout << "Variables (X)  : A, B, C, D\n";
        cout << "Domains (D)    : {";
        for (int i = 0; i < numColors; ++i) cout << colors[i] << (i + 1 < numColors ? ", " : "}\n");
        cout << "Constraints    : A != B, A != C, B != C, B != D, C != D"
             << (extraEdgeAD ? ", A != D (K4 Clique!)" : "") << "\n";
        cout << "Adjacency List :\n";
        for (int i = 0; i < 4; ++i) {
            cout << "  " << vars[i] << " -> ";
            for (size_t j = 0; j < adj[i].size(); ++j)
                cout << vars[adj[i][j]] << (j + 1 < adj[i].size() ? ", " : "");
            if (extraEdgeAD && (i == 0 || i == 3)) cout << ", " << (i == 0 ? "D" : "A");
            cout << "\n";
        }
    }

    CSPResult solve(bool useFC, bool useMRV, bool trace = false) const {
        auto t0 = chrono::high_resolution_clock::now();
        CSPResult res;
        res.method = (!useFC && !useMRV) ? "Plain Backtracking" :
                     (useFC && !useMRV)  ? "Backtracking + FC" :
                                           "Backtracking + FC + MRV";
        if (trace) cout << "\n--- Running " << res.method << " ---\n";
        vector<int> assign(4, -1);
        vector<vector<bool>> dom(4, vector<bool>(3, true));
        res.solved = backtrack(assign, dom, useFC, useMRV, res, trace);
        res.sol = assign;
        res.us = chrono::duration<double, micro>(chrono::high_resolution_clock::now() - t0).count();
        return res;
    }

    void printResult(const CSPResult& r) const {
        cout << "\nGoal Status : " << (r.solved ? "GOAL REACHED (Valid CSP Solution)" : "GOAL MISSED (No valid solution exists!)") << "\n";
        if (r.solved) {
            cout << "Valid CSP Solution:\n";
            for (int i = 0; i < 4; ++i) cout << "  " << vars[i] << " : " << colors[r.sol[i]] << "\n";
        }
        cout << "Assignments : " << r.assignments << " | Backtracks: " << r.backtracks
             << " | Time: " << fixed << setprecision(2) << r.us << " us\n";
    }

    void compareAll() const {
        vector<CSPResult> list = {solve(false, false), solve(true, false), solve(true, true)};
        cout << "\n================ CSP METHOD COMPARISON ================\n";
        cout << left << setw(25) << "Method" << setw(15) << "Goal Status"
             << setw(13) << "Assignments" << setw(12) << "Backtracks" << "Time(us)\n";
        cout << string(73, '-') << "\n";
        for (const auto& r : list) {
            cout << left << setw(25) << r.method
                 << setw(15) << (r.solved ? "REACHED" : "MISSED")
                 << setw(13) << r.assignments
                 << setw(12) << r.backtracks
                 << fixed << setprecision(2) << r.us << "\n";
        }
        cout << "-------------------------------------------------------\n";
        cout << "VERDICT: Backtracking + Forward Checking + MRV is BEST!\n"
             << "On satisfiable instances it solves cleanly, and when constraints\n"
             << "cannot be satisfied (e.g., 2 colors or A!=D), FC + MRV detects\n"
             << "failure with far fewer assignments and backtracks.\n";
    }

    void toggleGoalMissedTest() {
        cout << "\n--- TEST GOAL MISSED SCENARIOS ---\n"
             << "1. Use 2 Colors {Red, Green} (Fails on A-B-C triangle)\n"
             << "2. Toggle extra constraint A != D (Makes K4 with 3 colors -> Fails!)\n"
             << "3. Reset Default (3 Colors, Standard 5 Constraints)\nChoice: ";
        int s;
        if (!(cin >> s)) { cin.clear(); cin.ignore(10000, '\n'); return; }
        if (s == 1) { numColors = 2; cout << "  -> Set to 2 colors (UNSAT).\n"; }
        else if (s == 2) { extraEdgeAD = !extraEdgeAD; cout << "  -> Constraint A!=D is now " << (extraEdgeAD ? "ON (UNSAT)" : "OFF") << ".\n"; }
        else if (s == 3) { numColors = 3; extraEdgeAD = false; cout << "  -> Reset to default 3-color problem.\n"; }
    }
};

int main() {
    FourRegionCSP csp;
    while (true) {
        cout << "\n=== ASSIGNMENT 3: CSP MAP COLORING IN C++ (MENU) ===\n"
             << "1. Display CSP Formulation (Variables, Domains, Constraints)\n"
             << "2. Run Plain Backtracking (with Step Trace)\n"
             << "3. Run Backtracking + Forward Checking (with Trace)\n"
             << "4. Run Backtracking + Forward Checking + MRV (with Trace)\n"
             << "5. Compare All 3 & Which Search is Better\n"
             << "6. Test 'Goal Missed' Scenarios (2 Colors / Extra Constraint A!=D)\n0. Exit\nChoice: ";
        int ch;
        if (!(cin >> ch)) { cin.clear(); cin.ignore(10000, '\n'); continue; }
        if (ch == 0) break;
        if (ch == 1) csp.showFormulation();
        else if (ch == 2) csp.printResult(csp.solve(false, false, true));
        else if (ch == 3) csp.printResult(csp.solve(true, false, true));
        else if (ch == 4) csp.printResult(csp.solve(true, true, true));
        else if (ch == 5) csp.compareAll();
        else if (ch == 6) csp.toggleGoalMissedTest();
    }
    return 0;
}
