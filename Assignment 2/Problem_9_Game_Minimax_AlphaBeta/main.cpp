#include <algorithm>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>
#include <vector>
using namespace std;

// Depth-4 binary game tree (16 leaves: indices 0..15) + Quiescence extension on noisy leaves
class GameTreeSearch {
    const int DEPTH = 4;
    // Depth-4 static leaf evaluations from MAX's perspective
    // Left branch (0..7) = +5 statically vs Right branch (8..15) = +3.
    // Leaf 4 looks like +5 at depth 4, but forced capture beyond horizon drops it to -9!
    vector<int> leaves     = {6, 7, 6, 8,  5, 8, -2, -1,  4, 3, 4, 7,  3, 5, 3, 6};
    vector<bool> isNoisy   = {0, 0, 0, 0,  1, 0,  0,  0,  0, 0, 0, 0,  0, 0, 0, 0};
    vector<int> quietScore = {6, 7, 6, 8, -9, 8, -2, -1,  4, 3, 4, 7,  3, 5, 3, 6};

    int evalLeaf(int idx, bool useQuiescence, int& qExt) const {
        if (useQuiescence && isNoisy[idx]) {
            qExt++;
            return quietScore[idx]; // Extend capture chain beyond depth 4 horizon!
        }
        return leaves[idx];
    }

    int minimaxRec(int node, int depth, int leafIdx, bool isMax, bool useQ, int& nodes, int& qExt, int& bestRootMove) const {
        nodes++;
        if (depth == DEPTH) return evalLeaf(leafIdx, useQ, qExt);

        int leftVal = minimaxRec(node * 2 + 1, depth + 1, leafIdx * 2, !isMax, useQ, nodes, qExt, bestRootMove);
        int rightVal = minimaxRec(node * 2 + 2, depth + 1, leafIdx * 2 + 1, !isMax, useQ, nodes, qExt, bestRootMove);
        if (depth == 0) bestRootMove = (leftVal >= rightVal) ? 0 : 1;
        return isMax ? max(leftVal, rightVal) : min(leftVal, rightVal);
    }

    int alphaBetaRec(int node, int depth, int leafIdx, bool isMax, int alpha, int beta, bool useQ,
                     int& nodes, int& pruned, int& qExt, int& bestRootMove, bool verbose) const {
        nodes++;
        if (depth == DEPTH) return evalLeaf(leafIdx, useQ, qExt);

        if (isMax) {
            int val = INT_MIN;
            for (int c = 0; c < 2; ++c) {
                int childVal = alphaBetaRec(node * 2 + 1 + c, depth + 1, leafIdx * 2 + c, false,
                                            alpha, beta, useQ, nodes, pruned, qExt, bestRootMove, verbose);
                if (childVal > val) {
                    val = childVal;
                    if (depth == 0) bestRootMove = c;
                }
                alpha = max(alpha, val);
                if (beta <= alpha) {
                    if (c == 0) {
                        pruned++;
                        if (verbose) cout << "  [BETA PRUNE] at MAX node " << node << " (depth " << depth << "): skipped right child\n";
                    }
                    break;
                }
            }
            return val;
        } else {
            int val = INT_MAX;
            for (int c = 0; c < 2; ++c) {
                int childVal = alphaBetaRec(node * 2 + 1 + c, depth + 1, leafIdx * 2 + c, true,
                                            alpha, beta, useQ, nodes, pruned, qExt, bestRootMove, verbose);
                val = min(val, childVal);
                beta = min(beta, val);
                if (beta <= alpha) {
                    if (c == 0) {
                        pruned++;
                        if (verbose) cout << "  [ALPHA PRUNE] at MIN node " << node << " (depth " << depth << "): skipped right child\n";
                    }
                    break;
                }
            }
            return val;
        }
    }

public:
    void showTree() const {
        cout << "\n=== DEPTH-4 BINARY GAME TREE (16 LEAVES) ===\n";
        cout << "Depth 0: MAX (Root) -> Move 0 (Left Subtree) vs Move 1 (Right Subtree)\n";
        cout << "Leaves (0..15) Static Eval : ";
        for (int x : leaves) cout << setw(3) << x << " ";
        cout << "\nQuiescence Noisy Flag      : ";
        for (bool b : isNoisy) cout << setw(3) << (b ? "Q!" : ".") << " ";
        cout << "\nQuiescence True Eval       : ";
        for (int x : quietScore) cout << setw(3) << x << " ";
        cout << "\nNote: Leaf 4 looks like +5 at depth 4, but a forced capture beyond\n"
             << "      depth 4 drops it to -9 (Horizon Effect trap!).\n";
    }

    void runMinimax(bool useQ) const {
        int nodes = 0, qExt = 0, move = 0;
        auto t0 = chrono::high_resolution_clock::now();
        int score = minimaxRec(0, 0, 0, true, useQ, nodes, qExt, move);
        double us = chrono::duration<double, micro>(chrono::high_resolution_clock::now() - t0).count();
        cout << "\n--- Minimax" << (useQ ? " + Quiescence" : " (Depth-4 Only)") << " ---\n";
        cout << "Best Root Move : Move " << move << (move == 0 ? " (Left)" : " (Right)") << " | Value: " << score << "\n";
        cout << "Nodes Evaluated: " << nodes << " | Quiescence Extensions: " << qExt << " | Time: " << fixed << setprecision(2) << us << " us\n";
        cout << "Goal Status    : " << (move == 1 && useQ ? "SAFE OPTIMAL MOVE REACHED!"
                                                          : (move == 0 && !useQ ? "HORIZON BLUNDER! (Missed forced -9 capture beyond depth 4)"
                                                                                : "REACHED")) << "\n";
    }

    void runAlphaBeta(bool useQ, bool verbose = true) const {
        int nodes = 0, pruned = 0, qExt = 0, move = 0;
        if (verbose) cout << "\n--- Alpha-Beta Pruning" << (useQ ? " + Quiescence" : "") << " Trace ---\n";
        auto t0 = chrono::high_resolution_clock::now();
        int score = alphaBetaRec(0, 0, 0, true, INT_MIN, INT_MAX, useQ, nodes, pruned, qExt, move, verbose);
        double us = chrono::duration<double, micro>(chrono::high_resolution_clock::now() - t0).count();
        cout << "Best Root Move : Move " << move << (move == 0 ? " (Left)" : " (Right)") << " | Value: " << score << "\n";
        cout << "Nodes Evaluated: " << nodes << " (of 31) | Branches Pruned: " << pruned
             << " | Q-Ext: " << qExt << " | Time: " << fixed << setprecision(2) << us << " us\n";
        cout << "Goal Status    : " << (useQ ? "SAFE OPTIMAL MOVE REACHED (Horizon Trap Avoided!)"
                                             : "HORIZON BLUNDER! (Static depth-4 missed -9 capture)") << "\n";
    }

    void compareAll() const {
        int mN = 0, mQ = 0, mMove = 0, aN = 0, aP = 0, aQ = 0, aMove = 0, qN = 0, qP = 0, qExt = 0, qMove = 0;
        int mVal = minimaxRec(0, 0, 0, true, false, mN, mQ, mMove);
        int aVal = alphaBetaRec(0, 0, 0, true, INT_MIN, INT_MAX, false, aN, aP, aQ, aMove, false);
        int qVal = alphaBetaRec(0, 0, 0, true, INT_MIN, INT_MAX, true, qN, qP, qExt, qMove, false);

        cout << "\n================ GAME TREE SEARCH COMPARISON ================\n";
        cout << left << setw(25) << "Method" << setw(8) << "Move" << setw(8) << "Score"
             << setw(10) << "Nodes" << setw(9) << "Pruned" << "Goal / Tactical Check\n";
        cout << string(82, '-') << "\n";
        cout << left << setw(25) << "Minimax (Depth 4)" << setw(8) << mMove << setw(8) << mVal
             << setw(10) << mN << setw(9) << 0 << "MISSED (Horizon Trap!)\n";
        cout << left << setw(25) << "Alpha-Beta (Depth 4)" << setw(8) << aMove << setw(8) << aVal
             << setw(10) << aN << setw(9) << aP << "MISSED (Horizon Trap!)\n";
        cout << left << setw(25) << "Alpha-Beta + Quiescence" << setw(8) << qMove << setw(8) << qVal
             << setw(10) << qN << setw(9) << qP << "REACHED SAFE MOVE!\n";
        cout << "-------------------------------------------------------------\n";
        cout << "VERDICT: Alpha-Beta + Quiescence is BEST!\n"
             << "Alpha-Beta guarantees the exact Minimax score while pruning " << aP << " branches\n"
             << "(saving " << (mN - aN) << "/31 node visits), and Quiescence prevents the Horizon\n"
             << "Effect by extending unstable capture leaves before scoring.\n";
    }
};

int main() {
    GameTreeSearch game;
    while (true) {
        cout << "\n=== PROBLEM 9: MINIMAX, ALPHA-BETA & QUIESCENCE (MENU) ===\n"
             << "1. Display Depth-4 Game Tree & Horizon Trap Leaf\n"
             << "2. Run Minimax (Depth 4)\n"
             << "3. Run Alpha-Beta Pruning (Depth 4, with Prune Trace)\n"
             << "4. Run Alpha-Beta + Quiescence Search (Solves Horizon Effect)\n"
             << "5. Compare All & Which is Better\n0. Exit\nChoice: ";
        int ch;
        if (!(cin >> ch)) { cin.clear(); cin.ignore(10000, '\n'); continue; }
        if (ch == 0) break;
        if (ch == 1) game.showTree();
        else if (ch == 2) game.runMinimax(false);
        else if (ch == 3) game.runAlphaBeta(false, true);
        else if (ch == 4) game.runAlphaBeta(true, true);
        else if (ch == 5) game.compareAll();
    }
    return 0;
}
