#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numeric>
#include <random>
#include <string>
#include <vector>
using namespace std;

// ===================== 1. GENETIC ALGORITHM: BLOCKS WORLD =====================
struct GAResult {
    bool goalReached = false;
    double gen0Best = 0.0, bestFitness = -1e9;
    int firstGoalGen = -1;
    vector<pair<int, int>> plan;
};

class BlocksWorldGA {
    const int NB = 5, LEN = 14;
    const string names[5] = {"A", "B", "C", "D", "E"};
    const vector<int> init = {-1, 0, 1, 2, 3}; // A:table, B:A, C:B, D:C, E:D
    const vector<int> goal = {1, 2, 3, 4, -1}; // E:table, D:E, C:D, B:C, A:B

    bool isClear(const vector<int>& on, int b) const {
        for (int i = 0; i < NB; ++i) if (on[i] == b) return false;
        return true;
    }

    pair<double, vector<pair<int, int>>> eval(const vector<pair<int, int>>& chrom) const {
        vector<int> on = init;
        vector<pair<int, int>> applied;
        for (auto [b, d] : chrom) {
            if (b == d || on[b] == d) continue;
            if (!isClear(on, b)) continue;
            if (d != -1 && !isClear(on, d)) continue;
            on[b] = d;
            applied.push_back({b, d});
            if (on == goal) break;
        }
        int order[5] = {4, 3, 2, 1, 0};
        int correct = 0;
        for (int b : order) {
            if (on[b] == goal[b]) correct++;
            else break;
        }
        bool reached = (on == goal);
        double fit = 10.0 * correct - 0.5 * (double)applied.size() + (reached ? 50.0 : 0.0);
        return {fit, applied};
    }

public:
    GAResult run(int popSize = 150, int maxGen = 300, unsigned seed = 42) const {
        mt19937 rng(seed);
        uniform_int_distribution<int> blkDist(0, NB - 1), dstDist(-1, NB - 1);
        uniform_real_distribution<double> prob(0.0, 1.0);

        using Chrom = vector<pair<int, int>>;
        vector<Chrom> pop(popSize, Chrom(LEN));
        for (auto& c : pop)
            for (auto& g : c) g = {blkDist(rng), dstDist(rng)};

        GAResult res;
        for (int gen = 0; gen < maxGen; ++gen) {
            vector<pair<double, int>> scored(popSize);
            for (int i = 0; i < popSize; ++i)
                scored[i] = {eval(pop[i]).first, i};
            sort(scored.rbegin(), scored.rend());

            if (gen == 0) res.gen0Best = scored[0].first;
            if (scored[0].first > res.bestFitness) {
                res.bestFitness = scored[0].first;
                auto [f, pl] = eval(pop[scored[0].second]);
                res.plan = pl;
                if (f >= 90.0) {
                    res.goalReached = true;
                    if (res.firstGoalGen == -1) res.firstGoalGen = gen;
                }
            }
            if (res.firstGoalGen == -1 && scored[0].first >= 90.0) {
                res.goalReached = true;
                res.firstGoalGen = gen;
            }

            vector<Chrom> nextPop;
            for (int e = 0; e < 2; ++e) nextPop.push_back(pop[scored[e].second]);
            auto tourney = [&]() -> const Chrom& {
                int bestIdx = rng() % popSize;
                for (int k = 1; k < 3; ++k) {
                    int cand = rng() % popSize;
                    if (eval(pop[cand]).first > eval(pop[bestIdx]).first) bestIdx = cand;
                }
                return pop[bestIdx];
            };
            while ((int)nextPop.size() < popSize) {
                Chrom p1 = tourney(), p2 = tourney();
                if (prob(rng) < 0.9) {
                    int pt = 1 + rng() % (LEN - 1);
                    for (int k = pt; k < LEN; ++k) swap(p1[k], p2[k]);
                }
                for (auto* child : {&p1, &p2}) {
                    for (auto& g : *child)
                        if (prob(rng) < 0.08) g = {blkDist(rng), dstDist(rng)};
                    if ((int)nextPop.size() < popSize) nextPop.push_back(*child);
                }
            }
            pop = move(nextPop);
        }
        return res;
    }

    void printResult(const GAResult& r) const {
        cout << "\n=== 1. GENETIC ALGORITHM - BLOCKS WORLD (5-Block Reverse) ===\n";
        cout << "Initial: A:table, B:A, C:B, D:C, E:D\n";
        cout << "Goal   : E:table, D:E, C:D, B:C, A:B\n";
        cout << "Best Fitness  : " << fixed << setprecision(1) << r.bestFitness
             << " (Gen 0: " << r.gen0Best << ")\n";
        cout << "First Goal Gen: " << (r.firstGoalGen >= 0 ? to_string(r.firstGoalGen) : "None") << "\n";
        cout << "Goal Status   : " << (r.goalReached ? "GOAL REACHED (Optimal Plan!)" : "GOAL MISSED (Generations insufficient)") << "\n";
        cout << "Plan (" << r.plan.size() << " moves): ";
        for (size_t i = 0; i < r.plan.size(); ++i) {
            string dst = (r.plan[i].second == -1) ? "table" : names[r.plan[i].second];
            cout << "move(" << names[r.plan[i].first] << "," << dst << ")" << (i + 1 < r.plan.size() ? " -> " : "");
        }
        cout << "\n";
    }
};

// ===================== 2. ANT COLONY OPTIMIZATION: 20-CITY TSP =====================
struct ACOResult {
    double randomLen = 0.0, iter1Len = 0.0, bestLen = 1e9;
    vector<int> bestTour;
};

class ACOTSP {
    const int NC = 20;
    vector<pair<double, double>> pts;
    vector<vector<double>> dist;

public:
    ACOTSP(unsigned seed = 42) {
        mt19937 rng(seed);
        uniform_real_distribution<double> u(0.0, 100.0);
        pts.resize(NC);
        for (int i = 0; i < NC; ++i) pts[i] = {u(rng), u(rng)};
        dist.assign(NC, vector<double>(NC, 1e-9));
        for (int i = 0; i < NC; ++i)
            for (int j = 0; j < NC; ++j)
                if (i != j)
                    dist[i][j] = hypot(pts[i].first - pts[j].first, pts[i].second - pts[j].second);
    }

    double tourLen(const vector<int>& t) const {
        double s = 0;
        for (int i = 0; i < NC; ++i) s += dist[t[i]][t[(i + 1) % NC]];
        return s;
    }

    ACOResult run(int ants = 20, int iters = 100, unsigned seed = 42) const {
        mt19937 rng(seed + 1);
        vector<int> randTour(NC);
        iota(randTour.begin(), randTour.end(), 0);
        shuffle(randTour.begin(), randTour.end(), rng);

        ACOResult res;
        res.randomLen = tourLen(randTour);

        const double alpha = 1.0, beta = 3.0, rho = 0.5, Q = 100.0;
        vector<vector<double>> tau(NC, vector<double>(NC, 1.0));
        uniform_real_distribution<double> u01(0.0, 1.0);

        for (int it = 1; it <= iters; ++it) {
            vector<vector<int>> allTours(ants);
            vector<double> allLens(ants);
            double itBest = 1e9;

            for (int a = 0; a < ants; ++a) {
                vector<bool> vis(NC, false);
                int cur = rng() % NC;
                allTours[a].push_back(cur);
                vis[cur] = true;

                for (int step = 1; step < NC; ++step) {
                    vector<double> w(NC, 0.0);
                    double sumW = 0.0;
                    for (int j = 0; j < NC; ++j) {
                        if (!vis[j]) {
                            w[j] = pow(tau[cur][j], alpha) * pow(1.0 / max(dist[cur][j], 1e-6), beta);
                            sumW += w[j];
                        }
                    }
                    double pick = u01(rng) * sumW, acc = 0.0;
                    int nxt = -1;
                    for (int j = 0; j < NC; ++j) {
                        if (!vis[j]) {
                            acc += w[j];
                            if (acc >= pick || nxt == -1) { nxt = j; if (acc >= pick) break; }
                        }
                    }
                    vis[nxt] = true;
                    allTours[a].push_back(nxt);
                    cur = nxt;
                }
                allLens[a] = tourLen(allTours[a]);
                itBest = min(itBest, allLens[a]);
                if (allLens[a] < res.bestLen) {
                    res.bestLen = allLens[a];
                    res.bestTour = allTours[a];
                }
            }
            if (it == 1) res.iter1Len = itBest;

            for (int i = 0; i < NC; ++i)
                for (int j = 0; j < NC; ++j) tau[i][j] *= (1.0 - rho);
            for (int a = 0; a < ants; ++a) {
                double dep = Q / allLens[a];
                for (int i = 0; i < NC; ++i) {
                    int u = allTours[a][i], v = allTours[a][(i + 1) % NC];
                    tau[u][v] += dep;
                    tau[v][u] += dep;
                }
            }
        }
        return res;
    }

    void printResult(const ACOResult& r, double targetLen = 450.0) const {
        cout << "\n=== 2. ANT COLONY OPTIMIZATION - TSP (20 Cities) ===\n";
        cout << fixed << setprecision(2);
        cout << "Random Tour Length : " << r.randomLen << "\n";
        cout << "ACO Iter 1 Best    : " << r.iter1Len << "\n";
        cout << "ACO Final Best     : " << r.bestLen << " (" << (100.0 * (r.randomLen - r.bestLen) / r.randomLen) << "% shorter)\n";
        cout << "Goal Status (<" << targetLen << ") : "
             << (r.bestLen <= targetLen ? "GOAL REACHED (Short tour found)" : "GOAL MISSED (Target not met)") << "\n";
        cout << "Best Tour          : [";
        for (size_t i = 0; i < r.bestTour.size(); ++i)
            cout << r.bestTour[i] << (i + 1 < r.bestTour.size() ? ", " : "]\n");
    }
};

// ===================== 3. PARTICLE SWARM OPTIMIZATION: 5D RASTRIGIN =====================
struct PSOResult {
    double iter1Best = 1e9, finalBest = 1e9;
    vector<double> bestPos;
};

class PSORastrigin {
    const int DIM = 5;
    double rastrigin(const vector<double>& x) const {
        const double PI = acos(-1.0);
        double s = 10.0 * DIM;
        for (double xi : x) s += xi * xi - 10.0 * cos(2.0 * PI * xi);
        return s;
    }

public:
    PSOResult run(int nPart = 40, int iters = 200, unsigned seed = 42) const {
        mt19937 rng(seed);
        uniform_real_distribution<double> posDist(-5.12, 5.12), velDist(-1.0, 1.0), u01(0.0, 1.0);
        const double w = 0.72, c1 = 1.49, c2 = 1.49;

        vector<vector<double>> x(nPart, vector<double>(DIM)), v(nPart, vector<double>(DIM)), pbest(nPart, vector<double>(DIM));
        vector<double> pbestVal(nPart, 1e18);
        PSOResult res;

        for (int i = 0; i < nPart; ++i) {
            for (int d = 0; d < DIM; ++d) {
                x[i][d] = posDist(rng);
                v[i][d] = velDist(rng);
            }
            pbest[i] = x[i];
            pbestVal[i] = rastrigin(x[i]);
            if (pbestVal[i] < res.finalBest) {
                res.finalBest = pbestVal[i];
                res.bestPos = pbest[i];
            }
        }

        for (int it = 1; it <= iters; ++it) {
            for (int i = 0; i < nPart; ++i) {
                for (int d = 0; d < DIM; ++d) {
                    v[i][d] = w * v[i][d] + c1 * u01(rng) * (pbest[i][d] - x[i][d])
                                          + c2 * u01(rng) * (res.bestPos[d] - x[i][d]);
                    x[i][d] = clamp(x[i][d] + v[i][d], -5.12, 5.12);
                }
                double val = rastrigin(x[i]);
                if (val < pbestVal[i]) { pbestVal[i] = val; pbest[i] = x[i]; }
                if (val < res.finalBest) { res.finalBest = val; res.bestPos = x[i]; }
            }
            if (it == 1) res.iter1Best = res.finalBest;
        }
        return res;
    }

    void printResult(const PSOResult& r, double tol = 0.05) const {
        cout << "\n=== 3. PARTICLE SWARM OPTIMIZATION - 5D RASTRIGIN (Opt = 0) ===\n";
        cout << fixed << setprecision(4);
        cout << "PSO Iter 1 Best : " << r.iter1Best << "\n";
        cout << "PSO Final Best  : " << r.finalBest << "\n";
        cout << "Best Position   : [";
        for (size_t i = 0; i < r.bestPos.size(); ++i)
            cout << setprecision(3) << r.bestPos[i] << (i + 1 < r.bestPos.size() ? ", " : "]\n");
        cout << "Goal Status (<=" << setprecision(2) << tol << "): "
             << (r.finalBest <= tol ? "GLOBAL OPTIMUM REACHED!" : "TRAPPED IN LOCAL MINIMA (Missed global 0.0!)") << "\n";
    }
};

int main() {
    BlocksWorldGA ga;
    ACOTSP aco(42);
    PSORastrigin pso;

    while (true) {
        cout << "\n=== ASSIGNMENT 4: GA, ACO & PSO LOCAL SEARCH IN C++ (MENU, seed=42) ===\n"
             << "1. Run GA - Blocks World (5-Block Reverse, pop=150, gen=300)\n"
             << "2. Run ACO - 20-City TSP (ants=20, iter=100)\n"
             << "3. Run PSO - 5D Rastrigin Function (particles=40, iter=200)\n"
             << "4. Compare All 3 & Which Technique Suits Which Problem\n"
             << "5. Test 'Goal Missed' Scenarios (Small GA Budget / Strict Targets)\n0. Exit\nChoice: ";
        int ch;
        if (!(cin >> ch)) { cin.clear(); cin.ignore(10000, '\n'); continue; }
        if (ch == 0) break;
        if (ch == 1) ga.printResult(ga.run(150, 300, 42));
        else if (ch == 2) aco.printResult(aco.run(20, 100, 42), 450.0);
        else if (ch == 3) pso.printResult(pso.run(40, 200, 42), 0.05);
        else if (ch == 4) {
            auto g = ga.run(150, 300, 42);
            auto a = aco.run(20, 100, 42);
            auto p = pso.run(40, 200, 42);
            ga.printResult(g);
            aco.printResult(a, 450.0);
            pso.printResult(p, 0.05);
            cout << "\n================ WHICH TECHNIQUE IS BETTER? ================\n"
                 << " * Discrete Action/Plan Encoding (Blocks World) -> GA is BEST.\n"
                 << " * Graph Routing / Permutation (TSP)            -> ACO is BEST.\n"
                 << " * Continuous Real-Valued Optimization          -> PSO is BEST.\n"
                 << "Note: All 3 are stochastic & incomplete; PSO can settle in local\n"
                 << "      minima (+/-0.995) on multimodal Rastrigin under small swarms/budgets.\n";
        } else if (ch == 5) {
            cout << "\n--- GOAL MISSED / FAILURE TESTS ---\n";
            ga.printResult(ga.run(30, 5, 42));            // Too few generations
            aco.printResult(aco.run(20, 100, 42), 300.0); // Unrealistic TSP target
            pso.printResult(pso.run(12, 20, 42), 0.05);   // Small swarm stalls in local minimum
        }
    }
    return 0;
}
