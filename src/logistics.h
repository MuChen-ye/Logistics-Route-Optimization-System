// logistics.h
// Application layer on top of arrayWGraph<double>:
//   - build a complete undirected weighted graph from 2D coordinates
//   - symmetric TSP: Held-Karp DP (exact, n-1 <= 18)  + nearest-neighbour + 2-opt
//   - small CVRP: exact partition enumeration + Held-Karp per route
//
// Vertices are 1..n; vertex 1 is the depot, 2..n are customers.
// Build with -std=c++11.

#ifndef logistics_
#define logistics_

#include <vector>
#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include "arrayWGraph.h"

using namespace std;

struct Point { double x, y; };

inline double pointDistance(const Point& a, const Point& b)
{
    double dx = a.x - b.x;
    double dy = a.y - b.y;
    return sqrt(dx * dx + dy * dy);
}

// The graph g must already be constructed with numberOfVertices() == pts.size().
inline void buildGraphFromPoints(arrayWGraph<double>& g, const vector<Point>& pts)
{
    int n = (int)pts.size();
    if (g.numberOfVertices() != n)
        throw illegalParameterValue("graph size != number of points");
    vector<int> us, vs;
    vector<double> ws;
    for (int i = 0; i < n; ++i)
        for (int j = i + 1; j < n; ++j)
        {
            us.push_back(i + 1);
            vs.push_back(j + 1);
            ws.push_back(pointDistance(pts[i], pts[j]));
        }
    if (us.empty())
        g.clear();
    else
        g.buildFromEdges((int)us.size(), &us[0], &vs[0], &ws[0]);
}

// Dense weight lookup w[u][v]; missing edge -> +inf.  Uses graph iterator.
inline vector<vector<double> > weightMatrix(arrayWGraph<double>& g)
{
    int n = g.numberOfVertices();
    const double INF = numeric_limits<double>::infinity();
    vector<vector<double> > w(n + 1, vector<double>(n + 1, INF));
    for (int v = 1; v <= n; ++v)
    {
        w[v][v] = 0.0;
        vertexIterator<double>* it = g.iterator(v);
        int u;
        double wt;
        while ((u = it->next(wt)) != 0)
            w[v][u] = wt;
        delete it;
    }
    return w;
}

// All routing solvers in this file are defined for complete symmetric graphs
// (the coordinate builder always produces one).  Check explicitly so an
// incomplete hand-built graph fails with a clear exception instead of letting
// +infinity enter DP arithmetic or making nearest-neighbour select vertex -1.
static inline void requireComplete(const vector<vector<double> >& w, const char* who)
{
    const double INF = numeric_limits<double>::infinity();
    int size = (int)w.size();
    for (int i = 1; i < size; ++i)
        for (int j = i + 1; j < size; ++j)
            if (w[i][j] == INF || w[j][i] == INF)
                throw illegalParameterValue(string(who) + ": graph is not complete");
}

static inline bool polishRoute2Opt(vector<int>& r, const vector<vector<double> >& w);
static inline bool improveTourOrOpt(vector<int>& tour, const vector<vector<double> >& w);

struct TSPResult
{
    double cost;
    vector<int> tour;       // 1, ..., 1
    TSPResult() : cost(0.0) {}
};

static inline double tourCost(const vector<int>& tour, const vector<vector<double> >& w)
{
    double c = 0.0;
    for (size_t i = 0; i + 1 < tour.size(); ++i)
        c += w[tour[i]][tour[i + 1]];
    return c;
}

// ---------- exact TSP: brute force (small n only, for cross-check) ----------
inline TSPResult solveTSPBrute(arrayWGraph<double>& g)
{
    int n = g.numberOfVertices();
    TSPResult res;
    if (n <= 1) { if (n == 1) res.tour.push_back(1); return res; }
    vector<vector<double> > w = weightMatrix(g);
    requireComplete(w, "solveTSPBrute");
    vector<int> p;
    for (int v = 2; v <= n; ++v) p.push_back(v);
    sort(p.begin(), p.end());
    double best = numeric_limits<double>::infinity();
    vector<int> bestP;
    do
    {
        double c = w[1][p[0]];
        for (size_t i = 0; i + 1 < p.size(); ++i)
            c += w[p[i]][p[i + 1]];
        c += w[p.back()][1];
        if (c < best)
        {
            best = c;
            bestP = p;
        }
    } while (next_permutation(p.begin(), p.end()));

    res.cost = best;
    res.tour.push_back(1);
    for (size_t i = 0; i < bestP.size(); ++i) res.tour.push_back(bestP[i]);
    res.tour.push_back(1);
    return res;
}

// ---------- exact TSP: Held-Karp DP ----------
// dp[mask][j] = min cost from depot 1, visiting customers in mask (customer
// j = vertex j+2), ending at j.  O(m^2 2^m) time, O(m 2^m) space, m = n-1.
inline TSPResult solveTSP(arrayWGraph<double>& g)
{
    int n = g.numberOfVertices();
    TSPResult res;
    if (n <= 1) { if (n == 1) res.tour.push_back(1); return res; }
    int m = n - 1;
    if (m > 18)
        throw illegalParameterValue("TSP DP: number of customers must be <= 18");

    vector<vector<double> > w = weightMatrix(g);
    requireComplete(w, "solveTSP");
    const double INF = numeric_limits<double>::infinity();
    int S = 1 << m;
    vector<double> dp((size_t)S * m, INF);
    vector<signed char> parent((size_t)S * m, static_cast<signed char>(-1));

    for (int j = 0; j < m; ++j)
        dp[(size_t)(1 << j) * m + j] = w[1][j + 2];

    for (int mask = 1; mask < S; ++mask)
    {
        for (int j = 0; j < m; ++j)
        {
            if (!(mask & (1 << j))) continue;
            double cur = dp[(size_t)mask * m + j];
            if (cur == INF) continue;
            for (int k = 0; k < m; ++k)
            {
                if (mask & (1 << k)) continue;
                int nm = mask | (1 << k);
                double nw = cur + w[j + 2][k + 2];
                if (nw < dp[(size_t)nm * m + k])
                {
                    dp[(size_t)nm * m + k] = nw;
                    parent[(size_t)nm * m + k] = static_cast<signed char>(j);
                }
            }
        }
    }

    int full = S - 1;
    double best = INF;
    int bestJ = -1;
    for (int j = 0; j < m; ++j)
    {
        double tot = dp[(size_t)full * m + j] + w[j + 2][1];
        if (tot < best) { best = tot; bestJ = j; }
    }

    vector<int> order;
    int mask = full, curJ = bestJ;
    while (mask != 0)
    {
        order.push_back(curJ + 2);
        int prev = static_cast<int>(parent[(size_t)mask * m + curJ]);
        mask ^= (1 << curJ);
        curJ = prev;
    }
    reverse(order.begin(), order.end());

    res.cost = best;
    res.tour.push_back(1);
    for (size_t i = 0; i < order.size(); ++i) res.tour.push_back(order[i]);
    res.tour.push_back(1);
    return res;
}

// ---------- heuristic: multi-start nearest neighbour + 2-opt + Or-opt ----------
// Deterministic multi-start: for n<=65 every customer is tried once as the
// first customer after the depot; for larger n the first 64 customers are used.
// Each NN tour is polished by 2-opt and Or-opt (relocate chains of 1..3
// customers, both orientations) until neither improves.  Still a heuristic.
inline TSPResult solveTSPNN2Opt(arrayWGraph<double>& g)
{
    int n = g.numberOfVertices();
    TSPResult res;
    if (n <= 1) { if (n == 1) res.tour.push_back(1); return res; }

    vector<vector<double> > w = weightMatrix(g);
    requireComplete(w, "solveTSPNN2Opt");
    const double INF = numeric_limits<double>::infinity();
    int maxStarts = n - 1 < 64 ? n - 1 : 64;
    double bestCost = INF;
    vector<int> bestTour;

    for (int off = 0; off < maxStarts; ++off)
    {
        int first = 2 + off;
        vector<char> used(n + 1, 0);
        vector<int> tour;
        tour.reserve(n + 1);
        used[1] = 1;
        tour.push_back(1);
        used[first] = 1;
        tour.push_back(first);
        int cur = first;
        for (int step = 2; step < n; ++step)
        {
            int best = -1;
            double bd = INF;
            for (int v = 2; v <= n; ++v)
                if (!used[v] && w[cur][v] < bd) { bd = w[cur][v]; best = v; }
            if (best == -1)
                throw illegalParameterValue("solveTSPNN2Opt: graph is not complete");
            used[best] = 1;
            tour.push_back(best);
            cur = best;
        }
        tour.push_back(1);

        bool improved = true;
        while (improved)
        {
            improved = false;
            if (polishRoute2Opt(tour, w)) improved = true;
            if (improveTourOrOpt(tour, w)) improved = true;
        }
        double c = tourCost(tour, w);
        if (c + 1e-12 < bestCost)
        {
            bestCost = c;
            bestTour = tour;
        }
    }
    res.tour = bestTour;
    res.cost = tourCost(bestTour, w);
    return res;
}

// ---------- CVRP results, exact subset-partition DP and enhanced savings ----------
enum class VRPStatus
{
    ExactOptimal,       // proven optimal by solveVRP (small m)
    Infeasible,         // proven infeasible (demand exceeds K*Q or exact search empty)
    HeuristicFeasible,  // feasible solution found by heuristic; optimality NOT guaranteed
    HeuristicFailed     // heuristic found no <=K-route solution; NOT a proof of infeasibility
};

inline const char* vrpStatusName(VRPStatus s)
{
    switch (s)
    {
        case VRPStatus::ExactOptimal: return "EXACT_OPTIMAL";
        case VRPStatus::Infeasible: return "INFEASIBLE";
        case VRPStatus::HeuristicFeasible: return "HEURISTIC_FEASIBLE";
        case VRPStatus::HeuristicFailed: return "HEURISTIC_FAILED";
    }
    return "UNKNOWN";
}

// Valid lower bound for symmetric CVRP: every customer has degree 2 in the
// union of route cycles.  The sum of each customer's two cheapest incident
// edges cannot exceed the selected incident sum = 2*cc + depot_edges, while
// total route cost = cc + depot_edges >= half of that sum.  Useful quality
// indicator for heuristic solutions (gap_to_LB is an upper bound on the gap
// to the unknown true optimum, potentially loose).
static inline double vrpDegreeLowerBound(const vector<vector<double> >& w)
{
    const double INF = numeric_limits<double>::infinity();
    int n = (int)w.size() - 1;
    if (n <= 1) return 0.0;
    double sum = 0.0;
    for (int i = 2; i <= n; ++i)
    {
        double m1 = INF, m2 = INF;
        for (int j = 1; j <= n; ++j)
        {
            if (j == i) continue;
            double c = w[i][j];
            if (c < m1) { m2 = m1; m1 = c; }
            else if (c < m2) m2 = c;
        }
        if (m2 == INF) m2 = m1;          // only one neighbour (depot) exists
        sum += m1 + m2;
    }
    double degreeBound = 0.5 * sum;

    // Also combine with the MST bound: every CVRP solution's union of routes is
    // a connected spanning subgraph on all vertices, so MST weight <= total
    // route cost.  Prim O(n^2) on the dense weight matrix.  max(degree, MST)
    // remains a valid lower bound and is usually much tighter than either alone.
    vector<double> key(n + 1, INF);
    vector<char> used(n + 1, 0);
    key[1] = 0.0;
    double mst = 0.0;
    for (int it = 1; it <= n; ++it)
    {
        int v = -1;
        for (int i = 1; i <= n; ++i)
            if (!used[i] && (v == -1 || key[i] < key[v])) v = i;
        used[v] = 1;
        mst += key[v];
        for (int u = 1; u <= n; ++u)
            if (!used[u] && w[v][u] < key[u]) key[u] = w[v][u];
    }
    return degreeBound > mst ? degreeBound : mst;
}

static inline double vrpGapToLowerBoundPercent(double cost, double lowerBound)
{
    if (!(lowerBound > 0.0) || !std::isfinite(cost)) return 0.0;
    return (cost - lowerBound) / lowerBound * 100.0;
}

struct VRPResult
{
    double totalCost;                  // finite iff hasSolution(); +inf otherwise
    double lowerBound;                 // valid degree-relaxation lower bound
    vector<vector<int> > routes;       // per vehicle; empty vector = unused vehicle
    vector<double> loads;
    VRPStatus status;
    string note;                       // human-readable meaning of status / limitation
    int startsTried;                   // heuristic: number of parameterized starts attempted
    int startsFeasible;                // heuristic: starts that produced <=K routes
    VRPResult() : totalCost(numeric_limits<double>::infinity()), lowerBound(0.0),
                  status(VRPStatus::Infeasible), note("not solved"),
                  startsTried(0), startsFeasible(0) {}
    bool hasSolution() const
    {
        return status == VRPStatus::ExactOptimal || status == VRPStatus::HeuristicFeasible;
    }
    bool isExact() const { return status == VRPStatus::ExactOptimal; }
};

static inline vector<int> buildRouteFromMask(int mask, int endJ,
                                             const vector<signed char>& parent, int m)
{
    vector<int> order;
    int cur = endJ;
    while (mask != 0)
    {
        order.push_back(cur + 2);
        int prev = static_cast<int>(parent[(size_t)mask * m + cur]);
        mask ^= (1 << cur);
        cur = prev;
    }
    reverse(order.begin(), order.end());
    vector<int> r;
    r.push_back(1);
    for (size_t i = 0; i < order.size(); ++i) r.push_back(order[i]);
    r.push_back(1);
    return r;
}

// demand is 1-based (size n+1); demand[1] (depot) is ignored.
// K identical vehicles of capacity Q; exact for small m <= 14 customers.
//
// Improvement over labeled assignment enumeration (O(K^m)):
//   Stage 1: Held-Karp DP once -> routeCost[S] for every customer subset S.
//   Stage 2: exact set-partition DP:
//            best[k][mask] = min cost to partition mask into exactly k nonempty routes.
//            The route containing the least-numbered customer of mask is chosen as
//            the distinguished subset sub, so every unordered partition is visited
//            once (no K! labeling duplicates).
//            best[k][mask] = min_{sub subset mask, anchor in sub} routeCost[sub]
//                            + best[k-1][mask \ sub].
//   Time  O(m^2 2^m + K 3^m), space O(K 2^m + m 2^m).  Much more predictable than K^m.
inline VRPResult solveVRP(arrayWGraph<double>& g, const vector<double>& demand,
                          int K, double capacity)
{
    int n = g.numberOfVertices();
    int m = n - 1;
    VRPResult res;
    res.totalCost = numeric_limits<double>::infinity();
    res.status = VRPStatus::Infeasible;
    if (K < 1) throw illegalParameterValue("VRP: K must be >= 1");
    if (m < 0) throw illegalParameterValue("VRP: invalid number of vertices");
    if (m > 14)
        throw illegalParameterValue("VRP: number of customers must be <= 14");
    if ((int)demand.size() < n + 1)
        throw illegalParameterValue("VRP: demand array is too short");
    if (m == 0)
    {
        res.totalCost = 0.0;
        res.routes.resize(K);
        res.loads.assign(K, 0.0);
        res.status = VRPStatus::ExactOptimal;
        res.note = "exact optimum: no customers to serve";
        return res;
    }

    vector<vector<double> > w = weightMatrix(g);
    requireComplete(w, "solveVRP");
    res.lowerBound = vrpDegreeLowerBound(w);
    const double INF = numeric_limits<double>::infinity();
    int S = 1 << m;

    vector<double> dem(m);
    double totalDemand = 0.0;
    for (int i = 0; i < m; ++i)
    {
        dem[i] = demand[i + 2];
        if (dem[i] < 0.0) throw illegalParameterValue("VRP: negative demand");
        totalDemand += dem[i];
    }
    if (capacity < 0.0 || totalDemand > K * capacity + 1e-9)
    {
        res.note = "INFEASIBLE: total demand exceeds K*capacity (or negative capacity)";
        return res;
    }
    for (int i = 0; i < m; ++i)
        if (dem[i] > capacity + 1e-9)
        {
            res.note = "INFEASIBLE: a single customer exceeds vehicle capacity";
            return res;
        }

    // ----- Stage 1: optimal single-vehicle tour cost for every nonempty subset -----
    vector<double> dp((size_t)S * m, INF);
    vector<signed char> parent((size_t)S * m, static_cast<signed char>(-1));
    for (int j = 0; j < m; ++j)
        dp[(size_t)(1 << j) * m + j] = w[1][j + 2];
    for (int mask = 1; mask < S; ++mask)
    {
        for (int j = 0; j < m; ++j)
        {
            if (!(mask & (1 << j))) continue;
            double cur = dp[(size_t)mask * m + j];
            if (cur == INF) continue;
            for (int k = 0; k < m; ++k)
            {
                if (mask & (1 << k)) continue;
                int nm = mask | (1 << k);
                double nw = cur + w[j + 2][k + 2];
                if (nw < dp[(size_t)nm * m + k])
                {
                    dp[(size_t)nm * m + k] = nw;
                    parent[(size_t)nm * m + k] = static_cast<signed char>(j);
                }
            }
        }
    }
    vector<double> routeCost(S, INF);
    vector<int> routeEnd(S, -1);
    routeCost[0] = 0.0;
    for (int mask = 1; mask < S; ++mask)
    {
        double maskLoad = 0.0;
        for (int j = 0; j < m; ++j)
            if (mask & (1 << j)) maskLoad += dem[j];
        if (maskLoad > capacity + 1e-9)
            continue;                       // this customer subset cannot be one vehicle's route
        for (int j = 0; j < m; ++j)
        {
            if (!(mask & (1 << j))) continue;
            double tot = dp[(size_t)mask * m + j] + w[j + 2][1];
            if (tot < routeCost[mask]) { routeCost[mask] = tot; routeEnd[mask] = j; }
        }
    }

    // ----- Stage 2: exact unlabeled set-partition DP -----
    int kmax = K < m ? K : m;              // more than m nonempty vehicles is unnecessary
    vector<vector<double> > best(kmax + 1, vector<double>(S, INF));
    vector<vector<int> > chosen(kmax + 1, vector<int>(S, 0));
    vector<int> bits(S, 0);
    for (int mask = 1; mask < S; ++mask) bits[mask] = bits[mask >> 1] + (mask & 1);
    best[0][0] = 0.0;
    for (int k = 1; k <= kmax; ++k)
    {
        for (int mask = 1; mask < S; ++mask)
        {
            if (bits[mask] < k) continue;
            int anchor = mask & -mask;      // lowest set bit: canonical group representative
            int restBits = mask ^ anchor;
            // enumerate every subset sub of mask that contains anchor
            for (int t = restBits; ; t = (t - 1) & restBits)
            {
                int sub = t | anchor;
                double rc = routeCost[sub];
                if (rc != INF)
                {
                    int rest = mask ^ sub;
                    double prev = best[k - 1][rest];
                    if (prev != INF)
                    {
                        double cand = prev + rc;
                        if (cand < best[k][mask])
                        {
                            best[k][mask] = cand;
                            chosen[k][mask] = sub;
                        }
                    }
                }
                if (t == 0) break;
            }
        }
    }
    double bestCost = INF;
    int bestK = -1;
    // Guard the floating-point ceiling before converting to int.  In particular
    // totalDemand==0 with a tiny positive capacity would otherwise compute a
    // huge negative value and make the double-to-int conversion undefined.
    int kmin = 1;
    if (capacity > 0.0 && totalDemand > 1e-9)
    {
        double requiredRoutes = ceil((totalDemand - 1e-9) / capacity);
        if (requiredRoutes > (double)kmax) kmin = kmax;
        else if (requiredRoutes > 1.0) kmin = (int)requiredRoutes;
    }
    for (int k = kmin; k <= kmax; ++k)     // volume lower bound prunes final candidates
        if (best[k][S - 1] < bestCost) { bestCost = best[k][S - 1]; bestK = k; }
    if (bestK < 0 || bestCost == INF)
    {
        res.note = "INFEASIBLE: no capacity-feasible assignment exists (exact search)";
        return res;
    }

    res.totalCost = bestCost;
    res.routes.resize(K);
    res.loads.assign(K, 0.0);
    int mask = S - 1;
    int k = bestK;
    int slot = 0;
    while (k > 0)
    {
        int sub = chosen[k][mask];
        res.routes[slot] = buildRouteFromMask(sub, routeEnd[sub], parent, m);
        double ld = 0.0;
        for (int i = 0; i < m; ++i)
            if (sub & (1 << i)) ld += dem[i];
        res.loads[slot] = ld;
        mask ^= sub;
        --k;
        ++slot;
    }
    res.status = VRPStatus::ExactOptimal;
    res.note = "EXACT_OPTIMAL: Held-Karp route costs + canonical subset-partition DP";
    return res;
}

// ---------- heuristic CVRP: enhanced parallel Clarke-Wright savings ----------
// 1) Start with one route per customer; merge in decreasing positive saving
//    s(i,j)=d(1,i)+d(1,j)-d(i,j) while endpoints/capacity allow.  Merging is
//    continued even after routeCount <= K: using fewer than K vehicles is legal
//    and every accepted positive saving lowers total distance.
// 2) Polish each route with 2-opt.
// 3) Repeatedly apply first-improving inter-route relocate and swap moves,
//    each guarded by the capacity limit, until no improving move remains.
// The result is a feasible local-search heuristic, never a proof of optimality.
// Failure to reach <= K routes is reported as HEURISTIC_FAILED (not INFEASIBLE).
static inline double routeOrZeroCost(const vector<int>& r, const vector<vector<double> >& w)
{
    return r.empty() ? 0.0 : tourCost(r, w);
}

static inline bool polishRoute2Opt(vector<int>& r, const vector<vector<double> >& w)
{
    if (r.size() < 4) return false;          // fewer than two customers
    bool any = false;
    bool improved = true;
    while (improved)
    {
        improved = false;
        for (int i = 1; i <= (int)r.size() - 3; ++i)
        {
            for (int j = i + 1; j <= (int)r.size() - 2; ++j)
            {
                int a = r[i - 1], b = r[i], c = r[j], d = r[j + 1];
                if (w[a][c] + w[b][d] + 1e-12 < w[a][b] + w[c][d])
                {
                    reverse(r.begin() + i, r.begin() + j + 1);
                    improved = true;
                    any = true;
                }
            }
        }
    }
    return any;
}

// Or-opt: relocate a consecutive chain of 1..3 customers (either orientation)
// to another position of the same closed tour.  First-improvement descent.
static inline bool improveTourOrOpt(vector<int>& tour, const vector<vector<double> >& w)
{
    int customers = (int)tour.size() - 2;    // tour = [1, customers..., 1]
    if (customers < 2) return false;
    bool any = false;
    double bestCost = tourCost(tour, w);
    bool restart = true;
    while (restart)
    {
        restart = false;
        int maxLen = customers - 1 < 3 ? customers - 1 : 3;
        for (int len = 1; len <= maxLen && !restart; ++len)
        {
            for (int i = 1; i + len - 1 <= customers && !restart; ++i)
            {
                vector<int> rem;
                rem.reserve(tour.size() - len);
                for (int k = 0; k < (int)tour.size(); ++k)
                    if (k < i || k >= i + len) rem.push_back(tour[k]);
                for (int rev = 0; rev < (len > 1 ? 2 : 1) && !restart; ++rev)
                {
                    vector<int> chain;
                    for (int t = 0; t < len; ++t) chain.push_back(tour[i + t]);
                    if (rev) reverse(chain.begin(), chain.end());
                    for (int p = 1; p < (int)rem.size() && !restart; ++p)
                    {
                        vector<int> cand;
                        cand.reserve(rem.size() + chain.size());
                        for (int k = 0; k < (int)rem.size(); ++k)
                        {
                            if (k == p)
                                for (int t = 0; t < (int)chain.size(); ++t) cand.push_back(chain[t]);
                            cand.push_back(rem[k]);
                        }
                        double c = tourCost(cand, w);
                        if (c + 1e-12 < bestCost)
                        {
                            tour.swap(cand);
                            bestCost = c;
                            any = true;
                            restart = true;
                        }
                    }
                }
            }
        }
    }
    return any;
}

// Generalized inter-route Or-opt relocate: move a chain of 1..3 consecutive
// customers (either orientation) from route a to any insertion position of
// route b, respecting capacity.  First-improvement; returns true after one move.
static inline bool relocateOnce(vector<vector<int> >& routes, vector<double>& loads,
                                const vector<double>& dem, double capacity,
                                const vector<vector<double> >& w)
{
    int K = (int)routes.size();
    for (int len = 1; len <= 3; ++len)
    {
        for (int a = 0; a < K; ++a)
        {
            if (routes[a].empty()) continue;
            int customers = (int)routes[a].size() - 2;
            for (int pa = 1; pa + len - 1 <= customers; ++pa)
            {
                vector<int> chain(routes[a].begin() + pa, routes[a].begin() + pa + len);
                double need = 0.0;
                for (int t = 0; t < len; ++t) need += dem[chain[t] - 2];
                vector<int> na;
                na.reserve(routes[a].size() - len);
                for (int k = 0; k < (int)routes[a].size(); ++k)
                    if (k < pa || k >= pa + len) na.push_back(routes[a][k]);
                if (na.size() == 2) na.clear();     // only depot-duplicates remain -> unused
                for (int b = 0; b < K; ++b)
                {
                    if (b == a) continue;
                    if (loads[b] + need > capacity + 1e-9) continue;
                    vector<int> nb = routes[b].empty() ? vector<int>{1, 1} : routes[b];
                    double oldCost = routeOrZeroCost(routes[a], w) + routeOrZeroCost(routes[b], w);
                    for (int rev = 0; rev < (len > 1 ? 2 : 1); ++rev)
                    {
                        vector<int> ch = chain;
                        if (rev) reverse(ch.begin(), ch.end());
                        for (int pb = 1; pb < (int)nb.size(); ++pb)
                        {
                            vector<int> cand;
                            cand.reserve(nb.size() + ch.size());
                            for (int i = 0; i < (int)nb.size(); ++i)
                            {
                                if (i == pb)
                                    for (int t = 0; t < (int)ch.size(); ++t) cand.push_back(ch[t]);
                                cand.push_back(nb[i]);
                            }
                            double newCost = routeOrZeroCost(na, w) + tourCost(cand, w);
                            if (newCost + 1e-12 < oldCost)
                            {
                                routes[a] = na;
                                routes[b] = cand;
                                loads[a] -= need;
                                loads[b] += need;
                                if (routes[a].empty()) loads[a] = 0.0;
                                return true;
                            }
                        }
                    }
                }
            }
        }
    }
    return false;
}

static inline bool swapOnce(vector<vector<int> >& routes, vector<double>& loads,
                            const vector<double>& dem, double capacity,
                            const vector<vector<double> >& w)
{
    int K = (int)routes.size();
    for (int a = 0; a < K; ++a)
    {
        if (routes[a].empty()) continue;
        for (int b = a + 1; b < K; ++b)
        {
            if (routes[b].empty()) continue;
            for (int pa = 1; pa + 1 < (int)routes[a].size(); ++pa)
                for (int pb = 1; pb + 1 < (int)routes[b].size(); ++pb)
                {
                    int ca = routes[a][pa], cb = routes[b][pb];
                    double da = dem[ca - 2], db = dem[cb - 2];
                    double la = loads[a] - da + db;
                    double lb = loads[b] - db + da;
                    if (la > capacity + 1e-9 || lb > capacity + 1e-9) continue;
                    vector<int> na = routes[a], nb = routes[b];
                    na[pa] = cb;
                    nb[pb] = ca;
                    double oldCost = tourCost(routes[a], w) + tourCost(routes[b], w);
                    double newCost = tourCost(na, w) + tourCost(nb, w);
                    if (newCost + 1e-12 < oldCost)
                    {
                        routes[a] = na;
                        routes[b] = nb;
                        loads[a] = la;
                        loads[b] = lb;
                        return true;
                    }
                }
        }
    }
    return false;
}

// 2-opt*: exchange the tails of two routes after cut positions i and j.
// NewA = A[0..i] + B[j+1..end], NewB = B[0..j] + A[i+1..end].
// This can relocate several customers between vehicles in one move and is
// particularly useful for CVRP; capacity is recomputed before accepting.
static inline bool twoOptStarOnce(vector<vector<int> >& routes, vector<double>& loads,
                                  const vector<double>& dem, double capacity,
                                  const vector<vector<double> >& w)
{
    int K = (int)routes.size();
    for (int a = 0; a < K; ++a)
    {
        if (routes[a].empty()) continue;
        for (int b = a + 1; b < K; ++b)
        {
            if (routes[b].empty()) continue;
            const vector<int>& A = routes[a];
            const vector<int>& B = routes[b];
            double oldCost = tourCost(A, w) + tourCost(B, w);
            for (int i = 1; i + 1 < (int)A.size(); ++i)
                for (int j = 1; j + 1 < (int)B.size(); ++j)
                {
                    vector<int> na, nb;
                    na.reserve(A.size() + B.size());
                    nb.reserve(A.size() + B.size());
                    for (int t = 0; t <= i; ++t) na.push_back(A[t]);
                    for (int t = j + 1; t < (int)B.size(); ++t) na.push_back(B[t]);
                    for (int t = 0; t <= j; ++t) nb.push_back(B[t]);
                    for (int t = i + 1; t < (int)A.size(); ++t) nb.push_back(A[t]);
                    if (na.size() < 3 || nb.size() < 3) continue; // each keeps >=1 customer? optional; allow empty route? skip empty to avoid no-customer route
                    double la = 0.0, lb = 0.0;
                    for (int t = 1; t + 1 < (int)na.size(); ++t) la += dem[na[t] - 2];
                    for (int t = 1; t + 1 < (int)nb.size(); ++t) lb += dem[nb[t] - 2];
                    if (la > capacity + 1e-9 || lb > capacity + 1e-9) continue;
                    double newCost = tourCost(na, w) + tourCost(nb, w);
                    if (newCost + 1e-12 < oldCost)
                    {
                        routes[a] = na;
                        routes[b] = nb;
                        loads[a] = la;
                        loads[b] = lb;
                        return true;
                    }
                }
        }
    }
    return false;
}

// Build one Clarke-Wright solution for a given route-shape parameter lambda:
// s_lambda(i,j) = d(0,i)+d(0,j)-lambda*d(i,j).  Returns false when this merge
// order needs more than K routes (heuristic failure, not a proof).
static inline bool buildSavingsForLambda(const vector<vector<double> >& w,
                                         const vector<double>& dem, int K,
                                         double capacity, double lambda,
                                         vector<vector<int> >& outRoutes,
                                         vector<double>& outLoads)
{
    int m = (int)dem.size();
    vector<vector<int> > routes(m);
    vector<double> load(m, 0.0);
    vector<int> routeOf(m);
    vector<char> active(m, 0);
    for (int i = 0; i < m; ++i)
    {
        routes[i].push_back(i + 2);
        load[i] = dem[i];
        routeOf[i] = i;
        active[i] = 1;
    }
    int routeCount = m;
    struct Sav { double s; int i, j; };
    vector<Sav> sv;
    for (int i = 0; i < m; ++i)
        for (int j = i + 1; j < m; ++j)
        {
            double s = w[1][i + 2] + w[1][j + 2] - lambda * w[i + 2][j + 2];
            if (s > 1e-12)
            {
                Sav e; e.s = s; e.i = i; e.j = j;
                sv.push_back(e);
            }
        }
    struct SavCmp
    {
        bool operator()(const Sav& a, const Sav& b) const
        {
            if (a.s != b.s) return a.s > b.s;
            if (a.i != b.i) return a.i < b.i;
            return a.j < b.j;
        }
    };
    sort(sv.begin(), sv.end(), SavCmp());
    // Continue through all positive savings; using fewer than K routes is legal.
    for (size_t k = 0; k < sv.size() && routeCount > 1; ++k)
    {
        int i = sv[k].i, j = sv[k].j;
        int ri = routeOf[i], rj = routeOf[j];
        if (ri == rj) continue;
        if (load[ri] + load[rj] > capacity + 1e-9) continue;
        vector<int>& A = routes[ri];
        vector<int>& B = routes[rj];
        bool iAtEnd = (A.back() == i + 2 || A.front() == i + 2);
        bool jAtEnd = (B.back() == j + 2 || B.front() == j + 2);
        if (!iAtEnd || !jAtEnd) continue;
        if (A.back() != i + 2) reverse(A.begin(), A.end());
        if (B.front() != j + 2) reverse(B.begin(), B.end());
        for (size_t t = 0; t < B.size(); ++t)
        {
            int cust = B[t];
            routeOf[cust - 2] = ri;
            A.push_back(cust);
        }
        load[ri] += load[rj];
        active[rj] = 0;
        B.clear();
        --routeCount;
    }
    if (routeCount > K) return false;
    outRoutes.assign(K, vector<int>());
    outLoads.assign(K, 0.0);
    int slot = 0;
    for (int r = 0; r < m; ++r)
    {
        if (!active[r]) continue;
        const vector<int>& R = routes[r];
        vector<int>& full = outRoutes[slot];
        full.push_back(1);
        for (size_t t = 0; t < R.size(); ++t) full.push_back(R[t]);
        full.push_back(1);
        outLoads[slot] = load[r];
        ++slot;
    }
    return true;
}

// Multi-start parameterized Clarke-Wright + variable-neighborhood descent.
// Starts: lambda in {0.4,0.6,0.8,1.0,1.2,1.5,2.0} (lambda=1 is classic savings).
// Each feasible start is polished to local optimality under:
//   intra-route 2-opt, Or-opt chains of 1..3 customers (both orientations),
//   inter-route Or-opt relocate (chains 1..3), swap(1,1), 2-opt* tail exchange.
// Returns the best feasible solution found. Still heuristic: no optimality or
// approximation-ratio guarantee. Failure on all starts => HeuristicFailed.
inline VRPResult solveVRPSavings(arrayWGraph<double>& g, const vector<double>& demand,
                                 int K, double capacity)
{
    int n = g.numberOfVertices();
    int m = n - 1;
    VRPResult res;
    res.totalCost = numeric_limits<double>::infinity();
    res.status = VRPStatus::HeuristicFailed;
    res.note = "HEURISTIC_FAILED: all multi-start savings/local-search runs used more than K routes; infeasibility is NOT proven";
    if (K < 1) throw illegalParameterValue("VRP: K must be >= 1");
    if (m < 0) throw illegalParameterValue("VRP: invalid number of vertices");
    if ((int)demand.size() < n + 1)
        throw illegalParameterValue("VRP: demand array is too short");
    if (m == 0)
    {
        res.totalCost = 0.0;
        res.routes.resize(K);
        res.loads.assign(K, 0.0);
        res.status = VRPStatus::HeuristicFeasible;
        res.note = "HEURISTIC_FEASIBLE: no customers, empty solution";
        return res;
    }

    vector<vector<double> > w = weightMatrix(g);
    requireComplete(w, "solveVRPSavings");
    vector<double> dem(m);
    double totalDemand = 0.0;
    for (int i = 0; i < m; ++i)
    {
        dem[i] = demand[i + 2];
        if (dem[i] < 0.0) throw illegalParameterValue("VRP: negative demand");
        if (dem[i] > capacity + 1e-9)
        {
            res.status = VRPStatus::Infeasible;
            res.note = "INFEASIBLE: a single customer exceeds vehicle capacity";
            return res;
        }
        totalDemand += dem[i];
    }
    if (capacity < 0.0 || totalDemand > K * capacity + 1e-9)
    {
        res.status = VRPStatus::Infeasible;
        res.note = "INFEASIBLE: total demand exceeds K*capacity (proven lower bound)";
        return res;
    }

    res.lowerBound = vrpDegreeLowerBound(w);
    res.startsTried = 7;
    const double lambdas[7] = {0.4, 0.6, 0.8, 1.0, 1.2, 1.5, 2.0};
    double bestCost = numeric_limits<double>::infinity();
    vector<vector<int> > bestRoutes;
    vector<double> bestLoads;
    int foundStarts = 0;

    for (int li = 0; li < 7; ++li)
    {
        vector<vector<int> > curRoutes;
        vector<double> curLoads;
        if (!buildSavingsForLambda(w, dem, K, capacity, lambdas[li], curRoutes, curLoads))
            continue;
        ++foundStarts;

        // Descend until no move in any built-in neighborhood improves cost.
        bool changed = true;
        while (changed)
        {
            changed = false;
            for (int k = 0; k < K; ++k)
            {
                if (curRoutes[k].empty()) continue;
                bool intra = true;
                while (intra)
                {
                    intra = false;
                    if (polishRoute2Opt(curRoutes[k], w)) { intra = true; changed = true; }
                    if (improveTourOrOpt(curRoutes[k], w)) { intra = true; changed = true; }
                }
            }
            if (relocateOnce(curRoutes, curLoads, dem, capacity, w)) { changed = true; continue; }
            if (swapOnce(curRoutes, curLoads, dem, capacity, w)) { changed = true; continue; }
            if (twoOptStarOnce(curRoutes, curLoads, dem, capacity, w)) { changed = true; continue; }
        }

        double total = 0.0;
        for (int k = 0; k < K; ++k)
            if (!curRoutes[k].empty()) total += tourCost(curRoutes[k], w);
        if (total + 1e-12 < bestCost)
        {
            bestCost = total;
            bestRoutes.swap(curRoutes);
            bestLoads.swap(curLoads);
        }
    }

    if (foundStarts == 0)
        return res;                        // HeuristicFailed, note already set

    res.startsFeasible = foundStarts;
    res.totalCost = bestCost;
    res.routes.swap(bestRoutes);
    res.loads.swap(bestLoads);
    res.status = VRPStatus::HeuristicFeasible;
    res.note = "HEURISTIC_FEASIBLE: multi-start parameterized Clarke-Wright + 2-opt + Or-opt + relocate/swap/2-opt*; optimality not guaranteed";
    return res;
}

#endif
