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
    const double INF = numeric_limits<double>::infinity();
    int S = 1 << m;
    vector<double> dp((size_t)S * m, INF);
    vector<int> parent((size_t)S * m, -1);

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
                    parent[(size_t)nm * m + k] = j;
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
        int prev = parent[(size_t)mask * m + curJ];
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

// ---------- heuristic: nearest neighbour + 2-opt ----------
inline TSPResult solveTSPNN2Opt(arrayWGraph<double>& g)
{
    int n = g.numberOfVertices();
    TSPResult res;
    if (n <= 1) { if (n == 1) res.tour.push_back(1); return res; }

    vector<vector<double> > w = weightMatrix(g);
    const double INF = numeric_limits<double>::infinity();
    vector<char> used(n + 1, 0);
    vector<int> tour;
    tour.reserve(n + 1);
    int cur = 1;
    used[1] = 1;
    tour.push_back(1);
    for (int step = 1; step < n; ++step)
    {
        int best = -1;
        double bd = INF;
        for (int v = 2; v <= n; ++v)
            if (!used[v] && w[cur][v] < bd) { bd = w[cur][v]; best = v; }
        used[best] = 1;
        tour.push_back(best);
        cur = best;
    }
    tour.push_back(1);

    bool improved = true;
    while (improved)
    {
        improved = false;
        for (int i = 1; i <= n - 2; ++i)
        {
            for (int j = i + 1; j <= n - 1; ++j)
            {
                int a = tour[i - 1], b = tour[i];
                int c = tour[j], d = tour[j + 1];
                if (w[a][c] + w[b][d] + 1e-12 < w[a][b] + w[c][d])
                {
                    reverse(tour.begin() + i, tour.begin() + j + 1);
                    improved = true;
                }
            }
        }
    }

    res.tour = tour;
    res.cost = tourCost(tour, w);
    return res;
}

// ---------- small CVRP: exact assignment enumeration + Held-Karp routes ----------
struct VRPResult
{
    double totalCost;                  // +inf if infeasible
    vector<vector<int> > routes;       // per vehicle; empty vector = unused vehicle
    vector<double> loads;
    VRPResult() : totalCost(0.0) {}
};

static inline vector<int> buildRouteFromMask(int mask, int endJ,
                                             const vector<int>& parent, int m)
{
    vector<int> order;
    int cur = endJ;
    while (mask != 0)
    {
        order.push_back(cur + 2);
        int prev = parent[(size_t)mask * m + cur];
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

static inline void vrpAssignDfs(int idx, int m, int K, const vector<double>& dem,
                                double capacity, vector<int>& maskOf,
                                vector<double>& load, const vector<double>& routeCost,
                                double& best, vector<int>& bestMasks)
{
    if (idx == m)
    {
        double tot = 0.0;
        for (int k = 0; k < K; ++k)
            tot += routeCost[maskOf[k]];
        if (tot < best)
        {
            best = tot;
            bestMasks = maskOf;
        }
        return;
    }
    for (int k = 0; k < K; ++k)
    {
        if (load[k] + dem[idx] <= capacity + 1e-9)
        {
            load[k] += dem[idx];
            maskOf[k] |= (1 << idx);
            vrpAssignDfs(idx + 1, m, K, dem, capacity, maskOf, load,
                         routeCost, best, bestMasks);
            maskOf[k] ^= (1 << idx);
            load[k] -= dem[idx];
        }
    }
}

// demand is 1-based (size n+1); demand[1] (depot) is ignored.
// K vehicles of capacity Q; exact for small m <= 14 customers.
inline VRPResult solveVRP(arrayWGraph<double>& g, const vector<double>& demand,
                          int K, double capacity)
{
    int n = g.numberOfVertices();
    int m = n - 1;
    VRPResult res;
    res.totalCost = numeric_limits<double>::infinity();
    if (m <= 0) { res.totalCost = 0.0; res.routes.resize(K); res.loads.assign(K, 0.0); return res; }
    if (m > 14)
        throw illegalParameterValue("VRP: number of customers must be <= 14");
    if (K < 1) throw illegalParameterValue("VRP: K must be >= 1");

    vector<vector<double> > w = weightMatrix(g);
    const double INF = numeric_limits<double>::infinity();
    int S = 1 << m;

    vector<double> dem(m);
    double totalDemand = 0.0;
    for (int i = 0; i < m; ++i)
    {
        dem[i] = demand[i + 2];
        if (dem[i] < 0) throw illegalParameterValue("VRP: negative demand");
        totalDemand += dem[i];
    }
    if (totalDemand > K * capacity + 1e-9)
        return res;   // infeasible

    // Held-Karp over customers for all subset route costs (depot 1 start/end)
    vector<double> dp((size_t)S * m, INF);
    vector<int> parent((size_t)S * m, -1);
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
                    parent[(size_t)nm * m + k] = j;
                }
            }
        }
    }
    vector<double> routeCost(S, INF);
    vector<int> routeEnd(S, -1);
    routeCost[0] = 0.0;
    for (int mask = 1; mask < S; ++mask)
    {
        for (int j = 0; j < m; ++j)
        {
            if (!(mask & (1 << j))) continue;
            double tot = dp[(size_t)mask * m + j] + w[j + 2][1];
            if (tot < routeCost[mask]) { routeCost[mask] = tot; routeEnd[mask] = j; }
        }
    }

    vector<int> maskOf(K, 0);
    vector<double> load(K, 0.0);
    double best = INF;
    vector<int> bestMasks;
    vrpAssignDfs(0, m, K, dem, capacity, maskOf, load, routeCost, best, bestMasks);
    if (best == INF)
        return res;

    res.totalCost = best;
    res.routes.resize(K);
    res.loads.assign(K, 0.0);
    for (int k = 0; k < K; ++k)
    {
        if (bestMasks[k] == 0) continue;
        res.routes[k] = buildRouteFromMask(bestMasks[k], routeEnd[bestMasks[k]], parent, m);
        double ld = 0.0;
        for (int i = 0; i < m; ++i)
            if (bestMasks[k] & (1 << i)) ld += dem[i];
        res.loads[k] = ld;
    }
    return res;
}


// ---------- heuristic CVRP: Clarke-Wright savings (parallel) ----------
// Works for larger m (no 2^m DP); routes start at each customer and are merged
// greedily by savings s(i,j) = d(1,i)+d(1,j)-d(i,j), respecting capacity Q.
// K is the allowed vehicle count: merges continue only while the route count
// is > K; at the end if routes still exceed K the instance is reported infeasible.
inline VRPResult solveVRPSavings(arrayWGraph<double>& g, const vector<double>& demand,
                                 int K, double capacity)
{
    int n = g.numberOfVertices();
    int m = n - 1;
    VRPResult res;
    res.totalCost = numeric_limits<double>::infinity();
    if (m <= 0) { res.totalCost = 0.0; res.routes.resize(K); res.loads.assign(K, 0.0); return res; }
    if (K < 1) throw illegalParameterValue("VRP: K must be >= 1");

    vector<vector<double> > w = weightMatrix(g);
    vector<double> dem(m);
    double totalDemand = 0.0;
    for (int i = 0; i < m; ++i)
    {
        dem[i] = demand[i + 2];
        if (dem[i] < 0) throw illegalParameterValue("VRP: negative demand");
        totalDemand += dem[i];
    }
    if (totalDemand > K * capacity + 1e-9)
        return res;

    vector<vector<int> > routes(m);      // routes[rid] = ordered customer vertices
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
            double s = w[1][i + 2] + w[1][j + 2] - w[i + 2][j + 2];
            if (s > 1e-12)
            {
                Sav e; e.s = s; e.i = i; e.j = j;
                sv.push_back(e);
            }
        }
    // insertion sort descending by saving (m is small enough for heuristic use)
    for (size_t a = 1; a < sv.size(); ++a)
    {
        Sav key = sv[a];
        size_t b = a;
        while (b > 0 && sv[b - 1].s < key.s)
        {
            sv[b] = sv[b - 1];
            --b;
        }
        sv[b] = key;
    }

    for (size_t k = 0; k < sv.size() && routeCount > K; ++k)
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

        // orient A so that i is at the back, B so that j is at the front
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

    if (routeCount > K)
        return res;                      // cannot fit in K vehicles

    res.routes.resize(K);
    res.loads.assign(K, 0.0);
    double total = 0.0;
    int slot = 0;
    for (int r = 0; r < m; ++r)
    {
        if (!active[r]) continue;
        vector<int>& R = routes[r];
        vector<int> full;
        full.push_back(1);
        for (size_t t = 0; t < R.size(); ++t) full.push_back(R[t]);
        full.push_back(1);
        res.routes[slot] = full;
        res.loads[slot] = load[r];
        total += tourCost(full, w);
        ++slot;
    }
    res.totalCost = total;
    return res;
}

#endif
