// bench_micro.cpp -- microbenchmarks for the optimized arrayWGraph.
// Measures (median of repeated runs, after warm-up):
//   1) pure weight updates on a clean graph (hash lookup + O(1) weight write,
//      zero adjacency rebuilds),
//   2) alternating topology insert -> read latency under Lazy / Eager / Adaptive.
// Build:
//   g++ -std=c++11 -O2 -Wall -Wextra -I src -I src/sahni bench/bench_micro.cpp -o build/bench_micro.exe
#include <iostream>
#include <vector>
#include <set>
#include <algorithm>
#include <chrono>
#include <iomanip>
#include <cstdlib>
#include "arrayWGraph.h"

using namespace std;
typedef chrono::steady_clock Clock;
typedef arrayWGraph<double> Graph;

static double msSince(Clock::time_point t0)
{
    return chrono::duration_cast<chrono::duration<double, milli> >(Clock::now() - t0).count();
}

struct Work
{
    int n, m;
    vector<int> u, v;
    vector<double> w;
    vector<pair<int, int> > extra;
};

static Work makeWork(int n, int extraEdges)
{
    Work work;
    work.n = n;
    srand(20261222u);
    // connected base graph: random tree (n-1 edges)
    for (int x = 2; x <= n; ++x)
    {
        int p = 1 + rand() % (x - 1);
        work.u.push_back(p < x ? p : x);
        work.v.push_back(p < x ? x : p);
        work.w.push_back(1.0 + (rand() % 1000) / 10.0);
    }
    work.m = (int)work.u.size();
    set<pair<int, int> > used;
    for (int i = 0; i < work.m; ++i) used.insert(make_pair(work.u[i], work.v[i]));
    while ((int)work.extra.size() < extraEdges)
    {
        int a = 1 + rand() % n, b = 1 + rand() % n;
        if (a == b) continue;
        if (a > b) swap(a, b);
        if (used.count(make_pair(a, b))) continue;
        used.insert(make_pair(a, b));
        work.extra.push_back(make_pair(a, b));
    }
    return work;
}

// Pure weight updates: every update targets an existing base edge and reads
// through a newly obtained iterator every READ_EVERY updates to force reads.
static double weightUpdateTrial(const Work& work, int updates, int& deltaRebuilds)
{
    Graph g(work.n);
    g.buildFromEdges(work.m, &work.u[0], &work.v[0], &work.w[0]);
    g.flush();
    int before = g.rebuildsDone();
    Clock::time_point t0 = Clock::now();
    volatile double sink = 0.0;
    for (int it = 0; it < updates; ++it)
    {
        int e = it % work.m;
        g.insertEdge(work.u[e], work.v[e], work.w[e] + 0.001 * (it % 97));
        if (it % 16 == 0)
        {
            int vertex = 1 + (work.u[e] % work.n);
            vertexIterator<double>* iter = g.iterator(vertex);
            int to; double wt; double acc = 0.0;
            while ((to = iter->next(wt)) != 0) acc += wt;
            delete iter;
            sink += acc;
        }
    }
    double ms = msSince(t0);
    (void)sink;
    deltaRebuilds = g.rebuildsDone() - before;
    return ms;
}

// Alternating workload: one topology insertion followed immediately by a
// degree read, repeated extra.size() times.  No edges are erased, so each
// insertion is guaranteed to change topology.
static double alternatingTrial(const Work& work, Graph::RebuildPolicy policy,
                               int& rebuilds, Graph::RebuildPolicy& finalPolicy)
{
    Graph g(work.n, policy);
    g.buildFromEdges(work.m, &work.u[0], &work.v[0], &work.w[0]);
    g.flush();
    int before = g.rebuildsDone();
    volatile long long sink = 0;
    Clock::time_point t0 = Clock::now();
    for (size_t i = 0; i < work.extra.size(); ++i)
    {
        int a = work.extra[i].first, b = work.extra[i].second;
        g.insertEdge(a, b, 1.0 + 0.01 * (double)i);
        sink += g.degree(1 + (int)(i % work.n));      // read immediately after write
    }
    double ms = msSince(t0);
    (void)sink;
    rebuilds = g.rebuildsDone() - before;
    finalPolicy = g.rebuildPolicy();
    return ms;
}

static double median3(double a, double b, double c)
{
    if (a > b) swap(a, b);
    if (b > c) swap(b, c);
    if (a > b) swap(a, b);
    return b;
}

static const char* policyName(Graph::RebuildPolicy p)
{
    switch (p)
    {
        case Graph::RebuildPolicy::Lazy: return "Lazy";
        case Graph::RebuildPolicy::Eager: return "Eager";
        case Graph::RebuildPolicy::Adaptive: return "Adaptive";
    }
    return "?";
}

int main()
{
    cout << fixed;
    Work work = makeWork(1000, 800);
    const int updates = 200000;
    int deltaRebuilds = 0;

    // Warm-up (discard) then median of three for both workloads.
    weightUpdateTrial(work, 20000, deltaRebuilds);
    double w1 = weightUpdateTrial(work, updates, deltaRebuilds);
    int dr1 = deltaRebuilds;
    double w2 = weightUpdateTrial(work, updates, deltaRebuilds);
    double w3 = weightUpdateTrial(work, updates, deltaRebuilds);
    double wMed = median3(w1, w2, w3);
    cout << setprecision(1)
         << "weight_update_ms_per_run," << wMed
         << ",updates," << updates
         << ",ns_per_update," << (wMed * 1e6 / updates)
         << ",rebuilds_during_updates," << dr1
         << ",base_vertices," << work.n << ",base_edges," << work.m << "\n";

    typedef Graph::RebuildPolicy P;
    P policies[3] = {P::Lazy, P::Eager, P::Adaptive};
    for (int pi = 0; pi < 3; ++pi)
    {
        int rb = 0, rbKeep = 0;
        P finalPol = policies[pi];
        alternatingTrial(work, policies[pi], rb, finalPol); // warm-up
        double a1 = alternatingTrial(work, policies[pi], rb, finalPol);
        int r1 = rb;
        double a2 = alternatingTrial(work, policies[pi], rb, finalPol);
        double a3 = alternatingTrial(work, policies[pi], rb, finalPol);
        rbKeep = r1;
        double med = median3(a1, a2, a3);
        cout << "alternating_policy," << policyName(policies[pi])
             << ",median_ms," << med
             << ",topology_writes," << work.extra.size()
             << ",rebuilds_during_loop," << rbKeep
             << ",final_policy," << policyName(finalPol) << "\n";
    }
    return 0;
}
