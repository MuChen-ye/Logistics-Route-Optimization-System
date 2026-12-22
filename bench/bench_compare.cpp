// bench_compare.cpp
// Compare three representations of an undirected weighted graph on the SAME
// random sparse graph:
//   arrayWGraph<T>      (A's adjacency-array implementation)
//   adjacencyWGraph<T>  (textbook adjacency matrix)
//   linkedWGraph<T>     (textbook linked adjacency list)
// Output: CSV on stdout (one row per graph size), verification on stderr.
//
// Build:
//   g++ -std=c++11 -O2 -I src -I src/sahni bench/bench_compare.cpp -o build/bench_compare.exe

#include <iostream>
#include <vector>
#include <set>
#include <cstdlib>
#include <iomanip>
#include <chrono>
#include "arrayWGraph.h"
#include "adjacencyWGraph.h"
#include "linkedWGraph.h"
#include "chainNode.h"
#include "graphChain.h"

using namespace std;

struct E { int u, v; double w; };

static vector<E> genGraph(int n, int m, unsigned seed)
{
    srand(seed);
    vector<E> es;
    set<pair<int, int> > used;

    // spanning tree first, so the graph is connected
    for (int v = 2; v <= n; ++v)
    {
        int u = 1 + rand() % (v - 1);
        int a = u < v ? u : v;
        int b = u < v ? v : u;
        used.insert(make_pair(a, b));
        E e; e.u = a; e.v = b; e.w = 1.0 + (rand() % 1000) / 10.0;
        es.push_back(e);
    }
    while ((int)es.size() < m)
    {
        int a = 1 + rand() % n;
        int b = 1 + rand() % n;
        if (a == b) continue;
        int u = a < b ? a : b;
        int v = a < b ? b : a;
        if (used.count(make_pair(u, v))) continue;
        used.insert(make_pair(u, v));
        E e; e.u = u; e.v = v; e.w = 1.0 + (rand() % 1000) / 10.0;
        es.push_back(e);
    }
    return es;
}

static vector<pair<int, int> > genQueries(int n, int q, unsigned seed)
{
    srand(seed);
    vector<pair<int, int> > qs;
    for (int i = 0; i < q; ++i)
    {
        int a = 1 + rand() % n;
        int b = 1 + rand() % n;
        qs.push_back(make_pair(a, b));
    }
    return qs;
}

typedef chrono::steady_clock Clock;

static double msSince(Clock::time_point t0)
{
    return chrono::duration_cast<chrono::duration<double, milli> >(Clock::now() - t0).count();
}

struct Row
{
    double build_ms, exists_ms, degree_ms, traverse_ms;
    long long degSum;
    double wSum;
    long long hit;
};

template <class G>
static Row runOn(G& g, const vector<E>& es, const vector<pair<int, int> >& qs)
{
    Row r;
    const int RE_EXISTS = 10;
    const int RE_DEGREE = 10;
    const int RE_TRAVERSE = 5;

    Clock::time_point t0 = Clock::now();
    for (size_t i = 0; i < es.size(); ++i)
    {
        weightedEdge<double> e(es[i].u, es[i].v, es[i].w);
        g.insertEdge(&e);              // stack object: no heap ownership leak
    }
    r.build_ms = msSince(t0);

    long long hit = 0;
    t0 = Clock::now();
    for (int rep = 0; rep < RE_EXISTS; ++rep)
        for (size_t i = 0; i < qs.size(); ++i)
            if (g.existsEdge(qs[i].first, qs[i].second)) ++hit;
    r.exists_ms = msSince(t0) / RE_EXISTS;
    r.hit = hit / RE_EXISTS;

    long long ds = 0;
    t0 = Clock::now();
    for (int rep = 0; rep < RE_DEGREE; ++rep)
        for (int v = 1; v <= g.numberOfVertices(); ++v)
            ds += g.degree(v);
    r.degree_ms = msSince(t0) / RE_DEGREE;
    r.degSum = ds / RE_DEGREE;

    double ws = 0.0;
    t0 = Clock::now();
    for (int rep = 0; rep < RE_TRAVERSE; ++rep)
    {
        double pass = 0.0;
        for (int v = 1; v <= g.numberOfVertices(); ++v)
        {
            vertexIterator<double>* it = g.iterator(v);
            int u;
            double w;
            while ((u = it->next(w)) != 0)
                pass += w;
            delete it;
        }
        ws += pass;
    }
    r.traverse_ms = msSince(t0) / RE_TRAVERSE;
    r.wSum = ws / RE_TRAVERSE;
    return r;
}

int main()
{
    const int Q = 20000;
    int sizes[] = {100, 200, 400, 800, 1600};

    cout << "n,m,"
         << "build_array_ms,build_array_eager_ms,build_matrix_ms,build_linked_ms,"
         << "exists_array_ms,exists_matrix_ms,exists_linked_ms,"
         << "degree_array_ms,degree_matrix_ms,degree_linked_ms,"
         << "traverse_array_ms,traverse_matrix_ms,traverse_linked_ms,"
         << "mem_array_kb,mem_matrix_kb,mem_linked_kb" << endl;

    for (int si = 0; si < 5; ++si)
    {
        int n = sizes[si];
        int m = 2 * n;
        vector<E> es = genGraph(n, m, 20261221u + si);
        vector<pair<int, int> > qs = genQueries(n, Q, 777u + si);

        arrayWGraph<double>    ga(n);
        adjacencyWGraph<double> gm(n, 0.0);
        linkedWGraph<double>    gl(n);

        arrayWGraph<double> gae(n);
        Clock::time_point te0 = Clock::now();
        for (size_t i = 0; i < es.size(); ++i)
        {
            weightedEdge<double> e(es[i].u, es[i].v, es[i].w);
            gae.insertEdge(&e);
            gae.flush();                       // explicit rebuild after every insert (baseline)
        }
        double eagerMs = msSince(te0);

        Row ra = runOn(ga, es, qs);
        Row rm = runOn(gm, es, qs);
        Row rl = runOn(gl, es, qs);

        // correctness cross-check:
        //   sum of degrees = 2m ; each traversal adds each edge weight twice
        bool ok = (ra.degSum == 2LL * m) && (rm.degSum == 2LL * m) && (rl.degSum == 2LL * m);
        double refW = ra.wSum;
        double eps = 1e-6 * (refW + 1.0);
        ok = ok && (rm.wSum - refW < eps) && (refW - rm.wSum < eps)
                && (rl.wSum - refW < eps) && (refW - rl.wSum < eps);

        // rough memory estimates (bytes)
        double memArray  = arrayWGraph<double>::adjacencyMemoryBytes(n, m)
                         + arrayWGraph<double>::edgeListMemoryBytes(m);
        double memMatrix = 1.0 * (n + 1) * (n + 1) * sizeof(double)
                         + 1.0 * (n + 1) * sizeof(double*);
        double memLinked = 2.0 * m * sizeof(chainNode<wEdge<double> >)
                         + 1.0 * (n + 1) * sizeof(graphChain<wEdge<double> >);

        cout << fixed << setprecision(4)
             << n << "," << m << ","
             << ra.build_ms << "," << eagerMs << "," << rm.build_ms << "," << rl.build_ms << ","
             << ra.exists_ms << "," << rm.exists_ms << "," << rl.exists_ms << ","
             << ra.degree_ms << "," << rm.degree_ms << "," << rl.degree_ms << ","
             << ra.traverse_ms << "," << rm.traverse_ms << "," << rl.traverse_ms << ","
             << setprecision(1)
             << memArray / 1024.0 << "," << memMatrix / 1024.0 << "," << memLinked / 1024.0
             << endl;
        cerr << "n=" << n << " verify=" << (ok ? "OK" : "MISMATCH")
             << " degSum=" << ra.degSum << " wSum=" << ra.wSum
             << " hit=" << ra.hit << endl;
    }
    return 0;
}
