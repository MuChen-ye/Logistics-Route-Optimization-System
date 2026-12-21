// test_cycle_iter.cpp
// Verifies graph::cycleIterative(): agrees with recursive cycle() and with a
// union-find reference on random graphs; handles a long path (n = 5000).
// Build:
//   g++ -std=c++11 -O2 -Wall -Wextra -I src -I src/sahni tests/test_cycle_iter.cpp -o build/test_cycle_iter.exe

#include <iostream>
#include <cstdlib>
#include "arrayWGraph.h"

using namespace std;

static int checks = 0, failures = 0;
#define CHECK(cond) \
    do { ++checks; if (!(cond)) { ++failures; \
        cout << "FAIL line " << __LINE__ << ": " #cond << endl; } } while (0)

static void add(arrayWGraph<int>& g, int u, int v)
{
    g.insertEdge(new weightedEdge<int>(u, v, 1));
}

static int dsuFind(int* p, int x)
{
    while (p[x] != x) { p[x] = p[p[x]]; x = p[x]; }
    return x;
}

int main()
{
    // fixed cases: both versions must give the same answer
    {
        arrayWGraph<int> t(4);
        add(t, 1, 2); add(t, 2, 3); add(t, 3, 4);
        CHECK(t.cycle() == false && t.cycleIterative() == false);
        add(t, 1, 4);
        CHECK(t.cycle() == true && t.cycleIterative() == true);
    }
    {
        arrayWGraph<int> dis(9);
        add(dis, 1, 2); add(dis, 2, 3); add(dis, 4, 5);
        add(dis, 6, 7); add(dis, 7, 8); add(dis, 8, 9);
        CHECK(dis.cycleIterative() == false);
        add(dis, 9, 6);
        CHECK(dis.cycleIterative() == true);
    }
    {
        arrayWGraph<int> empty(0), single(1);
        CHECK(empty.cycleIterative() == false);
        CHECK(single.cycleIterative() == false);
    }

    // random graphs: recursive == iterative == union-find reference
    srand(20261221u);
    for (int tc = 0; tc < 100; ++tc)
    {
        int n = 2 + rand() % 9;          // 2..10 vertices
        arrayWGraph<int> g(n);
        int* p = new int[n + 1];
        for (int i = 1; i <= n; ++i) p[i] = i;
        bool refCycle = false;
        int m = rand() % (n * (n - 1) / 2 + 1);
        int added = 0, tries = 0;
        while (added < m && tries < 500)
        {
            ++tries;
            int u = 1 + rand() % n, v = 1 + rand() % n;
            if (u == v) continue;
            if (g.existsEdge(u, v)) continue;
            add(g, u, v);
            ++added;
            int ru = dsuFind(p, u), rv = dsuFind(p, v);
            if (ru == rv) refCycle = true;
            else p[ru] = rv;
        }
        bool rec = g.cycle();
        bool it = g.cycleIterative();
        CHECK(rec == refCycle);
        CHECK(it == refCycle);
        delete[] p;
    }

    // long path n = 5000 (iterative version must not depend on recursion depth)
    {
        const int n = 5000;
        int* u = new int[n];        // n-1 edges + 1 closing edge
        int* v = new int[n];
        int* w = new int[n];
        for (int i = 1; i <= n - 1; ++i)
        {
            u[i - 1] = i; v[i - 1] = i + 1; w[i - 1] = 1;
        }
        arrayWGraph<int> g(n);
        g.buildFromEdges(n - 1, u, v, w);
        CHECK(g.cycleIterative() == false);
        u[n - 1] = 1; v[n - 1] = n; w[n - 1] = 1;
        g.buildFromEdges(n, u, v, w);
        CHECK(g.cycleIterative() == true);
        delete[] u; delete[] v; delete[] w;
    }

    cout << "cycleIterative checks: " << checks << ", failures: " << failures << endl;
    return failures == 0 ? 0 : 1;
}
