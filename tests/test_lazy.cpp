// test_lazy.cpp
// Tests for lazy rebuild (dirty flag) behaviour of arrayWGraph.
// Build:
//   g++ -std=c++11 -Wall -Wextra -I src -I src/sahni tests/test_lazy.cpp -o build/test_lazy.exe

#include <iostream>
#include <cmath>
#include "arrayWGraph.h"

using namespace std;

static int checks = 0, failures = 0;
#define CHECK(cond) \
    do { ++checks; if (!(cond)) { ++failures; \
        cout << "FAIL line " << __LINE__ << ": " #cond << endl; } } while (0)

int main()
{
    arrayWGraph<double> g(4);
    CHECK(g.rebuildsDone() == 0);

    // three inserts: no rebuild yet
    g.insertEdge(new weightedEdge<double>(1, 2, 1.0));
    g.insertEdge(new weightedEdge<double>(2, 3, 2.0));
    g.insertEdge(new weightedEdge<double>(3, 4, 3.0));
    CHECK(g.numberOfEdges() == 3);
    CHECK(g.rebuildsDone() == 0);

    // first query triggers exactly one rebuild
    CHECK(g.degree(1) == 1);
    CHECK(g.rebuildsDone() == 1);
    CHECK(g.existsEdge(1, 4) == false);
    CHECK(g.rebuildsDone() == 1);          // no extra rebuild

    // insert then query -> one more rebuild
    g.insertEdge(new weightedEdge<double>(1, 4, 4.0));
    CHECK(g.rebuildsDone() == 1);          // still lazy
    CHECK(g.existsEdge(4, 1) == true);
    CHECK(g.rebuildsDone() == 2);

    // erase then query
    g.eraseEdge(1, 4);
    CHECK(g.rebuildsDone() == 2);
    CHECK(g.degree(1) == 1);
    CHECK(g.rebuildsDone() == 3);

    // duplicate insert updates weight; iterator sees the new weight
    g.insertEdge(new weightedEdge<double>(1, 2, 9.5));
    CHECK(g.numberOfEdges() == 3);
    vertexIterator<double>* it = g.iterator(1);
    int to; double w; bool found = false;
    while ((to = it->next(w)) != 0)
        if (to == 2 && fabs(w - 9.5) < 1e-9) found = true;
    delete it;
    CHECK(found);

    // flush(): explicit rebuild, then no redundant rebuild
    int before = g.rebuildsDone();
    g.insertEdge(new weightedEdge<double>(2, 4, 5.0));
    g.flush();
    CHECK(g.rebuildsDone() == before + 1);
    g.flush();
    CHECK(g.rebuildsDone() == before + 1);

    // buildFromEdges is lazy as well
    arrayWGraph<int> b(5);
    int u[4] = {1, 2, 3, 4};
    int v[4] = {2, 3, 4, 5};
    int bw[4] = {10, 20, 30, 40};
    int beforeB = b.rebuildsDone();
    b.buildFromEdges(4, u, v, bw);
    CHECK(b.numberOfEdges() == 4);
    CHECK(b.rebuildsDone() == beforeB);
    CHECK(b.existsEdge(1, 2) == true);
    CHECK(b.rebuildsDone() == beforeB + 1);

    // copy keeps all structure correct (rebuild happens inside copy)
    arrayWGraph<int> c(b);
    CHECK(c.numberOfEdges() == 4 && c.existsEdge(3, 4));
    CHECK(c.connected());

    // clear is lazy and empties graph on next query
    int beforeC = b.rebuildsDone();
    b.clear();
    CHECK(b.numberOfEdges() == 0);
    CHECK(b.rebuildsDone() == beforeC);
    CHECK(b.degree(1) == 0);
    CHECK(b.rebuildsDone() == beforeC + 1);

    cout << "lazy checks: " << checks << ", failures: " << failures << endl;
    return failures == 0 ? 0 : 1;
}
