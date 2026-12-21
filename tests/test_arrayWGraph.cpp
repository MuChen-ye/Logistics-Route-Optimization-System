// test_arrayWGraph.cpp
// Unit tests for arrayWGraph<T> (A's deliverable).
// Build (Dev-C++ MinGW64 g++ 4.9.2):
//   g++ -std=c++11 -I src -I src/sahni tests/test_arrayWGraph.cpp -o build/test_arrayWGraph.exe

#include <iostream>
#include <sstream>
#include <string>
#include <cmath>
#include "arrayWGraph.h"

using namespace std;

static int checks = 0;
static int failures = 0;

#define CHECK(cond) \
    do { ++checks; if (!(cond)) { ++failures; \
        cout << "FAIL line " << __LINE__ << ": " #cond << endl; } } while (0)

static bool closeTo(double a, double b) { return fabs(a - b) < 1e-9; }

int main()
{
    // ---------- empty / basic properties ----------
    arrayWGraph<double> empty(0);
    CHECK(empty.numberOfVertices() == 0);
    CHECK(empty.numberOfEdges() == 0);
    CHECK(empty.directed() == false);
    CHECK(empty.weighted() == true);

    // ---------- build a small weighted undirected graph ----------
    // 4 vertices, edges: (1,2,5) (1,3,2) (2,3,1) (3,4,7)
    arrayWGraph<double> g(4);
    g.insertEdge(new weightedEdge<double>(1, 2, 5.0));
    g.insertEdge(new weightedEdge<double>(1, 3, 2.0));
    g.insertEdge(new weightedEdge<double>(2, 3, 1.0));
    g.insertEdge(new weightedEdge<double>(3, 4, 7.0));

    CHECK(g.numberOfVertices() == 4);
    CHECK(g.numberOfEdges() == 4);
    CHECK(g.existsEdge(1, 2) && g.existsEdge(2, 1));   // undirected
    CHECK(g.existsEdge(1, 3) && g.existsEdge(3, 1));
    CHECK(g.existsEdge(2, 3) && g.existsEdge(3, 2));
    CHECK(g.existsEdge(3, 4) && g.existsEdge(4, 3));
    CHECK(!g.existsEdge(1, 4));
    CHECK(!g.existsEdge(0, 1));
    CHECK(!g.existsEdge(1, 5));

    CHECK(g.degree(1) == 2);
    CHECK(g.degree(2) == 2);
    CHECK(g.degree(3) == 3);
    CHECK(g.degree(4) == 1);
    CHECK(g.inDegree(3) == 3 && g.outDegree(3) == 3);  // undirected: equal

    // ---------- iterator: next() and next(w) ----------
    vertexIterator<double>* it = g.iterator(3);
    int nb[8];
    double wt[8];
    int k = 0;
    double w;
    while ((nb[k] = it->next(w)) != 0)
    {
        wt[k] = w;
        ++k;
    }
    delete it;
    CHECK(k == 3);
    // neighbors of 3: 1(2), 2(1), 4(7) in insertion order
    CHECK(nb[0] == 1 && closeTo(wt[0], 2.0));
    CHECK(nb[1] == 2 && closeTo(wt[1], 1.0));
    CHECK(nb[2] == 4 && closeTo(wt[2], 7.0));

    it = g.iterator(4);
    int only = it->next();
    double onlyW = 0.0;
    it->next(onlyW);                 // after the only element: 0
    CHECK(only == 3);
    int after = it->next();          // the earlier code did not read weight, still terminal
    CHECK(after == 0);
    delete it;

    // isolate vertex 4: iterator returns 0 immediately
    g.eraseEdge(3, 4);
    it = g.iterator(4);
    CHECK(it->next() == 0);
    delete it;
    g.insertEdge(new weightedEdge<double>(3, 4, 7.0));  // put it back

    // ---------- tryInvalid: bad edge parameters throw ----------
    bool threw = false;
    try { g.insertEdge(new weightedEdge<double>(5, 1, 1.0)); }
    catch (illegalParameterValue&) { threw = true; }
    CHECK(threw);

    threw = false;
    try { g.insertEdge(new weightedEdge<double>(2, 2, 1.0)); }  // self loop
    catch (illegalParameterValue&) { threw = true; }
    CHECK(threw);

    threw = false;
    try { g.degree(0); }
    catch (illegalParameterValue&) { threw = true; }
    CHECK(threw);

    threw = false;
    try { g.iterator(9); }
    catch (illegalParameterValue&) { threw = true; }
    CHECK(threw);

    // ---------- duplicate insert updates weight, e unchanged ----------
    g.insertEdge(new weightedEdge<double>(2, 1, 9.5));  // same edge (1,2), reversed
    CHECK(g.numberOfEdges() == 4);
    it = g.iterator(1);
    int to; double ww;
    while ((to = it->next(ww)) != 0)
        if (to == 2) CHECK(closeTo(ww, 9.5));
    delete it;

    // ---------- eraseEdge ----------
    g.eraseEdge(1, 2);
    CHECK(g.numberOfEdges() == 3);
    CHECK(!g.existsEdge(1, 2) && !g.existsEdge(2, 1));
    CHECK(g.degree(1) == 1);
    CHECK(g.degree(2) == 1);
    g.eraseEdge(1, 2);                 // already erased: no-op
    CHECK(g.numberOfEdges() == 3);
    g.eraseEdge(0, 9);                 // out of range: no-op
    CHECK(g.numberOfEdges() == 3);

    // ---------- inherited algorithms from graph<T> ----------
    arrayWGraph<double> h(4);
    h.insertEdge(new weightedEdge<double>(1, 2, 1.0));
    h.insertEdge(new weightedEdge<double>(1, 3, 2.0));
    h.insertEdge(new weightedEdge<double>(2, 3, 3.0));
    h.insertEdge(new weightedEdge<double>(3, 4, 4.0));
    CHECK(h.connected() == true);
    int comp[8] = {0};
    CHECK(h.labelComponents(comp) == 1);

    h.eraseEdge(3, 4);
    CHECK(h.connected() == false);
    int comp2[8] = {0};
    CHECK(h.labelComponents(comp2) == 2);
    CHECK(comp2[1] == 1 && comp2[2] == 1 && comp2[3] == 1 && comp2[4] == 2);

    // dfs reachability from graph<T> uses our iterator
    int reach[8] = {0};
    h.dfs(1, reach, 7);
    CHECK(reach[1] == 7 && reach[2] == 7 && reach[3] == 7 && reach[4] == 0);
    CHECK(h.degree(1) == 2);

    // ---------- copy ctor / assignment ----------
    arrayWGraph<double> c(h);
    CHECK(c.numberOfVertices() == 4 && c.numberOfEdges() == 3);
    CHECK(c.existsEdge(1, 2) && !c.existsEdge(3, 4));
    c.insertEdge(new weightedEdge<double>(3, 4, 8.0));
    CHECK(h.numberOfEdges() == 3);      // deep copy: h unchanged
    CHECK(c.numberOfEdges() == 4);

    arrayWGraph<double> d(1);
    d = c;
    CHECK(d.numberOfEdges() == 4 && d.existsEdge(4, 3));
    CHECK(closeTo(d.degree(3), 3.0) || d.degree(3) == 3);

    // ---------- buildFromEdges / clear ----------
    arrayWGraph<int> b(5);
    int u[4] = {1, 2, 3, 4};
    int v[4] = {2, 3, 4, 5};
    int bw[4] = {10, 20, 30, 40};
    b.buildFromEdges(4, u, v, bw);
    CHECK(b.numberOfEdges() == 4);
    CHECK(b.existsEdge(1, 2) && b.existsEdge(2, 1));
    CHECK(b.connected() == true);
    b.clear();
    CHECK(b.numberOfEdges() == 0);
    CHECK(!b.existsEdge(1, 2));
    CHECK(b.degree(1) == 0);

    // ---------- output ----------
    ostringstream os;
    h.output(os);
    string s = os.str();
    CHECK(s.find("Vertex 1 =") != string::npos);
    CHECK(s.find("Vertex 4 =") != string::npos);

    cout << "checks: " << checks << ", failures: " << failures << endl;
    return failures == 0 ? 0 : 1;
}
