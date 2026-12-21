// tests/test_graph.cpp -- arrayGraph / arrayWGraph unit tests and a
// randomized differential test of graph::cycle() against union-find.

#include <algorithm>
#include <iostream>
#include <numeric>
#include <random>
#include <utility>
#include <vector>

#include "arrayGraph.h"
#include "arrayWGraph.h"
#include "test_util.hpp"

static void addU(arrayGraph& g, int a, int b) {
    unweightedEdge<bool> e(a, b);
    g.insertEdge(&e);
}

static void test_unweighted_basics() {
    arrayGraph g(5);
    CHECK_EQ(g.numberOfVertices(), 5);
    CHECK_EQ(g.numberOfEdges(), 0);
    CHECK(g.directed() == false);
    CHECK(g.weighted() == false);

    unweightedEdge<bool> e12(1, 2), e13(1, 3), e14(1, 4), e24(2, 4), e34(3, 4);
    g.insertEdge(&e12);
    g.insertEdge(&e13);
    g.insertEdge(&e14);
    g.insertEdge(&e24);
    g.insertEdge(&e34);

    CHECK_EQ(g.numberOfEdges(), 5);
    CHECK(g.existsEdge(1, 2) && g.existsEdge(2, 1));
    CHECK(g.existsEdge(1, 3) && g.existsEdge(3, 1));
    CHECK(g.existsEdge(1, 4) && g.existsEdge(4, 1));
    CHECK(g.existsEdge(2, 4) && g.existsEdge(4, 2));
    CHECK(g.existsEdge(3, 4) && g.existsEdge(4, 3));
    CHECK(!g.existsEdge(2, 3));
    CHECK(!g.existsEdge(0, 1) && !g.existsEdge(1, 6));

    CHECK_EQ(g.degree(1), 3);
    CHECK_EQ(g.degree(2), 2);
    CHECK_EQ(g.inDegree(1), 3);
    CHECK_EQ(g.outDegree(4), 3);

    // iterator: ascending vertex numbers, the bool weight is true
    std::vector<int> nb;
    vertexIterator<bool>* it = g.iterator(1);
    int v;
    bool w = false;
    while ((v = it->next(w)) != 0) { nb.push_back(v); CHECK(w); }
    delete it;
    CHECK(nb == (std::vector<int>{2, 3, 4}));

    // inserting an existing edge again does not change the edge count
    g.insertEdge(&e12);
    CHECK_EQ(g.numberOfEdges(), 5);

    // self loop refused
    bool threw = false;
    try { unweightedEdge<bool> self(2, 2); g.insertEdge(&self); }
    catch (const std::invalid_argument&) { threw = true; }
    CHECK(threw);

    g.eraseEdge(1, 2);
    CHECK(!g.existsEdge(1, 2) && !g.existsEdge(2, 1));
    CHECK_EQ(g.degree(1), 2);
    CHECK_EQ(g.degree(2), 1);
    CHECK_EQ(g.numberOfEdges(), 4);
    g.eraseEdge(1, 2);  // absent edge: no-op
    CHECK_EQ(g.numberOfEdges(), 4);
}

static void test_weighted_basics() {
    arrayWGraph<long long> g(4, -1);
    weightedEdge<long long> e12(1, 2, 7), e23(2, 3, 5), e34(3, 4, 2), e13(1, 3, 4);
    g.insertEdge(&e12);
    g.insertEdge(&e23);
    g.insertEdge(&e34);
    g.insertEdge(&e13);

    CHECK_EQ(g.numberOfEdges(), 4);
    long long w = 0;
    CHECK(g.getWeight(1, 2, w) && w == 7);
    CHECK(g.getWeight(2, 1, w) && w == 7);
    CHECK(g.existsEdge(3, 4));
    CHECK(!g.getWeight(2, 4, w));

    std::vector<std::pair<int, long long>> nb;
    vertexIterator<long long>* it = g.iterator(1);
    int v;
    long long ww = 0;
    while ((v = it->next(ww)) != 0) nb.push_back({v, ww});
    delete it;
    CHECK(nb == (std::vector<std::pair<int, long long>>{{2, 7}, {3, 4}}));

    // update an existing edge: only the weight changes
    weightedEdge<long long> e12b(1, 2, 9);
    g.insertEdge(&e12b);
    CHECK_EQ(g.numberOfEdges(), 4);
    CHECK(g.getWeight(1, 2, w) && w == 9);
    CHECK(g.getWeight(2, 1, w) && w == 9);

    g.eraseEdge(1, 2);
    CHECK(!g.existsEdge(1, 2));
    CHECK_EQ(g.numberOfEdges(), 3);
    CHECK_EQ(g.degree(2), 1);

    bool threw = false;
    try { weightedEdge<long long> bad(2, 4, -1); g.insertEdge(&bad); }
    catch (const std::invalid_argument&) { threw = true; }
    CHECK(threw);

    threw = false;
    try { weightedEdge<long long> self(2, 2, 1); g.insertEdge(&self); }
    catch (const std::invalid_argument&) { threw = true; }
    CHECK(threw);

    CHECK(g.weighted());
    CHECK(!g.directed());
}

static void test_cycle_handmade() {
    {   // path 1-2-3-4-5: no cycle
        arrayGraph g(5);
        addU(g, 1, 2); addU(g, 2, 3); addU(g, 3, 4); addU(g, 4, 5);
        CHECK(!g.cycle());
    }
    {   // the same path closed by 5-1: a cycle
        arrayGraph g(5);
        addU(g, 1, 2); addU(g, 2, 3); addU(g, 3, 4); addU(g, 4, 5); addU(g, 5, 1);
        CHECK(g.cycle());
    }
    {   // star: no cycle
        arrayGraph g(4);
        addU(g, 1, 2); addU(g, 1, 3); addU(g, 1, 4);
        CHECK(!g.cycle());
    }
    {   // disconnected: path + triangle
        arrayGraph g(7);
        addU(g, 1, 2); addU(g, 2, 3); addU(g, 4, 5); addU(g, 5, 6); addU(g, 6, 4);
        CHECK(g.cycle());
    }
    {   // forest with several components: no cycle
        arrayGraph g(6);
        addU(g, 1, 2); addU(g, 3, 4); addU(g, 4, 5); addU(g, 5, 6);
        CHECK(!g.cycle());
    }
    { arrayGraph g(0); CHECK(!g.cycle()); }
    { arrayGraph g(1); CHECK(!g.cycle()); }
    {   // 4-cycle plus diagonal
        arrayGraph g(4);
        addU(g, 1, 2); addU(g, 2, 3); addU(g, 3, 4); addU(g, 4, 1);
        CHECK(g.cycle());
        addU(g, 1, 3);
        CHECK(g.cycle());
    }
    {   // weighted graph: path -> cycle
        arrayWGraph<long long> g(4, -1);
        weightedEdge<long long> a(1, 2, 5), b(2, 3, 6), c(3, 4, 7);
        g.insertEdge(&a); g.insertEdge(&b); g.insertEdge(&c);
        CHECK(!g.cycle());
        weightedEdge<long long> d(4, 1, 8);
        g.insertEdge(&d);
        CHECK(g.cycle());
    }
    {   // cycle disappears after eraseEdge
        arrayGraph g(3);
        addU(g, 1, 2); addU(g, 2, 3); addU(g, 3, 1);
        CHECK(g.cycle());
        g.eraseEdge(3, 1);
        CHECK(!g.cycle());
    }
}

struct DSU {
    std::vector<int> p, r;
    explicit DSU(int n) : p(n + 1), r(n + 1, 0) { std::iota(p.begin(), p.end(), 0); }
    int find(int x) { while (p[x] != x) { p[x] = p[p[x]]; x = p[x]; } return x; }
    bool unite(int a, int b) {
        a = find(a); b = find(b);
        if (a == b) return false;
        if (r[a] < r[b]) std::swap(a, b);
        p[b] = a;
        if (r[a] == r[b]) ++r[a];
        return true;
    }
};

static void test_cycle_random() {
    for (int seed = 1; seed <= 300; ++seed) {
        std::mt19937 rng(static_cast<unsigned>(seed));
        const int n = 1 + static_cast<int>(rng() % 9);
        std::vector<std::pair<int, int>> pairs;
        for (int i = 1; i <= n; ++i)
            for (int j = i + 1; j <= n; ++j) pairs.push_back({i, j});
        std::shuffle(pairs.begin(), pairs.end(), rng);
        const std::size_t m = pairs.empty() ? 0 : rng() % (pairs.size() + 1);

        arrayGraph g(n);
        DSU dsu(n);
        bool expected = false;
        for (std::size_t k = 0; k < m; ++k) {
            addU(g, pairs[k].first, pairs[k].second);
            if (!dsu.unite(pairs[k].first, pairs[k].second)) expected = true;
        }
        CHECK_EQ(g.numberOfEdges(), static_cast<int>(m));
        CHECK(g.cycle() == expected);

        // the same edge set, now with random weights
        arrayWGraph<long long> wg(n, -1);
        for (std::size_t k = 0; k < m; ++k) {
            weightedEdge<long long> e(pairs[k].first, pairs[k].second,
                                      1 + static_cast<long long>(rng() % 50));
            wg.insertEdge(&e);
        }
        CHECK(wg.cycle() == expected);
    }
}

int main() {
    test_unweighted_basics();
    test_weighted_basics();
    test_cycle_handmade();
    test_cycle_random();
    if (test_failures) {
        std::cerr << "test_graph: " << test_failures << " failure(s)\n";
        return 1;
    }
    std::cout << "test_graph: all OK\n";
    return 0;
}
