// arrayWGraph.h -- weighted UNDIRECTED graph stored as ADJACENCY ARRAYS.
//
// Representation
//   adj[v] is a std::vector<Arc> holding one Arc{to, w} per neighbour of v,
//   kept sorted by `to`.  The array of vertex v is its adjacency array;
//   memory is O(n + e).
//
// Why "adjacency array" is not an adjacency matrix
//   Only existing edges occupy storage: a sparse graph with n vertices and e
//   edges needs O(n + e) rather than O(n^2).  Iteration is a contiguous array
//   walk (cache friendly), and the order is deterministic (ascending `to`).
//
// Textbook semantics (mirrors adjacencyWGraph<T> of chapter 16)
//   * vertices are numbered 1..n
//   * noEdge is the value meaning "no edge" (default T())
//   * insertEdge() of an existing pair only updates its weight
//   * eraseEdge() of an absent edge does nothing
//   * the graph is simple: self loops are rejected and repetitions update
//   * directed() == false, weighted() == true
//
// Complexity of the primitive operations (deg = degree of the vertex)
//   existsEdge(i,j)  O(log deg)     binary search in the sorted array
//   getWeight(i,j)   O(log deg)
//   insertEdge       O(deg)         vector::insert shifts the tail
//   eraseEdge        O(deg)         vector::erase shifts the tail
//   degree           O(1)
//   iterator(v)      O(1); each next() O(1); full neighbour scan O(deg)

#ifndef ARRAY_WGRAPH_H
#define ARRAY_WGRAPH_H

#include <algorithm>
#include <cstddef>
#include <sstream>
#include <stdexcept>
#include <vector>

#include "graph.h"

template <class T>
class arrayWGraph : public graph<T> {
public:
    struct Arc {
        int to;
        T w;
    };

protected:
    int n;                              // number of vertices
    int e;                              // number of undirected edges
    T noEdge;                           // sentinel for "no edge"
    std::vector<std::vector<Arc>> adj;  // adj[v]: neighbours of v, sorted by to

    void checkVertex(int v) const {
        if (v < 1 || v > n) throw std::out_of_range("arrayWGraph: vertex out of range");
    }

    // Insert or update the arc u -> v. Returns true iff it was new.
    bool putArc(int u, int v, const T& w) {
        auto& row = adj[u];
        auto it = std::lower_bound(row.begin(), row.end(), v,
                                   [](const Arc& a, int x) { return a.to < x; });
        if (it != row.end() && it->to == v) {
            it->w = w;
            return false;
        }
        row.insert(it, Arc{v, w});
        return true;
    }

    bool eraseArc(int u, int v) {
        auto& row = adj[u];
        auto it = std::lower_bound(row.begin(), row.end(), v,
                                   [](const Arc& a, int x) { return a.to < x; });
        if (it == row.end() || it->to != v) return false;
        row.erase(it);
        return true;
    }

    static std::string badEdge(int v1, int v2) {
        std::ostringstream s;
        s << "(" << v1 << "," << v2 << ") is not a permissible edge";
        return s.str();
    }

public:
    // numberOfVertices == 0 gives an empty graph; theNoEdge is the value
    // that marks a missing edge.  For non-negative weights pass a negative
    // sentinel such as -1.
    explicit arrayWGraph(int numberOfVertices = 0, T theNoEdge = T())
        : n(numberOfVertices), e(0), noEdge(theNoEdge), adj(numberOfVertices + 1) {
        if (numberOfVertices < 0)
            throw std::invalid_argument("number of vertices must be >= 0");
    }

    int numberOfVertices() const override { return n; }
    int numberOfEdges() const override { return e; }
    bool directed() const override { return false; }
    bool weighted() const override { return true; }
    T noEdgeValue() const { return noEdge; }

    bool existsEdge(int i, int j) const override {
        if (i < 1 || j < 1 || i > n || j > n) return false;
        const auto& row = adj[i];
        auto it = std::lower_bound(row.begin(), row.end(), j,
                                   [](const Arc& a, int x) { return a.to < x; });
        return it != row.end() && it->to == j;
    }

    void insertEdge(edge<T>* theEdge) override {
        int v1 = theEdge->vertex1();
        int v2 = theEdge->vertex2();
        if (v1 < 1 || v2 < 1 || v1 > n || v2 > n || v1 == v2)
            throw std::invalid_argument(badEdge(v1, v2));

        T w = theEdge->weight();
        if (w == noEdge)
            throw std::invalid_argument("edge weight must differ from the noEdge value");

        bool created = putArc(v1, v2, w);
        putArc(v2, v1, w);
        if (created) ++e;
    }

    void eraseEdge(int i, int j) override {
        if (i < 1 || j < 1 || i > n || j > n || i == j) return;
        bool a = eraseArc(i, j);
        bool b = eraseArc(j, i);
        if (a || b) --e;
    }

    int degree(int theVertex) const override {
        checkVertex(theVertex);
        return static_cast<int>(adj[theVertex].size());
    }
    int outDegree(int theVertex) const override { return degree(theVertex); }
    int inDegree(int theVertex) const override { return degree(theVertex); }

    // Read-only access to the sorted adjacency array of one vertex.
    const std::vector<Arc>& neighbors(int v) const {
        checkVertex(v);
        return adj[v];
    }

    // Weight of edge (i,j); returns false when the edge does not exist.
    bool getWeight(int i, int j, T& out) const {
        if (i < 1 || j < 1 || i > n || j > n) return false;
        const auto& row = adj[i];
        auto it = std::lower_bound(row.begin(), row.end(), j,
                                   [](const Arc& a, int x) { return a.to < x; });
        if (it == row.end() || it->to != j) return false;
        out = it->w;
        return true;
    }

    class myIterator : public vertexIterator<T> {
    public:
        myIterator(const arrayWGraph& g, int v) : g_(g), v_(v), idx_(0) {}

        int next() override {
            if (idx_ >= g_.adj[v_].size()) return 0;
            return g_.adj[v_][idx_++].to;
        }

        int next(T& w) override {
            if (idx_ >= g_.adj[v_].size()) return 0;
            w = g_.adj[v_][idx_].w;
            return g_.adj[v_][idx_++].to;
        }

    private:
        const arrayWGraph& g_;
        int v_;
        std::size_t idx_;
    };

    vertexIterator<T>* iterator(int theVertex) override {
        checkVertex(theVertex);
        return new myIterator(*this, theVertex);
    }

    void output(std::ostream& out) const override {
        out << "number of vertices = " << n << '\n';
        out << "number of edges = " << e << '\n';
        for (int i = 1; i <= n; ++i)
            for (const Arc& a : adj[i])
                if (i < a.to) out << "(" << i << "," << a.to << ") " << a.w << '\n';
    }
};

#endif // ARRAY_WGRAPH_H
