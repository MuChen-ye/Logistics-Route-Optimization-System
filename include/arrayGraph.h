// arrayGraph.h -- unweighted UNDIRECTED graph stored as adjacency arrays.
//
// Just like the textbook's adjacencyGraph derives from adjacencyWGraph<bool>,
// arrayGraph derives from arrayWGraph<bool> (a boolean weight means "edge
// present").  It only overrides insertEdge() -- a flag is always set to true
// -- and weighted().
//
// All twelve pure virtual functions of graph<T> are implemented: eleven are
// inherited from arrayWGraph<bool>, the remaining one is insertEdge and
// weighted() here.

#ifndef ARRAY_GRAPH_H
#define ARRAY_GRAPH_H

#include <sstream>
#include <stdexcept>

#include "arrayWGraph.h"

class arrayGraph : public arrayWGraph<bool> {
public:
    explicit arrayGraph(int numberOfVertices = 0)
        : arrayWGraph<bool>(numberOfVertices, false) {}

    void insertEdge(edge<bool>* theEdge) override {
        int v1 = theEdge->vertex1();
        int v2 = theEdge->vertex2();
        if (v1 < 1 || v2 < 1 || v1 > n || v2 > n || v1 == v2) {
            std::ostringstream s;
            s << "(" << v1 << "," << v2 << ") is not a permissible edge";
            throw std::invalid_argument(s.str());
        }
        bool created = putArc(v1, v2, true);
        putArc(v2, v1, true);
        if (created) ++e;
    }

    bool weighted() const override { return false; }
};

#endif // ARRAY_GRAPH_H
