// graph.h -- abstract class graph (textbook Program 16-1) and the
// representation-independent algorithms added for the discussion project.
//
// The twelve pure virtual functions are exactly those of Program 16-1:
//   numberOfVertices, numberOfEdges, existsEdge, insertEdge, eraseEdge,
//   degree, inDegree, outDegree, directed, weighted, iterator, output.
//
// cycle() is the public method required for the undirected branch.  It is
// implemented here with the public iterator interface only, so every
// undirected subclass inherits it.

#ifndef GRAPH_H
#define GRAPH_H

#include <iostream>
#include <stdexcept>
#include <vector>

#include "edge.h"
#include "vertexIterator.h"

template <class T>
class graph {
public:
    virtual ~graph() = default;

    virtual int numberOfVertices() const = 0;
    virtual int numberOfEdges() const = 0;
    virtual bool existsEdge(int, int) const = 0;
    virtual void insertEdge(edge<T>*) = 0;
    virtual void eraseEdge(int, int) = 0;
    virtual int degree(int) const = 0;
    virtual int inDegree(int) const = 0;
    virtual int outDegree(int) const = 0;
    virtual bool directed() const = 0;
    virtual bool weighted() const = 0;
    virtual vertexIterator<T>* iterator(int) = 0;
    virtual void output(std::ostream&) const = 0;

    // ------------------------------------------------------------------
    // Representation-independent algorithms (textbook style, use only
    // iterator()).
    // ------------------------------------------------------------------

    // Breadth-first search from vertex v. puts the same label in reach[u]
    // for every vertex u reachable from v.
    void bfs(int v, int reach[], int label) {
        const int n = numberOfVertices();
        (void)n;
        std::vector<int> q;
        reach[v] = label;
        q.push_back(v);
        for (std::size_t head = 0; head < q.size(); ++head) {
            int u = q[head];
            vertexIterator<T>* iu = iterator(u);
            int w;
            while ((w = iu->next()) != 0) {
                if (reach[w] == 0) {
                    reach[w] = label;
                    q.push_back(w);
                }
            }
            delete iu;
        }
    }

    // Depth-first search from vertex v.
    void dfs(int v, int reach[], int label) {
        reach[v] = label;
        vertexIterator<T>* iv = iterator(v);
        int u;
        while ((u = iv->next()) != 0)
            if (reach[u] == 0) dfs(u, reach, label);
        delete iv;
    }

    // True iff the (undirected) graph is connected.
    bool connected() {
        if (directed())
            throw std::logic_error("graph::connected() not defined for directed graphs");
        const int n = numberOfVertices();
        if (n == 0) return true;
        std::vector<int> reach(n + 1, 0);
        dfs(1, reach.data(), 1);
        for (int i = 1; i <= n; ++i)
            if (reach[i] == 0) return false;
        return true;
    }

    // ------------------------------------------------------------------
    // cycle(): does this undirected graph contain a cycle?
    //
    // Iterative depth-first search on every connected component.
    // visited[] is set when a vertex is pushed; parent[] records the vertex
    // from which it was discovered.  When a scanned neighbour v is already
    // visited and v != parent[u], (u, v) closes a cycle, so we return true.
    //
    // Precondition: the graph is simple (no self loop, no parallel edge),
    // which arrayGraph/arrayWGraph guarantee (insertEdge rejects v1==v2
    // and a repeated insertion only updates the weight).
    //
    // Time  O(n + e).  Extra space O(n) (visited, parent, explicit stack).
    // Throws for directed graphs (the method is defined for undirected
    // graphs only, as the assignment asks).
    // ------------------------------------------------------------------
    bool cycle() {
        if (directed())
            throw std::logic_error("graph::cycle() is defined for undirected graphs only");

        const int n = numberOfVertices();
        std::vector<char> visited(n + 1, 0);
        std::vector<int> parent(n + 1, 0);
        std::vector<int> st;
        st.reserve(n);

        for (int s = 1; s <= n; ++s) {
            if (visited[s]) continue;
            visited[s] = 1;
            parent[s] = 0;
            st.push_back(s);
            while (!st.empty()) {
                int u = st.back();
                st.pop_back();
                vertexIterator<T>* iu = iterator(u);
                int v;
                while ((v = iu->next()) != 0) {
                    if (!visited[v]) {
                        visited[v] = 1;
                        parent[v] = u;
                        st.push_back(v);
                    } else if (v != parent[u]) {
                        delete iu;
                        return true;
                    }
                }
                delete iu;
            }
        }
        return false;
    }
};

#endif // GRAPH_H
