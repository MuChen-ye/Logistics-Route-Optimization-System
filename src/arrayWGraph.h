// arrayWGraph.h
// Adjacency-array (array adjacency list) representation of an undirected
// weighted graph.  Vertices are numbered 1..n.  All adjacency entries are
// kept in one flat Arc array, grouped by source vertex; start[v] / count[v]
// tell where the entries of vertex v begin and how many there are.
//
// insertEdge / eraseEdge rebuild the flat array from the edge list, so each
// update costs O(n + e).  This is the price of the compact static layout.

#ifndef arrayWGraph_
#define arrayWGraph_

#include <iostream>
#include <sstream>
#include <iterator>
#include "graph.h"
#include "weightedEdge.h"
#include "vertexIterator.h"
#include "myExceptions.h"

using namespace std;

template <class T>
class arrayWGraph : public graph<T>
{
protected:
    struct Arc                // one directed adjacency entry (u -> to)
    {
        int to;
        T weight;
    };

    struct UndirectedEdge     // one undirected edge, stored with u < v
    {
        int u, v;
        T weight;
    };

    int n;                    // number of vertices
    int e;                    // number of undirected edges
    UndirectedEdge* edges;    // e distinct edges, capacity edgeCap
    int edgeCap;
    Arc* arcs;                // 2e arcs, capacity arcCap
    int arcCap;
    int* start;               // start[v] = index of first arc of v (size n + 2)
    int* count;               // count[v] = number of arcs of v    (size n + 2)
    mutable bool dirty;       // true: edits happened, arcs/start/count stale
    int rebuildCount;         // how many times rebuild() actually ran

    void ensureBuilt() const
    {// Make arcs/start/count consistent with edges[] on demand.
        if (dirty)
        {
            arrayWGraph<T>* self = const_cast<arrayWGraph<T>*>(this);
            self->rebuild();
        }
    }

    void checkVertex(int v) const
    {// Verify that v is a valid vertex number.
        if (v < 1 || v > n)
        {
            ostringstream s;
            s << "no vertex " << v;
            throw illegalParameterValue(s.str());
        }
    }

    void checkAllowedEdge(int v1, int v2) const
    {// Verify that (v1, v2) is a permissible edge for an undirected graph.
        if (v1 < 1 || v2 < 1 || v1 > n || v2 > n || v1 == v2)
        {
            ostringstream s;
            s << "(" << v1 << "," << v2 << ") is not a permissible edge";
            throw illegalParameterValue(s.str());
        }
    }

    int findEdge(int a, int b) const
    {// a < b.  Return index in edges[] or -1.
        for (int i = 0; i < e; ++i)
            if (edges[i].u == a && edges[i].v == b)
                return i;
        return -1;
    }

    void growEdges()
    {// Make room for one more edge.
        if (e < edgeCap)
            return;
        int newCap = edgeCap * 2;
        UndirectedEdge* ne = new UndirectedEdge[newCap];
        for (int i = 0; i < e; ++i)
            ne[i] = edges[i];
        delete[] edges;
        edges = ne;
        edgeCap = newCap;
    }

    void rebuild()
    {// Rebuild count[], start[] and arcs[] from edges[] in O(n + e).
        for (int v = 1; v <= n; ++v)
            count[v] = 0;
        for (int i = 0; i < e; ++i)
        {
            ++count[edges[i].u];
            ++count[edges[i].v];
        }

        int need = 2 * e;
        if (need > arcCap)
        {
            int newCap = arcCap * 2;
            while (newCap < need)
                newCap *= 2;
            delete[] arcs;
            arcs = new Arc[newCap];
            arcCap = newCap;
        }

        start[0] = 0;
        if (n >= 1)
            start[1] = 0;
        for (int v = 1; v <= n; ++v)
            start[v + 1] = start[v] + count[v];

        int* cur = new int[n + 2];
        for (int v = 1; v <= n; ++v)
            cur[v] = start[v];

        for (int i = 0; i < e; ++i)
        {
            int u = edges[i].u;
            int v = edges[i].v;
            T   w = edges[i].weight;

            arcs[cur[u]].to = v;
            arcs[cur[u]].weight = w;
            ++cur[u];

            arcs[cur[v]].to = u;
            arcs[cur[v]].weight = w;
            ++cur[v];
        }
        delete[] cur;
        dirty = false;
        ++rebuildCount;
    }

    void release()
    {
        delete[] edges; edges = NULL;
        delete[] arcs;  arcs = NULL;
        delete[] start; start = NULL;
        delete[] count; count = NULL;
    }

    void copyFrom(const arrayWGraph<T>& other)
    {// Deep copy; arcs/start/count are rebuilt from the copied edge list.
        n = other.n;
        e = other.e;
        edgeCap = other.edgeCap;
        if (edgeCap < 4) edgeCap = 4;
        edges = new UndirectedEdge[edgeCap];
        for (int i = 0; i < e; ++i)
            edges[i] = other.edges[i];

        arcCap = 4;
        arcs = new Arc[arcCap];
        start = new int[n + 2];
        count = new int[n + 2];
        for (int i = 0; i <= n + 1; ++i)
        {
            start[i] = 0;
            count[i] = 0;
        }
        dirty = true;
        rebuildCount = 0;
        rebuild();
    }

public:
    arrayWGraph(int numberOfVertices = 0)
    {
        if (numberOfVertices < 0)
            throw illegalParameterValue("number of vertices must be >= 0");
        n = numberOfVertices;
        e = 0;
        edgeCap = 4;
        arcCap = 4;
        edges = new UndirectedEdge[edgeCap];
        arcs = new Arc[arcCap];
        start = new int[n + 2];
        count = new int[n + 2];
        for (int i = 0; i <= n + 1; ++i)
        {
            start[i] = 0;
            count[i] = 0;
        }
        dirty = false;
        rebuildCount = 0;
    }

    arrayWGraph(const arrayWGraph<T>& other)
    {
        edges = NULL; arcs = NULL; start = NULL; count = NULL;
        copyFrom(other);
    }

    arrayWGraph<T>& operator=(const arrayWGraph<T>& other)
    {
        if (this != &other)
        {
            release();
            copyFrom(other);
        }
        return *this;
    }

    ~arrayWGraph()
    {
        release();
    }

    // ---- graph<T> interface ----
    int numberOfVertices() const { return n; }
    int numberOfEdges() const { return e; }
    bool directed() const { return false; }
    bool weighted() const { return true; }

    bool existsEdge(int i, int j) const
    {
        if (i < 1 || j < 1 || i > n || j > n)
            return false;
        ensureBuilt();
        for (int k = start[i]; k < start[i] + count[i]; ++k)
            if (arcs[k].to == j)
                return true;
        return false;
    }

    void insertEdge(edge<T>* theEdge)
    {// Insert an undirected weighted edge (v1, v2, w).
     // If it already exists, its weight is updated.
        int v1 = theEdge->vertex1();
        int v2 = theEdge->vertex2();
        checkAllowedEdge(v1, v2);

        T w = theEdge->weight();
        int a = v1 < v2 ? v1 : v2;
        int b = v1 < v2 ? v2 : v1;

        int idx = findEdge(a, b);
        if (idx >= 0)
        {
            edges[idx].weight = w;        // update weight only; e unchanged
        }
        else
        {
            growEdges();
            edges[e].u = a;
            edges[e].v = b;
            edges[e].weight = w;
            ++e;
        }
        dirty = true;                 // lazy rebuild: done on first query/flush()
    }

    void eraseEdge(int i, int j)
    {// Delete the undirected edge (i, j); do nothing if it is absent.
        if (i < 1 || j < 1 || i > n || j > n || i == j)
            return;
        int a = i < j ? i : j;
        int b = i < j ? j : i;
        int idx = findEdge(a, b);
        if (idx < 0)
            return;
        edges[idx] = edges[--e];
        dirty = true;
    }

    int degree(int theVertex) const
    {
        checkVertex(theVertex);
        ensureBuilt();
        return count[theVertex];
    }

    int outDegree(int theVertex) const
    {
        return degree(theVertex);
    }

    int inDegree(int theVertex) const
    {
        return degree(theVertex);
    }

    class myIterator : public vertexIterator<T>
    {
    public:
        myIterator(const Arc* theArcs, int theCur, int theEnd)
            : arcs(theArcs), cur(theCur), end(theEnd) {}

        ~myIterator() {}

        int next()
        {// Return next adjacent vertex, or 0 when there is none.
            if (cur >= end)
                return 0;
            return arcs[cur++].to;
        }

        int next(T& theWeight)
        {// Return next adjacent vertex and its edge weight; 0 when done.
            if (cur >= end)
                return 0;
            theWeight = arcs[cur].weight;
            return arcs[cur++].to;
        }

    protected:
        const Arc* arcs;
        int cur;
        int end;
    };

    vertexIterator<T>* iterator(int theVertex)
    {
        checkVertex(theVertex);
        ensureBuilt();
        return new myIterator(arcs, start[theVertex],
                              start[theVertex] + count[theVertex]);
    }

    void output(ostream& out) const
    {// One line per vertex: its neighbors with edge weights.
        ensureBuilt();
        for (int v = 1; v <= n; ++v)
        {
            out << "Vertex " << v << " =";
            for (int k = start[v]; k < start[v] + count[v]; ++k)
                out << "  " << arcs[k].to << "(" << arcs[k].weight << ")";
            out << endl;
        }
    }

    static double adjacencyMemoryBytes(int vertices, int edges)
    {// Rough byte count of arcs[] + start[] + count[] for a graph of this size.
        return 2.0 * edges * sizeof(Arc) + (vertices + 2) * 2.0 * sizeof(int);
    }

    static double edgeListMemoryBytes(int edges)
    {// Rough byte count of the internal edge list (kept for rebuilds).
        return 1.0 * edges * sizeof(UndirectedEdge);
    }

    // ---- helpers for the application layer (non-virtual) ----
    void flush()
    {// Force the pending rebuild now (useful before timing queries).
        ensureBuilt();
    }

    int rebuildsDone() const { return rebuildCount; }

    void clear()
    {// Delete all edges.
        e = 0;
        dirty = true;
    }

    void buildFromEdges(int cnt, const int* u, const int* v, const T* w)
    {// One-shot build: replace the graph by cnt undirected edges (1-based).
        if (cnt < 0)
            throw illegalParameterValue("negative edge count");
        if (cnt > edgeCap)
        {
            int newCap = edgeCap;
            while (newCap < cnt)
                newCap *= 2;
            delete[] edges;
            edges = new UndirectedEdge[newCap];
            edgeCap = newCap;
        }
        e = 0;
        for (int i = 0; i < cnt; ++i)
        {
            checkAllowedEdge(u[i], v[i]);
            int a = u[i] < v[i] ? u[i] : v[i];
            int b = u[i] < v[i] ? v[i] : u[i];
            int idx = findEdge(a, b);
            if (idx >= 0)
                edges[idx].weight = w[i];
            else
            {
                edges[e].u = a;
                edges[e].v = b;
                edges[e].weight = w[i];
                ++e;
            }
        }
        dirty = true;
    }
};

template <class T>
ostream& operator<<(ostream& out, const arrayWGraph<T>& x)
{
    x.output(out);
    return out;
}

#endif
