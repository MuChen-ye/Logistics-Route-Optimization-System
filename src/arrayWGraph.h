// arrayWGraph.h
// Adjacency-array (array adjacency list) representation of an undirected
// weighted graph.  Vertices are numbered 1..n.  All adjacency entries are
// kept in one flat Arc array, grouped by source vertex; start[v] / count[v]
// tell where the entries of vertex v begin and how many there are.
//
// Topology edits (new edge / erased edge) mark the flat adjacency arrays
// dirty; the first subsequent read rebuilds them once in O(n + e).  A pure
// weight update of an existing edge is cheaper: when the cache is clean the
// two cached Arc weights are refreshed in place, with no rebuild at all.
// An eager policy is available through setLazyRebuild(false) for workloads
// that alternate topology edits and reads and prefer predictable latency.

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
    bool lazyRebuild;         // true (default): defer rebuild; false: rebuild on every topology edit
    unsigned long long structureVersion; // bumped on topology changes; guards live iterators

    void ensureBuilt() const
    {// Make arcs/start/count consistent with edges[] on demand.
        if (dirty)
        {
            arrayWGraph<T>* self = const_cast<arrayWGraph<T>*>(this);
            self->rebuild();
        }
    }

    // Record that adjacency topology changed.  Live iterators carry the old
    // version and will throw logic_error instead of following freed memory.
    void invalidateStructure()
    {
        dirty = true;
        ++structureVersion;
        if (!lazyRebuild)
            rebuild();
    }

    // Weight-only update of an existing edge.  If the cache is clean the two
    // Arc copies are patched in place (O(deg(u)+deg(v)), no rebuild and no
    // iterator invalidation).  If it is already dirty, edges[] alone is the
    // source of truth and the next rebuild will copy the new weight.
    void refreshArcWeights(int a, int b, const T& w)
    {
        if (dirty)
            return;
        for (int k = start[a]; k < start[a] + count[a]; ++k)
            if (arcs[k].to == b)
            {
                arcs[k].weight = w;
                break;
            }
        for (int k = start[b]; k < start[b] + count[b]; ++k)
            if (arcs[k].to == a)
            {
                arcs[k].weight = w;
                break;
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
        lazyRebuild = other.lazyRebuild;
        rebuild();
    }

public:
    arrayWGraph(int numberOfVertices = 0, bool useLazyRebuild = true)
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
        lazyRebuild = useLazyRebuild;
        structureVersion = 0;
    }

    arrayWGraph(const arrayWGraph<T>& other)
    {
        edges = NULL; arcs = NULL; start = NULL; count = NULL;
        structureVersion = 0;
        copyFrom(other);
    }

    arrayWGraph<T>& operator=(const arrayWGraph<T>& other)
    {
        if (this != &other)
        {
            ++structureVersion;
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
     // If it already exists, its weight is updated.  A weight-only update of a
     // clean graph patches the two cached Arc entries directly and does not
     // rebuild or invalidate iterators.  Adding a new edge changes topology:
     // increment version and either rebuild now (eager) or on next read (lazy).
        int v1 = theEdge->vertex1();
        int v2 = theEdge->vertex2();
        checkAllowedEdge(v1, v2);

        T w = theEdge->weight();
        int a = v1 < v2 ? v1 : v2;
        int b = v1 < v2 ? v2 : v1;

        int idx = findEdge(a, b);
        if (idx >= 0)
        {
            edges[idx].weight = w;        // update weight only; e and topology unchanged
            refreshArcWeights(a, b, w);
        }
        else
        {
            growEdges();
            edges[e].u = a;
            edges[e].v = b;
            edges[e].weight = w;
            ++e;
            invalidateStructure();
        }
    }

    // Convenience overload for project code: avoids owning/leaking a heap
    // edge object at every call site.  The official graph<T> pointer overload
    // above is retained for polymorphism; like the textbook classes it reads
    // the argument and does NOT take ownership, so callers using "new" must
    // delete the edge themselves.  Prefer this overload or a stack object.
    void insertEdge(int v1, int v2, const T& w)
    {
        weightedEdge<T> e(v1, v2, w);
        insertEdge(&e);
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
        invalidateStructure();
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
        myIterator(const arrayWGraph<T>& theGraph, int theCur, int theEnd)
            : g(theGraph), version(theGraph.structureVersion), cur(theCur), end(theEnd) {}

        ~myIterator() {}

        int next()
        {// Return next adjacent vertex, or 0 when there is none.
            checkValid();
            if (cur >= end)
                return 0;
            return g.arcs[cur++].to;
        }

        int next(T& theWeight)
        {// Return next adjacent vertex and its edge weight; 0 when done.
            checkValid();
            if (cur >= end)
                return 0;
            theWeight = g.arcs[cur].weight;
            return g.arcs[cur++].to;
        }

    protected:
        const arrayWGraph<T>& g;
        unsigned long long version;
        int cur;
        int end;

        void checkValid() const
        {// A topology edit invalidates iterators into the old arcs[] snapshot.
         // Throw a deterministic error instead of dereferencing freed memory.
            if (version != g.structureVersion)
                throw std::logic_error("arrayWGraph iterator invalidated by a topology change");
        }
    };

    vertexIterator<T>* iterator(int theVertex)
    {
        checkVertex(theVertex);
        ensureBuilt();
        return new myIterator(*this, start[theVertex],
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

    bool lazyRebuildEnabled() const { return lazyRebuild; }

    // Switch rebuild policy.  Eager mode makes every topology edit rebuild
    // immediately, giving predictable per-operation latency for alternating
    // write/read workloads.  Turning lazy mode off flushes any pending edit.
    void setLazyRebuild(bool enable)
    {
        lazyRebuild = enable;
        if (!lazyRebuild)
            ensureBuilt();
    }

    void clear()
    {// Delete all edges.
        e = 0;
        invalidateStructure();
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
        invalidateStructure();
    }
};

template <class T>
ostream& operator<<(ostream& out, const arrayWGraph<T>& x)
{
    x.output(out);
    return out;
}

#endif
