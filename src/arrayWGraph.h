// arrayWGraph.h
// Adjacency-array representation of an undirected weighted graph.
//
// Design highlights (optimized version)
//   * Compact CSR-like adjacency: edges[] stores each undirected edge once;
//     arcs[] stores 2e directed entries {to, edgeIndex} grouped by vertex;
//     start[v]/count[v] locate vertex v's contiguous adjacency segment.
//   * Arc stores an int edge index instead of duplicating T weight:
//     Arc is two ints (8 bytes on this ABI), so double-weight memory drops
//     substantially and a weight-only update needs no adjacency refresh.
//   * Average O(1) edge lookup: unordered_map keyed by normalized (u,v).
//   * Rebuild policies: Lazy (default), Eager, Adaptive.  Pure weight updates
//     never rebuild.  Adaptive detects alternating topology-write/read and
//     switches itself to Eager for predictable latency.
//   * Lifetime-safe and version-guarded iterators: iterator owns a shared_ptr
//     to the immutable-lifetime State, so it survives the graph object; a
//     topology edit bumps State::version and makes stale iterators throw
//     std::logic_error instead of reading a stale/freed arcs[] snapshot.
//   * Official graph<T> pointer interface is retained and remains non-owning;
//     a zero-allocation overload insertEdge(v1,v2,w) is provided for new code.

#ifndef arrayWGraph_
#define arrayWGraph_

#include <iostream>
#include <sstream>
#include <iterator>
#include <algorithm>
#include <memory>
#include <unordered_map>
#include <cstdint>
#include <stdexcept>
#include <typeinfo>
#include "graph.h"
#include "weightedEdge.h"
#include "vertexIterator.h"
#include "myExceptions.h"

using namespace std;

template <class T>
class arrayWGraph : public graph<T>
{
public:
    enum class RebuildPolicy { Lazy, Eager, Adaptive };

protected:
    // One directed adjacency entry.  Weight lives only in edges[edgeIndex],
    // so duplicate weight copies cannot become inconsistent.
    struct Arc
    {
        int to;
        int edgeIndex;
    };

    // One logical undirected edge, stored canonically with u < v.
    struct UndirectedEdge
    {
        int u, v;
        T weight;
    };

    // Reference-counted storage.  Graph copies create a fresh State (deep
    // copy); live iterators keep the old State alive and therefore survive
    // graph destruction/assignment, while topology edits are still detected.
    struct State
    {
        int n;
        int e;
        UndirectedEdge* edges;
        int edgeCap;
        Arc* arcs;
        int arcCap;
        int* start;
        int* count;
        mutable bool dirty;
        int rebuildCount;
        RebuildPolicy policy;
        bool lastRebuildWasRead;
        int alternatingStrikes;
        unsigned long long version;
        unordered_map<unsigned long long, int> edgePos;

        State(int vertices, RebuildPolicy p)
            : n(vertices), e(0), edges(NULL), edgeCap(4), arcs(NULL), arcCap(4),
              start(NULL), count(NULL), dirty(false), rebuildCount(0), policy(p),
              lastRebuildWasRead(false), alternatingStrikes(0), version(0)
        {
            try
            {
                edges = new UndirectedEdge[edgeCap];
                arcs = new Arc[arcCap];
                start = new int[n + 2];
                count = new int[n + 2];
            }
            catch (...)
            {
                delete[] edges; delete[] arcs; delete[] start; delete[] count;
                throw;                   // constructor failed: no destructor will run
            }
            for (int i = 0; i <= n + 1; ++i) { start[i] = 0; count[i] = 0; }
            edgePos.reserve(16);
        }

        ~State()
        {
            delete[] edges; delete[] arcs; delete[] start; delete[] count;
        }

        State(const State&) = delete;
        State& operator=(const State&) = delete;
    };

    std::shared_ptr<State> s;

    static unsigned long long edgeKey(int a, int b)
    {
        // callers always pass normalized a < b, both positive int
        return (static_cast<unsigned long long>(static_cast<unsigned int>(a)) << 32)
             | static_cast<unsigned int>(b);
    }

    void checkVertex(int v) const
    {
        if (v < 1 || v > s->n)
        {
            std::ostringstream out;
            out << "no vertex " << v;
            throw illegalParameterValue(out.str());
        }
    }

    void checkAllowedEdge(int v1, int v2) const
    {
        if (v1 < 1 || v2 < 1 || v1 > s->n || v2 > s->n || v1 == v2)
        {
            std::ostringstream out;
            out << "(" << v1 << "," << v2 << ") is not a permissible edge";
            throw illegalParameterValue(out.str());
        }
    }

    // Average O(1) lookup. a < b.
    int findEdge(int a, int b) const
    {
        unordered_map<unsigned long long, int>::const_iterator it =
            s->edgePos.find(edgeKey(a, b));
        return it == s->edgePos.end() ? -1 : it->second;
    }

    static void growEdges(State& st)
    {
        if (st.e < st.edgeCap) return;
        int newCap = st.edgeCap * 2;
        UndirectedEdge* ne = new UndirectedEdge[newCap];
        for (int i = 0; i < st.e; ++i) ne[i] = st.edges[i];
        delete[] st.edges;
        st.edges = ne;
        st.edgeCap = newCap;
    }

    // Rebuild count/start/arcs from edges[] in O(n + e).
    // Arc stores edge index only; weights are read from edges[idx].weight.
    static void rebuild(State& st)
    {
        for (int v = 1; v <= st.n; ++v) st.count[v] = 0;
        for (int i = 0; i < st.e; ++i)
        {
            ++st.count[st.edges[i].u];
            ++st.count[st.edges[i].v];
        }
        int need = 2 * st.e;
        if (need > st.arcCap)
        {
            int newCap = st.arcCap * 2;
            while (newCap < need) newCap *= 2;
            Arc* grown = new Arc[newCap];     // allocate first: bad_alloc leaves old cache intact
            delete[] st.arcs;
            st.arcs = grown;
            st.arcCap = newCap;
        }
        st.start[0] = 0;
        if (st.n >= 1) st.start[1] = 0;
        for (int v = 1; v <= st.n; ++v)
            st.start[v + 1] = st.start[v] + st.count[v];
        int* cur = new int[st.n + 2];
        for (int v = 1; v <= st.n; ++v) cur[v] = st.start[v];
        for (int i = 0; i < st.e; ++i)
        {
            int u = st.edges[i].u, v = st.edges[i].v;
            st.arcs[cur[u]++] = Arc{v, i};
            st.arcs[cur[v]++] = Arc{u, i};
        }
        delete[] cur;
        st.dirty = false;
        ++st.rebuildCount;
    }

    // Rebuild on demand for read entry points.  Records that this rebuild was
    // caused by a read, used by Adaptive policy detection.
    void ensureBuilt() const
    {
        if (s->dirty)
        {
            rebuild(*s);
            s->lastRebuildWasRead = true;
        }
    }

    // Record topology change.  Version guard invalidates live iterators.
    void invalidateStructure()
    {
        s->dirty = true;
        ++s->version;
        if (s->policy == RebuildPolicy::Eager)
        {
            rebuild(*s);
            s->lastRebuildWasRead = false;
            return;
        }
        if (s->policy == RebuildPolicy::Adaptive)
        {
            if (s->lastRebuildWasRead)
            {
                // Pattern: read rebuilt the cache, then a topology edit came
                // immediately.  After two such alternating cycles, switch to
                // eager rebuilds for predictable per-write latency.
                ++s->alternatingStrikes;
                s->lastRebuildWasRead = false;
                if (s->alternatingStrikes >= 2)
                {
                    s->policy = RebuildPolicy::Eager;
                    rebuild(*s);
                }
            }
        }
    }

    // Deep copy into a brand new State.  Strong exception safety is provided
    // at assignment level by copy-and-swap.
    void copyFrom(const arrayWGraph& other)
    {
        std::shared_ptr<State> ns(new State(other.s->n, other.s->policy));
        ns->edgePos.reserve(other.s->e * 2 + 8);
        for (int i = 0; i < other.s->e; ++i)
        {
            growEdges(*ns);
            const UndirectedEdge& ed = other.s->edges[i];
            ns->edges[ns->e] = ed;
            ns->edgePos[edgeKey(ed.u, ed.v)] = ns->e;
            ++ns->e;
        }
        ns->dirty = true;
        rebuild(*ns);
        s.swap(ns);
    }

public:
    // Policy-based constructor; default remains Lazy for backward behavior.
    arrayWGraph(int numberOfVertices = 0, RebuildPolicy policy = RebuildPolicy::Lazy)
    {
        if (numberOfVertices < 0)
            throw illegalParameterValue("number of vertices must be >= 0");
        s.reset(new State(numberOfVertices, policy));
    }

    // Backward-compatible boolean policy: true = Lazy, false = Eager.
    arrayWGraph(int numberOfVertices, bool useLazyRebuild)
    {
        if (numberOfVertices < 0)
            throw illegalParameterValue("number of vertices must be >= 0");
        s.reset(new State(numberOfVertices,
                          useLazyRebuild ? RebuildPolicy::Lazy : RebuildPolicy::Eager));
    }

    arrayWGraph(const arrayWGraph<T>& other) { copyFrom(other); }

    arrayWGraph<T>& operator=(const arrayWGraph<T>& other)
    {
        if (this != &other)
        {
            arrayWGraph<T> tmp(other);     // build first; may throw safely
            s.swap(tmp.s);                 // old State lives on in tmp/iterators
        }
        return *this;
    }

    arrayWGraph(arrayWGraph<T>&& other) noexcept : s(std::move(other.s)) {}
    arrayWGraph<T>& operator=(arrayWGraph<T>&& other) noexcept
    {
        if (this != &other) s = std::move(other.s);
        return *this;
    }

    // ---- graph<T> interface ----
    int numberOfVertices() const { return s->n; }
    int numberOfEdges() const { return s->e; }
    bool directed() const { return false; }
    bool weighted() const { return true; }

    bool existsEdge(int i, int j) const
    {
        if (i < 1 || j < 1 || i > s->n || j > s->n || i == j) return false;
        ensureBuilt();                      // keep lazy read semantics observable
        return findEdge(i < j ? i : j, i < j ? j : i) >= 0;
    }

    void insertEdge(edge<T>* theEdge)
    {// Official interface: reads *theEdge, does NOT take ownership.
        int v1 = theEdge->vertex1();
        int v2 = theEdge->vertex2();
        checkAllowedEdge(v1, v2);
        T w = theEdge->weight();
        int a = v1 < v2 ? v1 : v2;
        int b = v1 < v2 ? v2 : v1;
        int idx = findEdge(a, b);
        if (idx >= 0)
        {
            // Weight-only update.  Arc stores edgeIndex, so every reader
            // (including already-live iterators) sees edges[idx].weight at once.
            s->edges[idx].weight = w;
            return;
        }
        growEdges(*s);
        int ni = s->e;
        s->edges[ni].u = a;
        s->edges[ni].v = b;
        s->edges[ni].weight = w;
        s->edgePos[edgeKey(a, b)] = ni;
        ++s->e;
        invalidateStructure();
    }

    // Zero-heap-allocation convenience overload for project code.
    void insertEdge(int v1, int v2, const T& w)
    {
        weightedEdge<T> e(v1, v2, w);
        insertEdge(&e);
    }

    void eraseEdge(int i, int j)
    {
        if (i < 1 || j < 1 || i > s->n || j > s->n || i == j) return;
        int a = i < j ? i : j;
        int b = i < j ? j : i;
        int idx = findEdge(a, b);
        if (idx < 0) return;
        int last = --s->e;
        if (idx != last)
        {
            s->edges[idx] = s->edges[last];
            s->edgePos[edgeKey(s->edges[idx].u, s->edges[idx].v)] = idx;
        }
        s->edgePos.erase(edgeKey(a, b));
        invalidateStructure();
    }

    int degree(int theVertex) const
    {
        checkVertex(theVertex);
        ensureBuilt();
        return s->count[theVertex];
    }
    int outDegree(int theVertex) const { return degree(theVertex); }
    int inDegree(int theVertex) const { return degree(theVertex); }

    // Iterator keeps the State alive via shared_ptr.  It remains valid across
    // graph destruction/assignment; a topology edit of this State bumps
    // version and makes further use throw std::logic_error.
    class myIterator : public vertexIterator<T>
    {
    public:
        myIterator(const std::shared_ptr<State>& theState, int theCur, int theEnd)
            : state(theState), version(theState->version), cur(theCur), end(theEnd) {}

        ~myIterator() {}

        int next()
        {
            checkValid();
            if (cur >= end) return 0;
            return state->arcs[cur++].to;
        }

        int next(T& theWeight)
        {
            checkValid();
            if (cur >= end) return 0;
            const Arc& a = state->arcs[cur++];
            theWeight = state->edges[a.edgeIndex].weight;
            return a.to;
        }

    protected:
        std::shared_ptr<State> state;
        unsigned long long version;
        int cur;
        int end;

        void checkValid() const
        {
            if (version != state->version)
                throw std::logic_error("arrayWGraph iterator invalidated by a topology change");
        }
    };

    vertexIterator<T>* iterator(int theVertex)
    {
        checkVertex(theVertex);
        ensureBuilt();
        return new myIterator(s, s->start[theVertex],
                              s->start[theVertex] + s->count[theVertex]);
    }

    void output(ostream& out) const
    {
        ensureBuilt();
        for (int v = 1; v <= s->n; ++v)
        {
            out << "Vertex " << v << " =";
            for (int k = s->start[v]; k < s->start[v] + s->count[v]; ++k)
                out << "  " << s->arcs[k].to
                    << "(" << s->edges[s->arcs[k].edgeIndex].weight << ")";
            out << endl;
        }
    }

    // Theoretical storage estimate (bytes): arcs[] {int,int} + start/count.
    static double adjacencyMemoryBytes(int vertices, int edges)
    {
        return 2.0 * edges * sizeof(Arc) + (vertices + 2) * 2.0 * sizeof(int);
    }

    // Theoretical edge-list storage (bytes), kept for O(1)-average rebuilding.
    static double edgeListMemoryBytes(int edges)
    {
        return 1.0 * edges * sizeof(UndirectedEdge);
    }

    // ---- policy / maintenance helpers (non-virtual) ----
    void flush()
    {
        if (s->dirty) rebuild(*s);
        s->lastRebuildWasRead = false;     // explicit flush is not a read-triggered rebuild
    }

    int rebuildsDone() const { return s->rebuildCount; }
    RebuildPolicy rebuildPolicy() const { return s->policy; }
    bool lazyRebuildEnabled() const { return s->policy != RebuildPolicy::Eager; }

    void setRebuildPolicy(RebuildPolicy p)
    {
        s->policy = p;
        s->lastRebuildWasRead = false;
        s->alternatingStrikes = 0;
        if (p == RebuildPolicy::Eager && s->dirty) rebuild(*s);
    }

    void setLazyRebuild(bool enable)
    {
        setRebuildPolicy(enable ? RebuildPolicy::Lazy : RebuildPolicy::Eager);
    }

    void clear()
    {
        s->e = 0;
        s->edgePos.clear();
        invalidateStructure();
    }

    void buildFromEdges(int cnt, const int* u, const int* v, const T* w)
    {// Bulk replace edges. Average O(cnt) thanks to hash duplicate lookup.
     // Strong exception safety: build into a fresh temporary State and commit
     // by swap only after the whole batch succeeded.  Live iterators retain
        // the old State as a safe immutable snapshot.
        if (cnt < 0) throw illegalParameterValue("negative edge count");
        if (cnt > 0 && (u == NULL || v == NULL || w == NULL))
            throw illegalParameterValue("null edge array");
        arrayWGraph<T> tmp(s->n, s->policy);
        tmp.s->rebuildCount = s->rebuildCount;
        tmp.s->edgePos.reserve(cnt * 2 + 8);
        for (int i = 0; i < cnt; ++i)
        {
            checkAllowedEdge(u[i], v[i]);
            int a = u[i] < v[i] ? u[i] : v[i];
            int b = u[i] < v[i] ? v[i] : u[i];
            int idx = -1;
            unordered_map<unsigned long long, int>::const_iterator it =
                tmp.s->edgePos.find(edgeKey(a, b));
            if (it != tmp.s->edgePos.end()) idx = it->second;
            if (idx >= 0)
            {
                tmp.s->edges[idx].weight = w[i];
            }
            else
            {
                growEdges(*tmp.s);
                int ni = tmp.s->e;
                tmp.s->edges[ni].u = a;
                tmp.s->edges[ni].v = b;
                tmp.s->edges[ni].weight = w[i];
                tmp.s->edgePos[edgeKey(a, b)] = ni;
                ++tmp.s->e;
            }
        }
        tmp.invalidateStructure();
        s.swap(tmp.s);
    }
};

template <class T>
ostream& operator<<(ostream& out, const arrayWGraph<T>& x)
{
    x.output(out);
    return out;
}

#endif
