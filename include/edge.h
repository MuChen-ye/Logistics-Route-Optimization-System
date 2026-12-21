// edge.h -- abstract class edge plus the two concrete edge classes used by
// the graph classes of the textbook (Program 16-1 family).
//
// Same interface as the textbook:
//   vertex1(), vertex2(), weight()

#ifndef EDGE_H
#define EDGE_H

template <class T>
class edge {
public:
    virtual ~edge() = default;
    virtual int vertex1() const = 0;
    virtual int vertex2() const = 0;
    virtual T weight() const = 0;
};

template <class T>
class weightedEdge : public edge<T> {
public:
    weightedEdge() : v1(0), v2(0), w() {}
    weightedEdge(int theVertex1, int theVertex2, T theWeight)
        : v1(theVertex1), v2(theVertex2), w(theWeight) {}

    int vertex1() const override { return v1; }
    int vertex2() const override { return v2; }
    T weight() const override { return w; }

private:
    int v1, v2;
    T w;
};

// For an unweighted graph edge<T> carries no real weight; weight() is 1.
template <class T>
class unweightedEdge : public edge<T> {
public:
    unweightedEdge(int theVertex1, int theVertex2) : v1(theVertex1), v2(theVertex2) {}

    int vertex1() const override { return v1; }
    int vertex2() const override { return v2; }
    T weight() const override { return T(1); }

private:
    int v1, v2;
};

#endif // EDGE_H
