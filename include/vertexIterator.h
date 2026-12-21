// vertexIterator.h -- abstract iterator over the vertices adjacent to one
// vertex (textbook chapter 16).  next() returns 0 when no vertex is left.

#ifndef VERTEX_ITERATOR_H
#define VERTEX_ITERATOR_H

template <class T>
class vertexIterator {
public:
    virtual ~vertexIterator() = default;
    virtual int next() = 0;
    virtual int next(T&) = 0;
};

#endif // VERTEX_ITERATOR_H
