// linked adjacency list representation of a weighted graph

#ifndef linkedWGraph_
#define linkedWGraph_


#include <iostream>
#include <sstream>
#include "linkedWDigraph.h"
#include "weightedEdge.h"


using namespace std;

template <class T>
class linkedWGraph : public linkedWDigraph<T>
{
   public:
      linkedWGraph(int numberOfVertices = 0)
         : linkedWDigraph<T>(numberOfVertices) {}
   
      bool directed() const {return false;}
   
      void insertEdge(edge<T> *theEdge)
      {// Insert an edge.
         int oldE = this->e;
         linkedWDigraph<T>::insertEdge(theEdge);
         if (this->e > oldE)
         {// new edge
            linkedWDigraph<T>::insertEdgeNoCheck(new weightedEdge<T>
                              (theEdge->vertex2(),
                               theEdge->vertex1(),
                               theEdge->weight()));
            this->e--;  // compenstate for extra increment
         }
      }
      
      void insertEdgeNoCheck(edge<T> *theEdge)
      {// Insert an edge. No validation checks performed.
            linkedWDigraph<T>::insertEdgeNoCheck(theEdge);
            linkedWDigraph<T>::insertEdgeNoCheck(new weightedEdge<T>
                              (theEdge->vertex2(),
                               theEdge->vertex1(),
                               theEdge->weight()));
            this->e--;
      }
   
      void eraseEdge(int i, int j)
      {
         int oldE = this->e;
         linkedWDigraph<T>::eraseEdge(i, j);
         if (oldE > this->e) // edge exists
         {
            linkedWDigraph<T>::eraseEdge(j, i);
            this->e++;
         }
      }
      
      int degree(int theVertex) const
      {
         this->checkVertex(theVertex);
         return this->aList[theVertex].size();
      }

      int outDegree(int theVertex) const {return degree(theVertex);}
      
      int inDegree(int theVertex) const {return degree(theVertex);}
};
#endif
