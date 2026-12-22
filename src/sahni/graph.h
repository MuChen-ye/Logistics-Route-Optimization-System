// abstract class graph
// abstract data type specification for graph data structure
// includes methods that are representation independent

#ifndef graph_
#define graph_

#include "edge.h"
#include "vertexIterator.h"
#include "arrayQueue.h"
#include "arrayStack.h"
#include "myExceptions.h"
#include "binNode.h"
#include "weightedEdge.h"
#include "minHeap.h"
#include "fastUnionFind.h"
#include "arrayListWithIterator.h"

using namespace std;

template<class T>
class graph 
{
   public:
      virtual ~graph() {}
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
      virtual void output(ostream&) const = 0;

      // implementation independent methods
      virtual void bfs(int v, int reach[], int label)
      {// Breadth-first search. reach[i] is set to label for
       // all vertices reachable from vertex v.
         arrayQueue<int> q(10);
         reach[v] = label;
         q.push(v);
         while (!q.empty())
         {
            // remove a labeled vertex from the queue
            int w = q.front();
            q.pop();
   
            // mark all unreached vertices adjacent from w
            vertexIterator<T> *iw = iterator(w);
            int u;
            while ((u = iw->next()) != 0)
               // visit an adjacent vertex of w
               if (reach[u] == 0)
               {// u is an unreached vertex
                  q.push(u);
                  reach[u] = label; // mark reached
               }
            delete iw;
         }
      }

      void dfs(int v, int reach [], int label)
      {// Depth-first search. reach[i] is set to label for all
       // vertices reachable from vertex v
         graph<T>::reach = reach;
         graph<T>::label = label;
         rDfs(v);
      }

      int* findPath(int theSource, int theDestination)
      {// Find a path from theSource to theDestination. Return the
       // path in an array using positions 1 on up. path[0] is
       // path length. Return NULL if there is no path.
         // initialize for recursive path finder
         int n = numberOfVertices();
         path = new int [n + 1];
         path[1] = theSource;      // first vertex is always s
         length = 1;               // current path length + 1
         destination = theDestination;
         reach = new int [n + 1];
         for (int i = 1; i <= n; i++)
            reach[i] = 0;
         
         // search for path
         if (theSource == theDestination || rFindPath(theSource))
            // a path was found
            path[0] = length - 1;
         else
         {
            delete [] path;
            path = NULL;
         }
        
         delete [] reach;
         return path;
      }

      bool connected()
      {// Return true iff graph is connected.
         // make sure this is an undirected graph
         if (directed())
            throw undefinedMethod
            ("graph::connected() not defined for directed graphs");
   
         // 【本项目修补说明】原官方实现在此直接 new int[n+1] 并 dfs(1,...)：
         // (1) new int[] 未初始化，reach内容随机导致结果不稳定；(2) n==0时访问顶点1越界。
         // 修补：空图按图论惯例视为连通直接返回true；下面显式清零reach并最终释放。
         int n = numberOfVertices();
         if (n <= 0)
            return true;             // empty graph is conventionally connected
      
         reach = new int [n + 1];  // by default reach[i] = 0
         for (int i = 0; i <= n; i++)
            reach[i] = 0;          // GCC: new int[] is not zero-initialized
         
         // mark vertices reachable from vertex 1
         dfs(1, reach, 1);
         
         // check if all vertices marked
         bool ok = true;
         for (int i = 1; i <= n; i++)
            if (reach[i] == 0)
            {
               ok = false;
               break;
            }
         delete [] reach;
         return ok;
      }

      // ==================== 【本项目新增】无向图判环：规定公有方法 ====================
      // 功能：判断无向图（允许不连通、允许空图/单点）是否含至少一个环。
      // 为什么规定方法做成迭代而不是递归：
      //   递归DFS在n个顶点的长链上调用栈深度可达O(n)，n很大时可能栈溢出；
      //   题目要求具有稳健的正确性/复杂度保证，所以公有cycle()直接委托显式帧栈版
      //   cycleIterative()，递归版仅保留为cycleRecursive()教学对照。
      // 判定依据（细节与证明见cycleIterative及报告1.4.3）：
      //   对无向图做DFS，记录visited与每个顶点的父节点；扫描u的邻边时若遇到
      //   “已访问且v!=u的父节点”，则存在一条非树回边(u,v)，它和DFS树上u到v的路径
      //   构成环。无向图每条边存两个方向，必须排除回到父节点的树边反向，否则误报。
      //   有向图不适用此无向父节点规则，故directed()为真抛undefinedMethod。
      // 时间复杂度 O(n+e)（每顶点/每条邻接项只扫描一次）；额外空间 O(n)（visited+帧数组），
      //   不依赖系统调用栈深度。返回true当且仅当存在环。
      bool cycle()
      {// Required public cycle predicate for undirected graphs.
       // The required method is deliberately iterative: a chain of n
       // vertices would otherwise recurse O(n) deep and may overflow the
       // call stack.  It delegates to cycleIterative(); see that method
       // for the explicit frame-stack algorithm and proof outline.
         if (directed())
            throw undefinedMethod
            ("graph::cycle() not defined for directed graphs");
         return cycleIterative();
      }

      // 【本项目新增】递归参考版：仅作教学对照/随机对拍基准，不是规定入口。
      // 与迭代版做完全相同的DFS与父节点判断，但由系统递归调用栈保存(u,parent,下一邻点)。
      // 外层for对每个未访问顶点起一次DFS，保证不连通图各分量都检查；found后提前结束。
      // 复杂度：时间O(n+e)、空间O(n)（visited+递归栈）；最坏路径链深度O(n)可能栈溢出。
      // 因此生产/规定调用用cycle()，本函数只建议在n较小或原理演示时使用。
      bool cycleRecursive()
      {// Teaching/reference recursive version, kept for comparison with
       // cycleIterative().  DFS with a parent pointer: a visited neighbour
       // that is not the parent of the current vertex closes a cycle.
       // All components are examined.  Time O(n + e), extra space O(n),
       // but recursion depth can be O(n); use cycle()/cycleIterative() on
       // long chains.
         if (directed())
            throw undefinedMethod
            ("graph::cycleRecursive() not defined for directed graphs");
         int n = numberOfVertices();
         if (n <= 0)
            return false;
         bool* visited = new bool[n + 1];
         for (int i = 0; i <= n; ++i)
            visited[i] = false;
         bool found = false;
         for (int s = 1; s <= n && !found; ++s)
            if (!visited[s])
               found = rCycle(s, 0, visited);
         delete [] visited;
         return found;
      }

      // 【本项目新增】显式帧栈迭代DFS判环（规定cycle()的实际算法）。
      // 用程序员管理的数组模拟系统递归栈，每个栈帧包含：
      //   stV[top]     当前顶点 u
      //   stParent[top]到达u的父顶点（根为0，用于排除树边的反向误判）
      //   stIt[top]    指向u尚未扫描完的邻接迭代器（从iterator(u)创建）
      // 算法流程：
      //   1) directed()为真抛undefinedMethod；n<=0空图无环返回false。
      //   2) visited[0..n]初始false；stV/stParent/stIt长度为n+1，栈最大深度不超过n。
      //   3) 外层s=1..n找每个尚未访问的顶点作为新DFS树根：visited[s]=true，
      //      压入帧(s,0,iterator(s))，top=1。外层保证处理所有连通分量。
      //   4) 内层while top>0且未找到环：
      //        u=stV[top-1], parent=stParent[top-1]，取该帧迭代器下一个邻点v。
      //        - v==0：u的邻接表耗尽，delete该帧迭代器，弹栈top--，回溯父帧；
      //        - v未访问：v是u的树孩子，visited[v]=true，压入帧(v,u,iterator(v))，top++；
      //        - v已访问且v!=parent：u到v遇到非树回边，在无向图中必形成环，found=true。
      //        （若v==parent说明只是无向边v->u的反向，树边不能算环，跳过继续。）
      //   5) 找到环或当前分量DFS结束后，把栈中仍打开的迭代器逐个delete防止泄漏；
      //      found=true时外层循环因条件停止，不再访问其他分量。
      //   6) 统一delete[] stV/stParent/stIt/visited，返回found。
      // 复杂度：每个顶点恰入栈一次，每个iterator每邻接项next一次，总邻接项2e，
      //   故时间O(n+e)；visited与三个帧数组各O(n)，额外空间O(n)，不占系统递归栈。
      // 正确性：与递归DFS扫描次序/父节点规则等价；返回true当且仅当无向图有环。
      bool cycleIterative()
      {// Iterative DFS implementation of graph::cycle().
       // A frame stack holds (vertex, parent, active iterator).  Each arc is
       // examined once, so time O(n + e); space O(n) for the frame stack.
         if (directed())
            throw undefinedMethod
            ("graph::cycleIterative() not defined for directed graphs");
         int n = numberOfVertices();
         if (n <= 0)
            return false;
         bool* visited = new bool[n + 1];
         for (int i = 0; i <= n; ++i)
            visited[i] = false;
         int* stV = new int[n + 1];
         int* stParent = new int[n + 1];
         vertexIterator<T>** stIt = new vertexIterator<T>*[n + 1];
         bool found = false;
         // 外层按编号枚举每个未访问顶点作为新DFS树根，覆盖非连通图所有分量。
         for (int s = 1; s <= n && !found; ++s)
         {
            if (visited[s])
               continue;
            int top = 0;
            // 根帧：父节点0（不存在，任何已访问邻点都不会等于它）；创建根迭代器。
            visited[s] = true;
            stV[top] = s;
            stParent[top] = 0;
            stIt[top] = iterator(s);
            ++top;
            while (top > 0 && !found)
            {
               int u = stV[top - 1];
               int parent = stParent[top - 1];
               // 只看当前帧迭代器的下一个邻点；next()返回0表示u的邻接项已耗尽。
               int v = stIt[top - 1]->next();
               if (v == 0)
               {
                  delete stIt[top - 1];  // 帧结束必须先释放该顶点迭代器防泄漏
                  --top;                 // 回溯到父顶点帧
                  continue;
               }
               if (!visited[v])
               {
                  // 发现未访问邻点：树边u->v，v入栈成为新的栈顶帧，父节点为u。
                  visited[v] = true;
                  stV[top] = v;
                  stParent[top] = u;
                  stIt[top] = iterator(v);
                  ++top;
               }
               else if (v != parent)
               {
                  // 已访问且不是父节点：无向图中是回边（祖先/已完成子孙），成环。
                  found = true;
               }
            }
            // 无论正常弹空还是因found提前退出，都把本分量栈里未释放的迭代器清掉。
            while (top > 0)
               delete stIt[--top];
         }
         delete[] stV;
         delete[] stParent;
         delete[] stIt;
         delete[] visited;
         return found;
      }

      int labelComponents(int c[])
      {// Label the components of an undirected graph. 
       // Return the number of components.
       // Set c[i] to be the component number of vertex i.
         // make sure this is an undirected graph
         if (directed())
            throw undefinedMethod
            ("graph::labelComponents() not defined for directed graphs");
   
         int n = numberOfVertices();
      
         // assign all vertices to no component
         for (int i = 1; i <= n; i++)
            c[i] = 0;
      
         label = 0;  // ID of last component
         // identify components
         for (int i = 1; i <= n; i++)
            if (c[i] == 0)  // vertex i is unreached
            {// vertex i is in a new component
               label++;
               bfs(i, c, label); // mark new component
            }
      
         return label;
      }
      
      bool topologicalOrder(int *theOrder)
      {// Return false iff the digraph has no topological order.
       // theOrder[0:n-1] is set to a topological order when
       // such an order exists.
         // make sure this is a digraph
         if (!directed())
            throw undefinedMethod
            ("graph::topologicalOrder() not defined for undirected graphs");
   
         int n = numberOfVertices();
         
         // compute in-degrees
         int *inDegree = new int [n + 1];
         fill(inDegree + 1, inDegree + n + 1, 0);
         for (int i = 1; i <= n; i++)
         {// edges out of vertex i
            vertexIterator<T> *ii = iterator(i);
            int u;
            while ((u = ii->next()) != 0)
               // visit an adjacent vertex of i
               inDegree[u]++;
         }
         
         // stack vertices with zero in-degree
         arrayStack<int> stack;
         for (int i = 1; i <= n; i++)
            if (inDegree[i] == 0)
               stack.push(i);
         
         // generate topological order
         int j = 0;  // cursor for array theOrder
         while (!stack.empty())
         {// select from stack
            int nextVertex = stack.top();
            stack.pop();
            theOrder[j++] = nextVertex;
            // update in-degrees
            vertexIterator<T> *iNextVertex = iterator(nextVertex);
            int u;
            while ((u = iNextVertex->next()) != 0)
            {// visit an adjacent vertex of nextVertex
               inDegree[u]--;
               if (inDegree[u] == 0)
                  stack.push(u);
            }
         }
         return (j == n);
      }


      int bipartiteCover(int *theLabel, int *theCover)
      {// Return -1 if the bipartite graph has no cover.
       // Return cover size if there is a cover.
       // theLabel is bipartite labeling, theLabel[i] = 1 iff i is in A.
       // theCover[i], i >= 0 is set to the cover (if there is one).
         int n = numberOfVertices();
      
         // create structures
         int sizeOfA = 0;
         for (int i = 1; i <= n; i++) // find size of set A
            if (theLabel[i] == 1)
               sizeOfA++;
         int sizeOfB = n - sizeOfA;
         createBins(sizeOfB, n);
         int *newVerticesCovered = new int [n + 1];
            // vertex i covers newVerticesCovered[i] uncovered vertices of B
         bool *changed = new bool [n + 1];
            // changed[i] is true iff newVerticesCovered[i] has changed
            fill(changed + 1, changed + n + 1, false);
         bool *covered = new bool [n + 1];
            // covered[i] is true iff vertex i is covered
            fill(covered + 1, covered + n + 1, false);
         arrayStack<int> stack;
         
         // initialize
         for (int i = 1; i <= n; i++)
            if (theLabel[i] == 1)
            {// i is in A
               newVerticesCovered[i] = degree(i); // i covers this many
               insertBins(newVerticesCovered[i], i);
            }
         
         // construct cover
         int numberCovered = 0, // # of B vertices covered
             maxBin = sizeOfB;  // max bin that may be nonempty
         int coverSize = 0;     // number of A vertices in cover
         while (maxBin > 0)     // search all bins
            if (bin[maxBin] != 0)            // bin maxBin is not empty
            {
               int v = bin[maxBin];          // first vertex
               theCover[coverSize++] = v;    // add v to cover
               // label newly covered vertices
               vertexIterator<T> *iv = iterator(v);
               int j;
               while ((j = iv->next()) != 0)
               {
                  if (!covered[j])          // j not covered yet
                  {
                     covered[j] = true;
                     numberCovered++;
                     // update newVerticesCovered
                     vertexIterator<T> *ij = iterator(j);
                     int k;
                     while ((k = ij->next()) != 0)
                     {
                        newVerticesCovered[k]--;        // j does not count
                        if (!changed[k])
                        {
                           stack.push(k);  // stack once only
                           changed[k] = true;
                        }
                     }
                  }   
               }
               // update bins
               while (!stack.empty())
               {
                  int k = stack.top();
                  stack.pop();
                  changed[k] = false;
                  moveBins(sizeOfB, newVerticesCovered[k], k);
               }
            }
            else maxBin--; // go to next bin
         
         return (numberCovered == sizeOfB) ? coverSize : -1;
      }

      bool kruskal(weightedEdge<T> *spanningTreeEdges)
      {// Find a min cost spanning tree using Kruskal's method.
       // Return false iff the weighted undirected graph is not connected.
       // spanningTreeEdges[0:n-2] has the min-cost-tree edges when done.
         if (directed() || !weighted())
            throw undefinedMethod
            ("graph::kruskal() not defined for unweighted and directed graphs");
   
         int n = numberOfVertices();
         int e = numberOfEdges();
         // set up array of graph edges
         weightedEdge<T> *edge = new weightedEdge<T> [e + 1];
         int k = 0;        // cursor for edge[]
         for (int i = 1; i <= n; i++)
         {// get all edges incident to i
            vertexIterator<T> *ii = iterator(i);
            int j;
            T w;
            while ((j = ii->next(w)) != 0)
               if (i < j)  // add to edge array
                  edge[++k] = weightedEdge<int> (i, j, w);
         }
         // put edges in min heap
         minHeap<weightedEdge<T> > heap(1);
         heap.initialize(edge, e);
         
         fastUnionFind uf(n); // union/find structure
         
         // extract edges in cost order and select/reject
         k = 0;  // use as cursor for t now
         while (e > 0  && k < n - 1)
         {// spanning tree not complete & edges remain
            weightedEdge<T> x =  heap.top();
            heap.pop();
            e--;
            int a = uf.find(x.vertex1());
            int b = uf.find(x.vertex2());
            if (a != b)
            {// select edge x
               spanningTreeEdges[k++] = x;
               uf.unite(a,b);
            }
         }
         return (k == n - 1);
      }

      void bellmanFord(int s, T *d, int *p)
      {// Bellman and Ford algorithm to find the shortest paths from vertex s.
       // Graph may have edges with negative cost but should not have a
       // cycle with negative cost.
       // Shortest distances from s are returned in d.
       // Predecessor info in returned p.
         if (!weighted())
            throw undefinedMethod
            ("graph::bellmanFord() not defined for unweighted graphs");
      
         int n = numberOfVertices();
         if (s < 1 || s > n)
            throw illegalParameterValue("illegal source vertex");
      
         // define two lists for vertices whose d has changed
         arrayList<int> *list1 = new arrayList<int>;
         arrayList<int> *list2 = new arrayList<int>;
        
         // define an array to record vertices that are in list2
         bool *inList2 = new bool [n+1];
      
         // initialize p[1:n] = 0 and inList2[1:n] = false
         fill(p + 1, p + n + 1, 0);
         fill(inList2 + 1, inList2 + n + 1, false);
      
         // set d[s] = d^0(s) = 0
         d[s] = 0;
         p[s] = s;  // p[i] != 0 means vertex i has been reached
                    // will later reset p[s] = 0
      
         // initialize list1
         list1->insert(0, s);
         
         // do n - 1 rounds of updating d
         for (int k = 1; k < n; k++)
         {
            if (list1->empty())
               break;  // no more changes possible
            // process vertices on list1
            for (arrayList<int>::iterator iList1 = list1->begin();
                 iList1 != list1->end(); ++iList1)
            {// update d for the neighbors v of vertex u = *iList1
               int u = *iList1;
               vertexIterator<T> *iu = iterator(u);
               int v;
               T w;
               while ((v = iu->next(w)) != 0)
               {
                  if (p[v] == 0 || d[u] + w < d[v])
                  {
                     // this is either the first path to v
                     // or is a shorter path than earlier ones
                     d[v] = d[u] + w;
                     p[v] = u;
                     // put v into list2 unless it is already there
                     if (!inList2[v])
                     {// put at end of list
                        list2->insert(list2->size(), v);
                        inList2[v] = true;
                     }
                  }
               }
            }
      
            // set list1 and list2 for next update round
            list1 = list2;
            list2 = new arrayList<int>;
      
            // reset inList2[1:n] to false
            for (arrayList<int>::iterator iList1 = list1->begin();
                 iList1 != list1->end(); ++iList1)
               inList2[*iList1] = false;
         }
         p[s] = 0;  // s has no predecessor
      }
   protected:
      static int *reach;
      static int *path;
      static int label;
      static int length;
      static int destination;
      static int* bin;   // pointer to first node in bin
      static binNode* node;

      // 【本项目新增】递归辅助：仅供cycleRecursive调用。
      // 进入时标记visited[u]=true并创建u的迭代器；逐个取邻点v：
      //   - v未访问：v是树孩子，递归rCycle(v,u,visited)，若子树找到环立即break；
      //   - v已访问且v!=parent：回边成环，found=true并break；
      //   - v==parent：这是树边u->parent的反向，跳过。
      // 提前返回前必须delete iu；递归每层各建一个迭代器，最坏同时O(n)个+调用栈O(n)。
      // 返回true表示从u可达的DFS子树中发现环；返回false则本子树为树无环。
      bool rCycle(int u, int parent, bool visited[])
      {// Recursive DFS helper for cycle(): u is current vertex,
       // parent is the vertex we came from (0 for a DFS root).
         visited[u] = true;
         vertexIterator<T>* iu = iterator(u);
         int v;
         bool found = false;
         while ((v = iu->next()) != 0)
         {
            if (!visited[v])
            {
               if (rCycle(v, u, visited))
               {
                  found = true;
                  break;
               }
            }
            else if (v != parent)
            {
               found = true;
               break;
            }
         }
         delete iu;
         return found;
      }

      void rDfs(int v)
      {// Recursive dfs method.
         reach[v] = label;
         vertexIterator<T> *iv = iterator(v);
         int u;
         while ((u = iv->next()) != 0)
            // visit an adjacent vertex of v
            if (reach[u] == 0) 
               rDfs(u);  // u is an unreached vertex
         delete iv;
      }
      
      bool rFindPath(int s)
      {// Real path finder, performs a depth-first search from s.
       // s should not equal the destination.
       // Return true iff a path to destination is found.
         reach[s] = 1;
         vertexIterator<T>* is = iterator(s);
         int u;
         while ((u = is->next()) != 0)
         {// visit an adjacent vertex of s
            if (reach[u] == 0)   // u is an unreached vertex
            {// move to vertex u
               path[++length] = u; // add u to path
               if (u == destination || rFindPath(u))
                  return true;
               // no path from u to destination
               length--;    // remove u from path
            }
         }
         delete is;
         return false;
      }

      void createBins(int b, int n)
      {// Create b empty bins and n nodes.
         bin = new int [b + 1];
         fill(bin, bin + b + 1, 0);
         node = new binNode [n + 1];
      }
      
      void insertBins(int b, int v)
      {// Insert v into bin b unless b is zero.
         if (b == 0)
            return;   // do not insert in bin 0
   
         node[v].left = b; // add at left end of bin b
         if (bin[b] != 0)  // bin b is not empty
            node[bin[b]].left = v;
         node[v].right = bin[b];
         bin[b] = v;
      }
      
      void moveBins(int bMax, int toBin, int v)
      {// Move vertex v from its current bin to bin toBin.
       // bMax is rightmost nonempty bin.
         // nodes to the left and right of v
         int l = node[v].left;
         int r = node[v].right;
      
         // delete v from current bin
         if (r != 0)  // v has a node to its left
            node[r].left = node[v].left;
         if (l > bMax || bin[l] != v) // not left-most one
            node[l].right = r;
         else  // left-most in bin l
            bin[l] = r;
      
         // add to bin toBin
         insertBins(toBin, v);
      }
};

template<> int* graph<bool>::reach = NULL;
template<> int graph<bool>::label = 0;
template<> int* graph<bool>::path = NULL;
template<> int graph<bool>::length = 0;
template<> int graph<bool>::destination = 0;
template<> int* graph<bool>::bin = NULL;
template<> binNode* graph<bool>::node = NULL;
template<> int* graph<int>::reach = NULL;
template<> int graph<int>::label = 0;
template<> int* graph<int>::path = NULL;
template<> int graph<int>::length = 0;
template<> int graph<int>::destination = 0;
template<> int* graph<int>::bin = NULL;
template<> binNode* graph<int>::node = NULL;
template<> int* graph<float>::reach = NULL;
template<> int graph<float>::label = 0;
template<> int* graph<float>::path = NULL;
template<> int graph<float>::length = 0;
template<> int graph<float>::destination = 0;
template<> int* graph<float>::bin = NULL;
template<> binNode* graph<float>::node = NULL;
template<> int* graph<double>::reach = NULL;
template<> int graph<double>::label = 0;
template<> int* graph<double>::path = NULL;
template<> int graph<double>::length = 0;
template<> int graph<double>::destination = 0;
template<> int* graph<double>::bin = NULL;
template<> binNode* graph<double>::node = NULL;
#endif
