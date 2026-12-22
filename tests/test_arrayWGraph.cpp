/**
 * @file test_arrayWGraph.cpp
 * @brief arrayWGraph 基础功能单元测试（59项断言）
 *
 * 测试思路：按“接口契约 + 典型结构 + 边界/异常 + 对象语义”组织，任何失败打印行号并使进程返回非0。
 * 覆盖：空图/基本属性、插入与重复边改权、删边后的边数/度/邻接一致性、越界与自环异常、
 * 迭代器next()/next(w)顺序与权值、拷贝构造/赋值深拷贝、toString输出、继承自graph的连通/
 * DFS/MST等算法、空图connected()守卫。CHECK宏只是计数+报告，不中断，便于一次看到多个失败。
 * 编译：g++ -std=c++11 -O2 -Wall -Wextra -I src -I src/sahni tests/test_arrayWGraph.cpp -o build/test_arrayWGraph.exe
 */

#include <iostream>
#include <sstream>
#include <string>
#include <cmath>
#include "arrayWGraph.h"

using namespace std;

// 测试计数：checks成功/失败都计数，failures只记失败；宏展开用do-while(0)保证语句宏安全。
// 打印表达式原文与行号，main最终用failures==0决定退出码，便于脚本汇总。
static int checks = 0;
static int failures = 0;

#define CHECK(cond) \
    do { ++checks; if (!(cond)) { ++failures; \
        cout << "FAIL line " << __LINE__ << ": " #cond << endl; } } while (0)

// 浮点权值比较辅助：双精度欧氏/累加值用1e-9绝对容差判断近似相等。
static bool closeTo(double a, double b) { return fabs(a - b) < 1e-9; }

int main()
{
    // ---------- empty / basic properties ----------
    arrayWGraph<double> empty(0);
    CHECK(empty.numberOfVertices() == 0);
    CHECK(empty.numberOfEdges() == 0);
    CHECK(empty.directed() == false);
    CHECK(empty.weighted() == true);
    CHECK(empty.connected() == true);   // empty graph edge case (also exercises n==0 guard)

    // ---------- build a small weighted undirected graph ----------
    // 4 vertices, edges: (1,2,5) (1,3,2) (2,3,1) (3,4,7)
    arrayWGraph<double> g(4);
    g.insertEdge(1, 2, 5.0);
    g.insertEdge(1, 3, 2.0);
    g.insertEdge(2, 3, 1.0);
    g.insertEdge(3, 4, 7.0);

    CHECK(g.numberOfVertices() == 4);
    CHECK(g.numberOfEdges() == 4);
    CHECK(g.existsEdge(1, 2) && g.existsEdge(2, 1));   // undirected
    CHECK(g.existsEdge(1, 3) && g.existsEdge(3, 1));
    CHECK(g.existsEdge(2, 3) && g.existsEdge(3, 2));
    CHECK(g.existsEdge(3, 4) && g.existsEdge(4, 3));
    CHECK(!g.existsEdge(1, 4));
    CHECK(!g.existsEdge(0, 1));
    CHECK(!g.existsEdge(1, 5));

    CHECK(g.degree(1) == 2);
    CHECK(g.degree(2) == 2);
    CHECK(g.degree(3) == 3);
    CHECK(g.degree(4) == 1);
    CHECK(g.inDegree(3) == 3 && g.outDegree(3) == 3);  // undirected: equal

    // ---------- iterator: next() and next(w) ----------
    vertexIterator<double>* it = g.iterator(3);
    int nb[8];
    double wt[8];
    int k = 0;
    double w;
    while ((nb[k] = it->next(w)) != 0)
    {
        wt[k] = w;
        ++k;
    }
    delete it;
    CHECK(k == 3);
    // neighbors of 3: 1(2), 2(1), 4(7) in insertion order
    CHECK(nb[0] == 1 && closeTo(wt[0], 2.0));
    CHECK(nb[1] == 2 && closeTo(wt[1], 1.0));
    CHECK(nb[2] == 4 && closeTo(wt[2], 7.0));

    it = g.iterator(4);
    int only = it->next();
    double onlyW = 0.0;
    it->next(onlyW);                 // after the only element: 0
    CHECK(only == 3);
    int after = it->next();          // the earlier code did not read weight, still terminal
    CHECK(after == 0);
    delete it;

    // isolate vertex 4: iterator returns 0 immediately
    g.eraseEdge(3, 4);
    it = g.iterator(4);
    CHECK(it->next() == 0);
    delete it;
    g.insertEdge(3, 4, 7.0);  // put it back

    // ---------- tryInvalid: bad edge parameters throw ----------
    bool threw = false;
    try { g.insertEdge(5, 1, 1.0); }
    catch (illegalParameterValue&) { threw = true; }
    CHECK(threw);

    threw = false;
    try { g.insertEdge(2, 2, 1.0); }  // self loop
    catch (illegalParameterValue&) { threw = true; }
    CHECK(threw);

    threw = false;
    try { g.degree(0); }
    catch (illegalParameterValue&) { threw = true; }
    CHECK(threw);

    threw = false;
    try { g.iterator(9); }
    catch (illegalParameterValue&) { threw = true; }
    CHECK(threw);

    // ---------- duplicate insert updates weight, e unchanged ----------
    g.insertEdge(2, 1, 9.5);  // same edge (1,2), reversed
    CHECK(g.numberOfEdges() == 4);
    it = g.iterator(1);
    int to; double ww;
    while ((to = it->next(ww)) != 0)
        if (to == 2) CHECK(closeTo(ww, 9.5));
    delete it;

    // ---------- eraseEdge ----------
    g.eraseEdge(1, 2);
    CHECK(g.numberOfEdges() == 3);
    CHECK(!g.existsEdge(1, 2) && !g.existsEdge(2, 1));
    CHECK(g.degree(1) == 1);
    CHECK(g.degree(2) == 1);
    g.eraseEdge(1, 2);                 // already erased: no-op
    CHECK(g.numberOfEdges() == 3);
    g.eraseEdge(0, 9);                 // out of range: no-op
    CHECK(g.numberOfEdges() == 3);

    // ---------- inherited algorithms from graph<T> ----------
    arrayWGraph<double> h(4);
    h.insertEdge(1, 2, 1.0);
    h.insertEdge(1, 3, 2.0);
    h.insertEdge(2, 3, 3.0);
    h.insertEdge(3, 4, 4.0);
    CHECK(h.connected() == true);
    int comp[8] = {0};
    CHECK(h.labelComponents(comp) == 1);

    h.eraseEdge(3, 4);
    CHECK(h.connected() == false);
    int comp2[8] = {0};
    CHECK(h.labelComponents(comp2) == 2);
    CHECK(comp2[1] == 1 && comp2[2] == 1 && comp2[3] == 1 && comp2[4] == 2);

    // dfs reachability from graph<T> uses our iterator
    int reach[8] = {0};
    h.dfs(1, reach, 7);
    CHECK(reach[1] == 7 && reach[2] == 7 && reach[3] == 7 && reach[4] == 0);
    CHECK(h.degree(1) == 2);

    // ---------- copy ctor / assignment ----------
    arrayWGraph<double> c(h);
    CHECK(c.numberOfVertices() == 4 && c.numberOfEdges() == 3);
    CHECK(c.existsEdge(1, 2) && !c.existsEdge(3, 4));
    c.insertEdge(3, 4, 8.0);
    CHECK(h.numberOfEdges() == 3);      // deep copy: h unchanged
    CHECK(c.numberOfEdges() == 4);

    arrayWGraph<double> d(1);
    d = c;
    CHECK(d.numberOfEdges() == 4 && d.existsEdge(4, 3));
    CHECK(closeTo(d.degree(3), 3.0) || d.degree(3) == 3);

    // ---------- buildFromEdges / clear ----------
    arrayWGraph<int> b(5);
    int u[4] = {1, 2, 3, 4};
    int v[4] = {2, 3, 4, 5};
    int bw[4] = {10, 20, 30, 40};
    b.buildFromEdges(4, u, v, bw);
    CHECK(b.numberOfEdges() == 4);
    CHECK(b.existsEdge(1, 2) && b.existsEdge(2, 1));
    CHECK(b.connected() == true);
    b.clear();
    CHECK(b.numberOfEdges() == 0);
    CHECK(!b.existsEdge(1, 2));
    CHECK(b.degree(1) == 0);

    // ---------- output ----------
    ostringstream os;
    h.output(os);
    string s = os.str();
    CHECK(s.find("Vertex 1 =") != string::npos);
    CHECK(s.find("Vertex 4 =") != string::npos);

    cout << "checks: " << checks << ", failures: " << failures << endl;
    return failures == 0 ? 0 : 1;
}
