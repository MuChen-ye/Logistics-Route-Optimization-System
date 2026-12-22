/**
 * @file test_cycle.cpp
 * @brief 规定方法 graph<T>::cycle() 的基础功能测试（16项断言）
 *
 * 思路：覆盖无向图判环的典型结构与边界——空图、单点、路径/树/森林（应无环），
 * 加一条闭合边、三角形、星形加弦、非连通图中仅一个分量有环、完全图K4、带double权值图。
 * 每个用例同时验证正反结果，能发现“总返回true/false”“漏分量”“父边误判”等错误；
 * 更充分的随机对拍与超长链测试在test_cycle_iter.cpp。
 */
#include <iostream>
#include "arrayWGraph.h"

using namespace std;

static int checks = 0, failures = 0;
#define CHECK(cond) \
    do { ++checks; if (!(cond)) { ++failures; \
        cout << "FAIL line " << __LINE__ << ": " #cond << endl; } } while (0)

// 测试辅助：向arrayWGraph<int>插入一条边，默认权值1；底层走项目零堆分配便捷重载。
static void add(arrayWGraph<int>& g, int u, int v, int w = 1)
{
    g.insertEdge(u, v, w);
}

int main()
{
    // empty / single vertex
    arrayWGraph<int> g0(0);
    CHECK(g0.cycle() == false);
    arrayWGraph<int> g1(1);
    CHECK(g1.cycle() == false);

    // path 1-2-3-4 : no cycle
    arrayWGraph<int> t(4);
    add(t, 1, 2); add(t, 2, 3); add(t, 3, 4);
    CHECK(t.cycle() == false);

    // add 1-4 : cycle
    add(t, 1, 4);
    CHECK(t.cycle() == true);

    // erase 1-4 : back to a tree
    t.eraseEdge(1, 4);
    CHECK(t.cycle() == false);

    // triangle
    arrayWGraph<int> tri(3);
    add(tri, 1, 2); add(tri, 2, 3); add(tri, 3, 1);
    CHECK(tri.cycle() == true);
    tri.eraseEdge(3, 1);
    CHECK(tri.cycle() == false);

    // star (tree)
    arrayWGraph<int> star(4);
    add(star, 1, 2); add(star, 1, 3); add(star, 1, 4);
    CHECK(star.cycle() == false);
    add(star, 2, 3);
    CHECK(star.cycle() == true);

    // disconnected: tree + tree + triangle in one component
    arrayWGraph<int> dis(9);
    add(dis, 1, 2); add(dis, 2, 3);            // tree
    add(dis, 4, 5);                           // tree
    add(dis, 6, 7); add(dis, 7, 8); add(dis, 8, 9); // path 6-7-8-9
    CHECK(dis.cycle() == false);
    add(dis, 9, 6);                           // triangle 6-7-9
    CHECK(dis.cycle() == true);

    // cycle in one component only (other components have no cycle)
    arrayWGraph<int> part(6);
    add(part, 1, 2); add(part, 2, 3);
    add(part, 4, 5); add(part, 4, 6); add(part, 5, 6);
    CHECK(part.cycle() == true);

    // complete graph K4
    arrayWGraph<int> k4(4);
    for (int i = 1; i <= 4; ++i)
        for (int j = i + 1; j <= 4; ++j)
            add(k4, i, j);
    CHECK(k4.numberOfEdges() == 6);
    CHECK(k4.cycle() == true);

    // path re-used as weighted graph with double weights
    arrayWGraph<double> wg(3);
    wg.insertEdge(1, 2, 1.5);
    wg.insertEdge(2, 3, 2.5);
    CHECK(wg.cycle() == false);
    wg.insertEdge(1, 3, 3.5);
    CHECK(wg.cycle() == true);

    cout << "cycle checks: " << checks << ", failures: " << failures << endl;
    return failures == 0 ? 0 : 1;
}
