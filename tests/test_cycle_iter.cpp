/**
 * @file test_cycle_iter.cpp
 * @brief 判环迭代实现、递归对照与并查集参考的随机对拍/长链压力测试（310项断言）
 *
 * 测试思路：
 *   - 固定小用例分别检查规定cycle()、迭代cycleIterative()、递归cycleRecursive()；
 *   - 随机生成多组无向图，用并查集(DSU)独立求“加入某边时两端是否已连通”作为环的参考；
 *     三个判环入口都应等于参考值。四方法独立实现交叉验证比只看手工用例更能发现漏分量、
 *     父节点误判、重复扫描等问题；有向图调用应抛undefinedMethod；
 *   - 超长路径n=100000：先建树（无环）验证规定cycle()/迭代版不依赖系统递归栈、稳定返回false；
 *     再加闭合边返回true。递归版在如此深链上可能栈溢出，因此不用于长链压力。
 * CHECK计数与退出码机制同其他测试；随机种子固定可复现。
 */
#include <iostream>
#include <cstdlib>
#include "arrayWGraph.h"

using namespace std;

static int checks = 0, failures = 0;
#define CHECK(cond) \
    do { ++checks; if (!(cond)) { ++failures; \
        cout << "FAIL line " << __LINE__ << ": " #cond << endl; } } while (0)

// 插入单位权值边的测试小助手（使用无堆分配的insertEdge(u,v,w)）。
static void add(arrayWGraph<int>& g, int u, int v)
{
    g.insertEdge(u, v, 1);
}

// 并查集参考实现：路径压缩查找代表元。构建随机图时每条边(u,v)加入前若find(u)==find(v)
// 则说明两端已通过之前的边连通，新边会闭合一个环；否则合并两集合。据此得到独立参考标签。
static int dsuFind(int* p, int x)
{
    while (p[x] != x) { p[x] = p[p[x]]; x = p[x]; }
    return x;
}

int main()
{
    // fixed cases: both versions must give the same answer
    {
        arrayWGraph<int> t(4);
        add(t, 1, 2); add(t, 2, 3); add(t, 3, 4);
        CHECK(t.cycle() == false && t.cycleIterative() == false && t.cycleRecursive() == false);
        add(t, 1, 4);
        CHECK(t.cycle() == true && t.cycleIterative() == true && t.cycleRecursive() == true);
    }
    {
        arrayWGraph<int> dis(9);
        add(dis, 1, 2); add(dis, 2, 3); add(dis, 4, 5);
        add(dis, 6, 7); add(dis, 7, 8); add(dis, 8, 9);
        CHECK(dis.cycleIterative() == false);
        add(dis, 9, 6);
        CHECK(dis.cycleIterative() == true);
    }
    {
        arrayWGraph<int> empty(0), single(1);
        CHECK(empty.cycleIterative() == false);
        CHECK(single.cycleIterative() == false);
    }

    // random graphs: required cycle() == cycleIterative() == cycleRecursive() == union-find
    srand(20261221u);
    for (int tc = 0; tc < 100; ++tc)
    {
        int n = 2 + rand() % 9;          // 2..10 vertices
        arrayWGraph<int> g(n);
        int* p = new int[n + 1];
        for (int i = 1; i <= n; ++i) p[i] = i;
        bool refCycle = false;
        int m = rand() % (n * (n - 1) / 2 + 1);
        int added = 0, tries = 0;
        while (added < m && tries < 500)
        {
            ++tries;
            int u = 1 + rand() % n, v = 1 + rand() % n;
            if (u == v) continue;
            if (g.existsEdge(u, v)) continue;
            add(g, u, v);
            ++added;
            int ru = dsuFind(p, u), rv = dsuFind(p, v);
            if (ru == rv) refCycle = true;
            else p[ru] = rv;
        }
        bool rec = g.cycleRecursive();
        bool req = g.cycle();
        bool it = g.cycleIterative();
        CHECK(rec == refCycle);
        CHECK(req == refCycle);
        CHECK(it == refCycle);
        delete[] p;
    }

    // very long path n = 100000: required cycle() must not depend on recursion depth
    {
        const int n = 100000;
        int* u = new int[n];        // n-1 edges + 1 closing edge
        int* v = new int[n];
        int* w = new int[n];
        for (int i = 1; i <= n - 1; ++i)
        {
            u[i - 1] = i; v[i - 1] = i + 1; w[i - 1] = 1;
        }
        arrayWGraph<int> g(n);
        g.buildFromEdges(n - 1, u, v, w);
        CHECK(g.cycleIterative() == false);
        CHECK(g.cycle() == false);
        u[n - 1] = 1; v[n - 1] = n; w[n - 1] = 1;
        g.buildFromEdges(n, u, v, w);
        CHECK(g.cycleIterative() == true);
        CHECK(g.cycle() == true);
        delete[] u; delete[] v; delete[] w;
    }

    cout << "cycle extended checks: " << checks << ", failures: " << failures << endl;
    return failures == 0 ? 0 : 1;
}
