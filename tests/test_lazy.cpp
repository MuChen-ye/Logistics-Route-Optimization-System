/**
 * @file test_lazy.cpp
 * @brief 重建策略、权值就地更新、迭代器保护与异常安全专项测试（64项断言）
 *
 * 测试思路：不只看查询结果，还用重建计数rebuildsDone/迭代器/原图状态等白盒可观测行为
 * 锁定优化不变量。覆盖：
 *   1) Lazy：连续insert不重建，首次degree/exists/iterator等读触发恰好一次重建；
 *   2) 纯改权：已有边再次insert只更新edges权值，不重建、不置脏、活迭代器读出11.25新值；
 *   3) 脏状态下改权：多次改权只在最终重建时采用最后权值；
 *   4) 同State拓扑修改：version递增使旧迭代器next()抛logic_error；Eager/flush/clear行为；
 *   5) Eager模式：每次新增/删除立即重建，纯改权仍不重建；
 *   6) Adaptive：读重建后紧接拓扑写累计两次自动切Eager并立即重建；策略切换/flush；
 *   7) 迭代器生命周期：图析构后shared_ptr<State>延寿仍可读完；拷贝赋值后旧迭代器读旧快照；
 *   8) buildFromEdges批量构建强异常安全：中途遇自环抛异常，原图边/权值与旧迭代器不变。
 */
#include <iostream>
#include <cmath>
#include "arrayWGraph.h"

using namespace std;

// 断言计数与失败计数；每个CHECK都执行并累计，便于回归时汇总64项是否全通过。
static int checks = 0, failures = 0;
#define CHECK(cond) \
    do { ++checks; if (!(cond)) { ++failures; \
        cout << "FAIL line " << __LINE__ << ": " #cond << endl; } } while (0)

int main()
{
    arrayWGraph<double> g(4);
    CHECK(g.rebuildsDone() == 0);

    // three inserts: no rebuild yet
    g.insertEdge(1, 2, 1.0);
    g.insertEdge(2, 3, 2.0);
    g.insertEdge(3, 4, 3.0);
    CHECK(g.numberOfEdges() == 3);
    CHECK(g.rebuildsDone() == 0);

    // first query triggers exactly one rebuild
    CHECK(g.degree(1) == 1);
    CHECK(g.rebuildsDone() == 1);
    CHECK(g.existsEdge(1, 4) == false);
    CHECK(g.rebuildsDone() == 1);          // no extra rebuild

    // insert then query -> one more rebuild
    g.insertEdge(1, 4, 4.0);
    CHECK(g.rebuildsDone() == 1);          // still lazy
    CHECK(g.existsEdge(4, 1) == true);
    CHECK(g.rebuildsDone() == 2);

    // erase then query
    g.eraseEdge(1, 4);
    CHECK(g.rebuildsDone() == 2);
    CHECK(g.degree(1) == 1);
    CHECK(g.rebuildsDone() == 3);

    // duplicate insert updates weight; iterator sees the new weight
    g.insertEdge(1, 2, 9.5);
    CHECK(g.numberOfEdges() == 3);
    vertexIterator<double>* it = g.iterator(1);
    int to; double w; bool found = false;
    while ((to = it->next(w)) != 0)
        if (to == 2 && fabs(w - 9.5) < 1e-9) found = true;
    delete it;
    CHECK(found);

    // ---------- weight-only update on a clean graph: no rebuild, live iterator stays valid ----------
    int beforeW = g.rebuildsDone();
    vertexIterator<double>* live = g.iterator(1);
    g.insertEdge(1, 2, 11.25);              // existing pair: only weight changes
    CHECK(g.rebuildsDone() == beforeW);     // topology unchanged -> no rebuild
    double liveWeight = 0.0; bool liveSawNewWeight = false;
    int nbr;
    while ((nbr = live->next(liveWeight)) != 0)
        if (nbr == 2 && fabs(liveWeight - 11.25) < 1e-9) liveSawNewWeight = true;
    delete live;
    CHECK(liveSawNewWeight);                // in-place refresh; iterator was not invalidated

    // weight update while topology is already dirty: edges[] is updated, rebuild sees final weight
    arrayWGraph<double> wd(3);
    wd.insertEdge(1, 2, 1.0);
    wd.insertEdge(1, 2, 8.0);
    CHECK(wd.rebuildsDone() == 0);
    vertexIterator<double>* wid = wd.iterator(1);
    double gotW = 0.0; wid->next(gotW); delete wid;
    CHECK(fabs(gotW - 8.0) < 1e-9 && wd.rebuildsDone() == 1);

    // ---------- topology edit invalidates a live iterator deterministically ----------
    arrayWGraph<int> inv(4);
    inv.insertEdge(1, 2, 1); inv.insertEdge(2, 3, 1);
    vertexIterator<int>* stale = inv.iterator(1); // forces rebuild, cache clean
    bool invalidThrown = false;
    try
    {
        inv.insertEdge(3, 4, 1);         // topology change bumps structureVersion
        stale->next();                   // must throw, not read stale/freed memory
    }
    catch (logic_error&) { invalidThrown = true; }
    CHECK(invalidThrown);
    delete stale;

    // ---------- eager policy: every topology edit rebuilds immediately ----------
    arrayWGraph<double> eg(5, false);
    CHECK(eg.lazyRebuildEnabled() == false);
    eg.insertEdge(1, 2, 1.0);
    CHECK(eg.rebuildsDone() == 1);
    eg.insertEdge(2, 3, 2.0);
    CHECK(eg.rebuildsDone() == 2);
    eg.insertEdge(1, 2, 7.0);               // weight-only still needs no rebuild
    CHECK(eg.rebuildsDone() == 2);
    vertexIterator<double>* ei = eg.iterator(1);
    double ew = 0.0; bool saw7 = false;
    while ((nbr = ei->next(ew)) != 0) if (nbr == 2 && fabs(ew - 7.0) < 1e-9) saw7 = true;
    delete ei;
    CHECK(saw7);
    eg.eraseEdge(2, 3);
    CHECK(eg.rebuildsDone() == 3);

    // runtime policy switch: eager flushes pending dirty work; lazy defers again
    arrayWGraph<int> pol(4);
    pol.insertEdge(1, 2, 1); pol.insertEdge(2, 3, 1);
    CHECK(pol.rebuildsDone() == 0 && pol.lazyRebuildEnabled());
    pol.setLazyRebuild(false);
    CHECK(pol.rebuildsDone() == 1 && !pol.lazyRebuildEnabled());
    pol.insertEdge(3, 4, 1);
    CHECK(pol.rebuildsDone() == 2);
    pol.setLazyRebuild(true);
    CHECK(pol.lazyRebuildEnabled());
    pol.insertEdge(1, 4, 1);
    CHECK(pol.rebuildsDone() == 2);
    CHECK(pol.existsEdge(1, 4));
    CHECK(pol.rebuildsDone() == 3);

    // ---------- Adaptive policy: alternation auto-switches to eager ----------
    {
        arrayWGraph<int> ad(4, arrayWGraph<int>::RebuildPolicy::Adaptive);
        CHECK(ad.rebuildPolicy() == arrayWGraph<int>::RebuildPolicy::Adaptive);
        ad.insertEdge(1, 2, 1);
        CHECK(ad.rebuildsDone() == 0);
        CHECK(ad.existsEdge(1, 2));                    // read -> rebuild #1
        CHECK(ad.rebuildsDone() == 1);
        ad.insertEdge(2, 3, 1);                        // topology write right after read: strike 1
        CHECK(ad.rebuildPolicy() == arrayWGraph<int>::RebuildPolicy::Adaptive);
        CHECK(ad.rebuildsDone() == 1);
        CHECK(ad.degree(2) == 2);                      // read -> rebuild #2
        CHECK(ad.rebuildsDone() == 2);
        ad.insertEdge(3, 4, 1);                        // strike 2 -> auto switch + rebuild #3
        CHECK(ad.rebuildPolicy() == arrayWGraph<int>::RebuildPolicy::Eager);
        CHECK(!ad.lazyRebuildEnabled());
        CHECK(ad.rebuildsDone() == 3);
        ad.insertEdge(1, 4, 1);                        // eager topology write -> rebuild #4
        CHECK(ad.rebuildsDone() == 4);
    }

    // ---------- shared State keeps iterators alive after graph destruction ----------
    {
        vertexIterator<int>* surviving = NULL;
        {
            arrayWGraph<int> temp(3);
            temp.insertEdge(1, 2, 10);
            temp.insertEdge(1, 3, 20);
            surviving = temp.iterator(1);
        }                                             // graph destroyed here
        int sumW = 0, vtx = 0, wval = 0;
        while ((vtx = surviving->next(wval)) != 0) sumW += wval;
        delete surviving;
        CHECK(sumW == 30);                            // State stayed alive via shared_ptr
    }

    // ---------- copy assignment swaps State; old iterator keeps old snapshot ----------
    {
        arrayWGraph<int> src(3), dst(3);
        src.insertEdge(1, 2, 5);
        dst.insertEdge(1, 3, 9);
        vertexIterator<int>* oldIt = src.iterator(1);
        src = dst;                                    // copy-and-swap, src now sees edge (1,3)
        int oldW = 0;
        int v1 = oldIt->next(oldW);
        delete oldIt;
        CHECK(v1 == 2 && oldW == 5);                  // iterator still reads old State
        CHECK(!src.existsEdge(1, 2) && src.existsEdge(1, 3));
    }

    // ---------- failed bulk build is strongly exception-safe ----------
    {
        arrayWGraph<int> safe(4);
        safe.insertEdge(1, 2, 5);
        vertexIterator<int>* beforeIt = safe.iterator(1);
        int badU[3] = {1, 2, 3};
        int badV[3] = {2, 3, 3};              // third "edge" is a self-loop -> throws
        int badW[3] = {7, 8, 9};
        bool threw = false;
        try { safe.buildFromEdges(3, badU, badV, badW); }
        catch (illegalParameterValue&) { threw = true; }
        CHECK(threw);
        CHECK(safe.numberOfEdges() == 1 && safe.existsEdge(1, 2) && !safe.existsEdge(2, 3));
        int wt = 0;
        int to = beforeIt->next(wt);
        delete beforeIt;
        CHECK(to == 2 && wt == 5);             // old iterator kept the untouched old State
        vertexIterator<int>* afterIt = safe.iterator(1);
        int afterW = 0; int afterTo = afterIt->next(afterW);
        delete afterIt;
        CHECK(afterTo == 2 && afterW == 5);    // committed graph still has original weight
    }

    // flush(): explicit rebuild, then no redundant rebuild
    int before = g.rebuildsDone();
    g.insertEdge(2, 4, 5.0);
    g.flush();
    CHECK(g.rebuildsDone() == before + 1);
    g.flush();
    CHECK(g.rebuildsDone() == before + 1);

    // buildFromEdges is lazy as well
    arrayWGraph<int> b(5);
    int u[4] = {1, 2, 3, 4};
    int v[4] = {2, 3, 4, 5};
    int bw[4] = {10, 20, 30, 40};
    int beforeB = b.rebuildsDone();
    b.buildFromEdges(4, u, v, bw);
    CHECK(b.numberOfEdges() == 4);
    CHECK(b.rebuildsDone() == beforeB);
    CHECK(b.existsEdge(1, 2) == true);
    CHECK(b.rebuildsDone() == beforeB + 1);

    // copy keeps all structure correct (rebuild happens inside copy)
    arrayWGraph<int> c(b);
    CHECK(c.numberOfEdges() == 4 && c.existsEdge(3, 4));
    CHECK(c.connected());

    // clear is lazy and empties graph on next query
    int beforeC = b.rebuildsDone();
    b.clear();
    CHECK(b.numberOfEdges() == 0);
    CHECK(b.rebuildsDone() == beforeC);
    CHECK(b.degree(1) == 0);
    CHECK(b.rebuildsDone() == beforeC + 1);

    cout << "lazy checks: " << checks << ", failures: " << failures << endl;
    return failures == 0 ? 0 : 1;
}
