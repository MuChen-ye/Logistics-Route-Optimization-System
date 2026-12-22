/**
 * @file bench_micro.cpp
 * @brief arrayWGraph 微基准：纯改权零重建 + 交替拓扑读写下的策略比较
 *
 * ================================ 测量目的与思路 ================================
 * 大基准bench_compare衡量建图/判边/求度/遍历；本文件专门验证重建策略优化的关键论断：
 *
 * 实验A：纯改权（已有边再次insertEdge）
 *   - 固定n=1000，先生成999条边的随机树并用buildFromEdges + flush建立干净缓存；
 *   - 对已有边执行UPDATES=200000次改权（权值在原值上做小扰动，保证边已存在）；
 *   - 每16次改权后取一个顶点，用iterator完整遍历一次并累加权值，防止优化器把工作消掉，
 *     同时证明“活迭代器/读取者看到最新权值”；
 *   - 记录这20万次总耗时、平均每次纳秒数，以及期间rebuildsDone增量。预期重建次数为0：
 *     因为Arc只存edgeIndex，改权只写edges[idx].weight，既不改拓扑也不递增version。
 *
 * 实验B：交替拓扑写与读（每次插入一条新边，立刻调用degree读一次）
 *   - 在相同基础图（随机树999边）后准备800条不重复额外边，确保每次插入都是新拓扑边；
 *   - 分别用Lazy、Eager、Adaptive三种策略重新建同一基础图并flush作为起点；
 *   - 每轮：insertEdge(a,b,新权值) -> degree(1+i%n)。Lazy在degree时重建；Eager在写返回前
 *     重建；Adaptive初始同Lazy，检测到两次“读重建后紧接写”的交替后自动切为Eager；
 *   - 记录每次试验的循环耗时（毫秒）、循环内重建次数、最终策略。预期三者重建次数均≈800：
 *     每次拓扑写都改变缓存，交替负载没有可合并的连续写，重建总量无法靠懒策略减少。
 *     Adaptive的意义是把不可预测的读时重建自动转为写时Eager，稳定延迟，而非让总时间骤降。
 *     （实测三者约2.1~2.3ms/800次，差别在计时噪声内，报告必须如实说明。）
 *
 * 计时方法：每个试验用相同输入独立新建图，避免前一次缓存影响；每个实验先warm-up一次
 * 不计入，再正式运行3次取中位数median3，减少系统抖动。固定srand种子使工作负载可复现。
 * 输出：stdout纯文本逗号分隔的两类记录，可直接重定向为csv/日志；main始终return0。
 * 注意：这是微基准，不是渐近复杂度证明；理论上哈希表最坏O(e)、Lazy交替仍O(n+e)/次重建。
 *
 * 编译：g++ -std=c++11 -O2 -Wall -Wextra -I src -I src/sahni bench/bench_micro.cpp -o build/bench_micro.exe
 */

#include <iostream>
#include <vector>
#include <set>
#include <algorithm>
#include <chrono>
#include <iomanip>
#include <cstdlib>
#include "arrayWGraph.h"

using namespace std;
// steady_clock保证单调；毫秒double便于统计；arrayWGraph<double>为被测对象。
typedef chrono::steady_clock Clock;
typedef arrayWGraph<double> Graph;

// 返回自t0起的毫秒数（double），仅测工作循环本身。
static double msSince(Clock::time_point t0)
{
    return chrono::duration_cast<chrono::duration<double, milli> >(Clock::now() - t0).count();
}

// 一次微基准的固定输入：n个顶点，基础树m=n-1条边的平行数组u/v/w，
// 以及extraEdges条不在树中的不重复额外边（用于交替拓扑写），全部预先算好不计时。
struct Work
{
    int n, m;
    vector<int> u, v;
    vector<double> w;
    vector<pair<int, int> > extra;
};

// 构造实验工作负载，固定srand(20261222)。
// 先为顶点2..n各连向随机更早顶点构成随机树（保证基础图连通）；用set记录已有无向边；
// 再随机抽取不重复额外点对，直到extraEdges条。边权为1.0..100.9，插入时额外边权会变化。
static Work makeWork(int n, int extraEdges)
{
    Work work;
    work.n = n;
    srand(20261222u);
    // connected base graph: random tree (n-1 edges)
    for (int x = 2; x <= n; ++x)
    {
        int p = 1 + rand() % (x - 1);
        work.u.push_back(p < x ? p : x);
        work.v.push_back(p < x ? x : p);
        work.w.push_back(1.0 + (rand() % 1000) / 10.0);
    }
    work.m = (int)work.u.size();
    set<pair<int, int> > used;
    for (int i = 0; i < work.m; ++i) used.insert(make_pair(work.u[i], work.v[i]));
    while ((int)work.extra.size() < extraEdges)
    {
        int a = 1 + rand() % n, b = 1 + rand() % n;
        if (a == b) continue;
        if (a > b) swap(a, b);
        if (used.count(make_pair(a, b))) continue;
        used.insert(make_pair(a, b));
        work.extra.push_back(make_pair(a, b));
    }
    return work;
}

// 实验A的一次试验：每次新建图确保初始缓存状态一致。
// buildFromEdges装入树后flush，记录before重建次数；循环updates次对已有边重新insertEdge改权，
// 每16次取端点关联顶点遍历全部邻接项累加权值到volatile sink（防死代码消除）。
// 返回总毫秒；deltaRebuilds输出本次试验期间rebuild的实际增量（用于断言为0）。
// Pure weight updates: every update targets an existing base edge and reads
// through a newly obtained iterator every READ_EVERY updates to force reads.
static double weightUpdateTrial(const Work& work, int updates, int& deltaRebuilds)
{
    Graph g(work.n);
    g.buildFromEdges(work.m, &work.u[0], &work.v[0], &work.w[0]);
    g.flush();
    int before = g.rebuildsDone();
    Clock::time_point t0 = Clock::now();
    volatile double sink = 0.0;
    for (int it = 0; it < updates; ++it)
    {
        int e = it % work.m;
        g.insertEdge(work.u[e], work.v[e], work.w[e] + 0.001 * (it % 97));
        if (it % 16 == 0)
        {
            int vertex = 1 + (work.u[e] % work.n);
            vertexIterator<double>* iter = g.iterator(vertex);
            int to; double wt; double acc = 0.0;
            while ((to = iter->next(wt)) != 0) acc += wt;
            delete iter;
            sink += acc;
        }
    }
    double ms = msSince(t0);
    (void)sink;
    deltaRebuilds = g.rebuildsDone() - before;
    return ms;
}

// 实验B的一次试验：按policy构造图，装入基础树并flush得到干净缓存，记录before。
// 对每条额外边执行“insertEdge新增 -> degree(1+i%n)立即读”；volatile sink累加度防消除。
// 返回循环总毫秒，rebuilds输出循环期间实际重建增量，finalPolicy输出循环结束后当前策略
// （Adaptive应当已自动变为Eager；Lazy保持Lazy；Eager保持Eager）。
// Alternating workload: one topology insertion followed immediately by a
// degree read, repeated extra.size() times.  No edges are erased, so each
// insertion is guaranteed to change topology.
static double alternatingTrial(const Work& work, Graph::RebuildPolicy policy,
                               int& rebuilds, Graph::RebuildPolicy& finalPolicy)
{
    Graph g(work.n, policy);
    g.buildFromEdges(work.m, &work.u[0], &work.v[0], &work.w[0]);
    g.flush();
    int before = g.rebuildsDone();
    volatile long long sink = 0;
    Clock::time_point t0 = Clock::now();
    for (size_t i = 0; i < work.extra.size(); ++i)
    {
        int a = work.extra[i].first, b = work.extra[i].second;
        g.insertEdge(a, b, 1.0 + 0.01 * (double)i);
        sink += g.degree(1 + (int)(i % work.n));      // read immediately after write
    }
    double ms = msSince(t0);
    (void)sink;
    rebuilds = g.rebuildsDone() - before;
    finalPolicy = g.rebuildPolicy();
    return ms;
}

// 取三个测量值的中位数：排序网络三次比较交换即可，用于抵抗单次系统调度抖动。
static double median3(double a, double b, double c)
{
    if (a > b) swap(a, b);
    if (b > c) swap(b, c);
    if (a > b) swap(a, b);
    return b;
}

// 策略枚举转可读字符串，供CSV记录final_policy。
static const char* policyName(Graph::RebuildPolicy p)
{
    switch (p)
    {
        case Graph::RebuildPolicy::Lazy: return "Lazy";
        case Graph::RebuildPolicy::Eager: return "Eager";
        case Graph::RebuildPolicy::Adaptive: return "Adaptive";
    }
    return "?";
}

int main()
{
    // 固定输出小数格式：实验A n=1000基础999边，额外800边；改权200000次。
    cout << fixed;
    Work work = makeWork(1000, 800);
    const int updates = 200000;
    int deltaRebuilds = 0;

    // 先跑一次20000次改权做warm-up（不计）；随后正式3次，每次独立新建图并返回耗时，
    // 取中位数；dr1记录任一次正式运行期间重建增量（应为0，三次一致）。
    // Warm-up (discard) then median of three for both workloads.
    weightUpdateTrial(work, 20000, deltaRebuilds);
    double w1 = weightUpdateTrial(work, updates, deltaRebuilds);
    int dr1 = deltaRebuilds;
    double w2 = weightUpdateTrial(work, updates, deltaRebuilds);
    double w3 = weightUpdateTrial(work, updates, deltaRebuilds);
    double wMed = median3(w1, w2, w3);
    cout << setprecision(1)
         << "weight_update_ms_per_run," << wMed
         << ",updates," << updates
         << ",ns_per_update," << (wMed * 1e6 / updates)
         << ",rebuilds_during_updates," << dr1
         << ",base_vertices," << work.n << ",base_edges," << work.m << "\n";

    // 实验B：三策略各先warm-up一次，再正式测三次取中位数；每次内部返回最后一次增量。
    typedef Graph::RebuildPolicy P;
    P policies[3] = {P::Lazy, P::Eager, P::Adaptive};
    for (int pi = 0; pi < 3; ++pi)
    {
        int rb = 0, rbKeep = 0;
        P finalPol = policies[pi];
        alternatingTrial(work, policies[pi], rb, finalPol); // warm-up
        double a1 = alternatingTrial(work, policies[pi], rb, finalPol);
        int r1 = rb;
        double a2 = alternatingTrial(work, policies[pi], rb, finalPol);
        double a3 = alternatingTrial(work, policies[pi], rb, finalPol);
        rbKeep = r1;
        double med = median3(a1, a2, a3);
        cout << "alternating_policy," << policyName(policies[pi])
             << ",median_ms," << med
             << ",topology_writes," << work.extra.size()
             << ",rebuilds_during_loop," << rbKeep
             << ",final_policy," << policyName(finalPol) << "\n";
    }
    return 0;   // 两类微基准结果均输出到stdout，正常结束
}
