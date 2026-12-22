/**
 * @file bench_compare.cpp
 * @brief 三种图表示的横向基准：arrayWGraph（自研邻接数组） vs adjacencyWGraph（矩阵） vs linkedWGraph（链表）
 *
 * ================================ 实验设计思路 ================================
 * 目的：同一张随机连通稀疏图、同一批边、同一批查询，只替换图表示，比较：
 *   - 逐条 insertEdge 建图耗时（数组懒重建、数组每次flush的即时重建、矩阵、链表）；
 *   - 随机存在性查询 existsEdge（每个规模20000次查询，重复10轮取平均）；
 *   - 对全部顶点求度（重复10轮取平均）；
 *   - 对全部顶点做带权邻接遍历（重复5轮取平均）。
 * 输入：n∈{100,200,400,800,1600}，m=2n，确保稀疏；先随机生成一棵生成树保证连通，
 *       再加随机不重复边到总数m，边权1.0..100.9。图的边与随机查询各自固定种子可复现。
 * 控制变量：
 *   - 三个图对象在开始前都构造好（只分配容量，不含计时）；runOn内部只测插入边的循环。
 *   - 所有边对象用栈上 weightedEdge，insertEdge只读取不接管所有权，无泄漏。
 *   - 数组懒重建版默认 Lazy：批量插入时只登记边，计时包括其哈希查重与扩容，不包含读取触发
 *     的整体重建；随后exists等读取时会触发重建，其摊销体现在判边/遍历耗时里。
 *   - “即时重建”gae在同一次循环每次insert后显式flush()，模拟每个拓扑写立即重建的旧策略，
 *     单独计时；这样直接对比懒/即时/矩阵/链表。
 *   - 矩阵初始化边权 noEdge=0 但仍按教材adjacencyWGraph；存在边由内部邻接矩阵标记。
 * 正确性交叉校验（stderr）：
 *   度数和应等于2m；三种表示全图遍历的权值和应一致（每条无向边两个方向各被累加一次）。
 *   由于浮点累加顺序不同，允许 eps=1e-6*(refW+1) 的误差。每规模打印 verify=OK/MISMATCH。
 * 输出：
 *   stdout为CSV，一行一个规模，18列含各项耗时与三表示理论内存(KB)；
 *   stderr为人类可读校验结果。重定向：./bench_compare.exe > out.csv 2> verify.txt。
 * 注意：单次/少量重复测量会受负载影响，只比较数量级和趋势，不作为严格实时保证；
 *       理论内存按sizeof估算，未含分配器/哈希节点开销，数组的边表已计入“数组总内存”。
 *
 * 编译：g++ -std=c++11 -O2 -Wall -Wextra -I src -I src/sahni bench/bench_compare.cpp -o build/bench_compare.exe
 */

#include <iostream>
#include <vector>
#include <set>
#include <cstdlib>
#include <iomanip>
#include <chrono>
#include "arrayWGraph.h"
#include "adjacencyWGraph.h"
#include "linkedWGraph.h"
#include "chainNode.h"
#include "graphChain.h"

using namespace std;

// 一条测试边的简单结构：u<v为端点，w为权值double，供三图共用。
struct E { int u, v; double w; };

// 生成n点m边的随机连通简单无向图。
// 思路：先用“每个顶点v连向随机更早顶点u∈[1,v-1]”生成n-1条边，恰好构成一棵树保证连通；
// 再用set<pair>去重，反复随机抽两点补到m条边，端点规范为u<v，权值均匀在1.0..100.9。
// srand(seed)保证图可复现；n最多1600,m=3200，set查重足够。
static vector<E> genGraph(int n, int m, unsigned seed)
{
    srand(seed);
    vector<E> es;
    set<pair<int, int> > used;

    // spanning tree first, so the graph is connected
    for (int v = 2; v <= n; ++v)
    {
        int u = 1 + rand() % (v - 1);
        int a = u < v ? u : v;
        int b = u < v ? v : u;
        used.insert(make_pair(a, b));
        E e; e.u = a; e.v = b; e.w = 1.0 + (rand() % 1000) / 10.0;
        es.push_back(e);
    }
    while ((int)es.size() < m)
    {
        int a = 1 + rand() % n;
        int b = 1 + rand() % n;
        if (a == b) continue;
        int u = a < b ? a : b;
        int v = a < b ? b : a;
        if (used.count(make_pair(u, v))) continue;
        used.insert(make_pair(u, v));
        E e; e.u = u; e.v = v; e.w = 1.0 + (rand() % 1000) / 10.0;
        es.push_back(e);
    }
    return es;
}

// 生成q个随机顶点对查询（可重复，可自环/越界不存在，正好测试existsEdge各种返回）。
// 每项a,b独立均匀取自1..n；固定seed保证三表示收到完全相同的查询序列。
static vector<pair<int, int> > genQueries(int n, int q, unsigned seed)
{
    srand(seed);
    vector<pair<int, int> > qs;
    for (int i = 0; i < q; ++i)
    {
        int a = 1 + rand() % n;
        int b = 1 + rand() % n;
        qs.push_back(make_pair(a, b));
    }
    return qs;
}

// 单调高精度时钟：duration<double,milli>得到毫秒浮点，只测中间工作循环。
typedef chrono::steady_clock Clock;

static double msSince(Clock::time_point t0)
{
    return chrono::duration_cast<chrono::duration<double, milli> >(Clock::now() - t0).count();
}

// 一个图表示在某规模下的测量结果汇总：
// build_ms建图总耗时；exists_ms单轮平均判边耗时；degree_ms单轮平均求度耗时；
// traverse_ms单轮平均带权遍历耗时；degSum各顶点度和；wSum遍历权值和；hit命中查询次数（校验用）。
struct Row
{
    double build_ms, exists_ms, degree_ms, traverse_ms;
    long long degSum;
    double wSum;
    long long hit;
};

// 对任意满足教材graph接口的图G做同一套测量，模板复用避免为三种表示写三遍。
// 步骤：
//  1) 逐条用栈weightedEdge插入es中所有边，计总建图时间（数组懒版不主动触发重建）；
//  2) exists：重复RE_EXISTS=10轮全部查询qs，计总时/10得到单轮平均，hit也取平均；
//     命中数只作参考，重点是三种表示的运行时间。
//  3) degree：重复10轮对每个顶点调用degree并累加，除以10取平均；
//     数组/链表O(1)返回缓存/长度，矩阵O(n)扫描，故差距明显。
//  4) traverse：重复5轮对每个顶点iterator逐邻接项next(w)累加权值，再除以5平均；
//     迭代器由调用者delete；数组按CSR连续扫描，矩阵扫描整行含无边0，链表指针跳跃。
// 返回值Row供CSV输出及正确性校验。
template <class G>
static Row runOn(G& g, const vector<E>& es, const vector<pair<int, int> >& qs)
{
    Row r;
    const int RE_EXISTS = 10;
    const int RE_DEGREE = 10;
    const int RE_TRAVERSE = 5;

    // (1) 建图：临时栈对象e每次循环自动析构；insertEdge按官方约定不保存指针、不delete。
    Clock::time_point t0 = Clock::now();
    for (size_t i = 0; i < es.size(); ++i)
    {
        weightedEdge<double> e(es[i].u, es[i].v, es[i].w);
        g.insertEdge(&e);              // stack object: no heap ownership leak
    }
    r.build_ms = msSince(t0);

    // (2) 随机存在性查询。矩阵判边O(1)，链表/数组需查找（本数组用哈希平均O(1)）。
    long long hit = 0;
    t0 = Clock::now();
    for (int rep = 0; rep < RE_EXISTS; ++rep)
        for (size_t i = 0; i < qs.size(); ++i)
            if (g.existsEdge(qs[i].first, qs[i].second)) ++hit;
    r.exists_ms = msSince(t0) / RE_EXISTS;
    r.hit = hit / RE_EXISTS;

    // (3) 全图求度。数组缓存count O(1)，链表读长度O(1)，矩阵需要扫行O(n)。
    long long ds = 0;
    t0 = Clock::now();
    for (int rep = 0; rep < RE_DEGREE; ++rep)
        for (int v = 1; v <= g.numberOfVertices(); ++v)
            ds += g.degree(v);
    r.degree_ms = msSince(t0) / RE_DEGREE;
    r.degSum = ds / RE_DEGREE;

    // (4) 全图带权遍历：每顶点取迭代器，next(w)同时返回邻点与边权；每条边被加两次。
    // 注：数组的ensureBuilt可能在第一次iterator调用时完成未计时的懒重建，这属于懒策略
    // 把写时成本推迟到读时；总工作并未减少，但批量构建时只需重建一次。
    double ws = 0.0;
    t0 = Clock::now();
    for (int rep = 0; rep < RE_TRAVERSE; ++rep)
    {
        double pass = 0.0;
        for (int v = 1; v <= g.numberOfVertices(); ++v)
        {
            vertexIterator<double>* it = g.iterator(v);
            int u;
            double w;
            while ((u = it->next(w)) != 0)
                pass += w;
            delete it;
        }
        ws += pass;
    }
    r.traverse_ms = msSince(t0) / RE_TRAVERSE;
    r.wSum = ws / RE_TRAVERSE;
    return r;
}

int main()
{
    const int Q = 20000;                       // 每规模随机查询次数
    int sizes[] = {100, 200, 400, 800, 1600};  // 五个递增规模，观察趋势

    // 输出CSV表头：n,m + 4项建图 + 3项判边 + 3项求度 + 3项遍历 + 3项内存。

    cout << "n,m,"
         << "build_array_ms,build_array_eager_ms,build_matrix_ms,build_linked_ms,"
         << "exists_array_ms,exists_matrix_ms,exists_linked_ms,"
         << "degree_array_ms,degree_matrix_ms,degree_linked_ms,"
         << "traverse_array_ms,traverse_matrix_ms,traverse_linked_ms,"
         << "mem_array_kb,mem_matrix_kb,mem_linked_kb" << endl;

    for (int si = 0; si < 5; ++si)
    {
        int n = sizes[si];
        int m = 2 * n;
        vector<E> es = genGraph(n, m, 20261221u + si);
        vector<pair<int, int> > qs = genQueries(n, Q, 777u + si);

        // 构造四个对象：ga用默认懒策略；gae也是数组但下面手动每次插入后flush，模拟即时重建；
        // gm邻接矩阵初始无边权标记0.0；gl邻接链表。n只预分配顶点表。
        arrayWGraph<double>    ga(n);
        adjacencyWGraph<double> gm(n, 0.0);
        linkedWGraph<double>    gl(n);

        // 即时重建基线gae：每次插入后显式flush()，故每次拓扑写付出重建缓存O(n+e)，
        // e次插入累计O(e(n+e))；与Lazy只在首次读重建形成对比。
        arrayWGraph<double> gae(n);
        Clock::time_point te0 = Clock::now();
        for (size_t i = 0; i < es.size(); ++i)
        {
            weightedEdge<double> e(es[i].u, es[i].v, es[i].w);
            gae.insertEdge(&e);
            gae.flush();                       // explicit rebuild after every insert (baseline)
        }
        double eagerMs = msSince(te0);

        // 三个表示分别跑完全相同的runOn测量；顺序固定。
        Row ra = runOn(ga, es, qs);
        Row rm = runOn(gm, es, qs);
        Row rl = runOn(gl, es, qs);

        // correctness cross-check:
        //   sum of degrees = 2m ; each traversal adds each edge weight twice
        bool ok = (ra.degSum == 2LL * m) && (rm.degSum == 2LL * m) && (rl.degSum == 2LL * m);
        // 以数组遍历权值和作参考refW，矩阵/链表与之相对误差需在eps内。
        double refW = ra.wSum;
        double eps = 1e-6 * (refW + 1.0);
        ok = ok && (rm.wSum - refW < eps) && (refW - rm.wSum < eps)
                && (rl.wSum - refW < eps) && (refW - rl.wSum < eps);

        // 理论内存估算（字节，输出时/1024转KB）：
        // 数组：arcs/start/count + edges；矩阵：(n+1)^2个double + (n+1)个行指针；
        // 链表：2m个有向边链节点 + (n+1)个链表头对象。均为原结构sizeof求和，不含分配器开销。
        double memArray  = arrayWGraph<double>::adjacencyMemoryBytes(n, m)
                         + arrayWGraph<double>::edgeListMemoryBytes(m);
        double memMatrix = 1.0 * (n + 1) * (n + 1) * sizeof(double)
                         + 1.0 * (n + 1) * sizeof(double*);
        double memLinked = 2.0 * m * sizeof(chainNode<wEdge<double> >)
                         + 1.0 * (n + 1) * sizeof(graphChain<wEdge<double> >);

        // 输出一行CSV：耗时保留4位小数，内存保留1位小数。
        cout << fixed << setprecision(4)
             << n << "," << m << ","
             << ra.build_ms << "," << eagerMs << "," << rm.build_ms << "," << rl.build_ms << ","
             << ra.exists_ms << "," << rm.exists_ms << "," << rl.exists_ms << ","
             << ra.degree_ms << "," << rm.degree_ms << "," << rl.degree_ms << ","
             << ra.traverse_ms << "," << rm.traverse_ms << "," << rl.traverse_ms << ","
             << setprecision(1)
             << memArray / 1024.0 << "," << memMatrix / 1024.0 << "," << memLinked / 1024.0
             << endl;
        // 校验信息走stderr，不污染CSV数据；degSum应为2m，wSum三实现一致。
        cerr << "n=" << n << " verify=" << (ok ? "OK" : "MISMATCH")
             << " degSum=" << ra.degSum << " wSum=" << ra.wSum
             << " hit=" << ra.hit << endl;
    }
    return 0;
}
