/**
 * @file logistics.h
 * @brief 建立在 arrayWGraph<double> 之上的物流配送路径优化算法库
 *
 * ================================ 建模约定 ================================
 * 顶点编号 1..n；顶点 1 固定为配送中心（depot），顶点 2..n 为客户（m=n-1 个）。
 * 平面坐标点为 Point{x,y}，两点间权值为欧氏距离 sqrt(dx^2+dy^2)，天然对称非负。
 * buildGraphFromPoints 把所有 n(n-1)/2 个点对连边，得到完全无向加权图；随后
 * weightMatrix 用图的迭代器读出 (n+1)x(n+1) 稠密矩阵，算法层统一使用 w[u][v]。
 * 所有路由求解器入口先调用 requireComplete：缺边的实例不允许进入DP/最近邻，
 * 而是抛出明确异常，避免 ∞ 进入动态规划或最近邻找不到点而返回 -1 越界。
 *
 * ================================ TSP 部分 ================================
 * 目标：从仓库出发，恰好访问每个客户一次并回到仓库，总路程最小（最小权哈密顿回路）。
 *  1) solveTSPBrute：固定起点1，枚举后 m 个客户的全排列，O(m!)，仅作小规模对拍基准。
 *  2) solveTSP：Held-Karp 状态压缩DP。m=n-1≤18，S=2^m。
 *     状态 dp[mask][j] = 从仓库出发，访问 mask 中客户且最后位于客户 j 的最小费用；
 *     转移在已有路径末尾追加一个未访问客户 k（push式），复杂度 O(m²2^m)，空间 O(m2^m)；
 *     parent 用 signed char 存前驱客户（m≤18，够用且省内存），逆推得到访问顺序。
 *  3) solveTSPNN2Opt：确定性多起点启发式。对每个候选首客户做最近邻构造，
 *     另用“离仓库最近/最远的客户”为种子做最便宜插入构造；每条候选路线交替做
 *     2-opt（反转一段，消除交叉边）和Or-opt（搬移长度1..5的连续客户链、两个方向）
 *     直到两邻域都不再改进，取最好。启发式无最优/近似比保证，仅用于大一点的n。
 *
 * ============================== CVRP 精确部分 ==============================
 * 目标：K辆同型车、每车容量Q；每客户i有需求d_i；每车从仓库出发访问一组客户回仓库，
 * 服务路线总需求≤Q；每个客户恰好由一辆车服务；最小化所有路线总路程。
 * 难点：车辆同型，把某组客户分给“第1辆车还是第2辆车”不应重复计数。
 * solveVRP（m≤16）采用两层DP：
 *  第一层：对每个客户子集 mask 做 Held-Karp，得到一辆车恰好访问该子集的最短回路
 *          routeCost[mask]；若该子集总需求>Q则直接不可作为单车路线（cost=∞）。
 *  第二层：规范化集合划分DP。令 best[k][mask] 为用恰好k条非空路线覆盖mask的最小费用。
 *          每步固定mask中最低编号客户位anchor，只枚举“包含anchor的子集sub”作为一条路线，
 *          转移 best[k][mask]=min(routeCost[sub]+best[k-1][mask\sub])。
 *          任何无序划分都有唯一一个包含anchor的组，所以每个划分只被枚举一次，消除K!重复。
 *          最终k从容量下界 ceil(totalDemand/Q) 取到 min(K,m)，最优值对应最少可空车的允许数。
 *          回溯chosen[k][mask]得到各组，再按第一层parent重建具体访问顺序；未用车辆保留空路线。
 *  复杂度：第一层 O(m²2^m)，第二层 O(K·3^m)，空间 O((K+m)2^m)。m>16直接拒绝，控制耗时内存。
 *  状态语义：VRPResult::status明确区分精确最优、证明不可行、启发式可行和启发式失败。
 *
 * ============================== CVRP 启发式 ==============================
 * 中大规模用启发式，目标不是保证全局最优，而是在很短时间给出合法且质量较好的路线。
 *  1) 构造10个确定性起点：
 *     - 7个参数化Clarke-Wright节约法：s_λ(i,j)=d(0,i)+d(0,j)-λd(i,j)，λ∈{0.4,0.6,0.8,1.0,1.2,1.5,2.0}。
 *       每个客户先单独成线；按节约值降序尝试合并不同路线的两个端点，容量允许就合并；
 *       与朴素版本不同，路线数降到K后仍继续接受正节约：用少于K辆车合法且能继续降费。
 *       λ=1即经典节约法；不同λ改变“绕远合并”的倾向，形成多样化起点。
 *     - 3个顺序最便宜插入：每开一条新路线分别选离仓库最远/最近/需求最大的未服务客户作种子，
 *       然后不断把插入增量 w[a][v]+w[v][b]-w[a][b] 最小且不超载的客户插入当前路线。
 *     某个构造若最终路线数>K只表示这个起点失败，不能证明实例无解；全部失败才是HeuristicFailed。
 *  2) 对每个可行起点运行VND（变邻域下降），直到下列邻域都没有改进：
 *     - 路线内2-opt：反转同一条路线的一段，对称节省两交叉边；
 *     - 路线内Or-opt：把连续1..5个客户链（正/反方向）搬到同一路线其他位置；
 *     - 路线间广义relocate(Or-opt)：把一条路线中连续1..5客户链移动到另一路线任意插入点；
 *     - 路线间swap：交换两车各一个客户（容量仍须合法）；
 *     - 2-opt*：在两条路线各选一个切口，交换尾部，能一次调整多个客户的分配。
 *     每次接受“首个严格改进”的移动；swap与relocate的单步成本使用对称边差O(1)计算，
 *     仅在实际接受时物化新路线。其余较复杂邻域重建候选并重算整条费用，规模小时更直观。
 *  3) 对VND得到的全局最好解做 ILS（迭代局部搜索）：
 *     固定随机种子 mt19937(20261222u)，共32轮；每轮从当前历史最好解复制，
 *     随机做2~3次容量合法swap扰动（路线内交换两客户仅改顺序；跨路线交换须两车都不超载），
 *     再跑完整VND；若新解总成本严格下降则接受为新的历史最好解，否则丢弃。
 *     这是“扰动-局部搜索-择优接受”的简单ILS，仍是启发式，没有理论最优保证。
 *  4) 目标值与质量指标：
 *     - totalCost由最终实际路线逐条tourCost重新求和，避免只维护增量累计产生误差；
 *     - lowerBound=max(度数弛豫界, MST界)：每个客户在路线并中度为2，两条最便宜关联边
 *       之和的一半是合法下界；所有路线边集的并是连通生成子图，MST费用也是下界；
 *     - gapToLB=(cost-LB)/LB只是相对这个较松下界的指标，不是相对真实最优的精确gap。
 *
 * ================================ 状态约定 ================================
 * VRPResult::hasSolution() 当且仅当 status∈{ExactOptimal, HeuristicFeasible}。
 * totalCost 只有在有解时有限；HeuristicFailed时totalCost=+∞但绝不等于数学不可行。
 * ExactOptimal只由solveVRP给出；启发式不管多好都只标HeuristicFeasible。
 * 所有函数使用 C++11，无第三方库；随机性只来自固定种子，结果可复现。
 */
#ifndef logistics_
#define logistics_

#include <vector>
#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <random>
#include "arrayWGraph.h"

using namespace std;

// 平面直角坐标点；用 double 保存输入坐标。
struct Point { double x, y; };

// 两点欧氏距离。先算差值平方再求和，避免额外中间变量；对称、非负。
// 复杂度 O(1)。（距离矩阵在后续算法中反复使用，所以构图时一次算好存边权。）
inline double pointDistance(const Point& a, const Point& b)
{
    double dx = a.x - b.x;
    double dy = a.y - b.y;
    return sqrt(dx * dx + dy * dy);
}

// 由平面坐标批量构建完全加权无向图。
// 思路：n个点共有 n(n-1)/2 个无序点对，对每对 (i,j),i<j 算一次欧氏距离，
// 得到平行数组 us/vs/ws（顶点下标用 i+1,j+1 转为1-based），再一次调用
// arrayWGraph::buildFromEdges 装入图。使用批量接口而不是循环 insertEdge，
// 可避免重复查表/失效；arrayWGraph内部按哈希平均O(cnt)去重并只做一次失效处理。
// 前置条件：g 的顶点数已经等于 pts.size()，否则抛异常（图尺寸与点数不匹配）。
// 0或1个点没有边，调用 clear() 保持合法空边集。整体时间 O(n²)，空间 O(n²) 临时边表。
inline void buildGraphFromPoints(arrayWGraph<double>& g, const vector<Point>& pts)
{
    int n = (int)pts.size();
    if (g.numberOfVertices() != n)
        throw illegalParameterValue("graph size != number of points");
    vector<int> us, vs;
    vector<double> ws;
    for (int i = 0; i < n; ++i)
        for (int j = i + 1; j < n; ++j)
        {
            us.push_back(i + 1);
            vs.push_back(j + 1);
            ws.push_back(pointDistance(pts[i], pts[j]));
        }
    if (us.empty())
        g.clear();
    else
        g.buildFromEdges((int)us.size(), &us[0], &vs[0], &ws[0]);
}

// 从图中读出稠密权值表 w，供各路由求解器统一访问。
// 思路：分配 (n+1)x(n+1) 的 vector，先全部置 +∞ 表示“无边”，对角线置0；
// 对每个顶点 v，用 arrayWGraph 的 iterator(v) 遍历所有邻接项，调用 next(wt)
// 同时拿到邻点 u 和边权 wt，写 w[v][u]=wt。因为底层是无向图，两个方向都会被写入。
// 复杂度 O(n²)（初始化矩阵）+ O(n+e)（遍历）；缺边保持∞，由 requireComplete 拦截。
// 注意迭代器由调用者 delete，这里每次取用后立即释放。
inline vector<vector<double> > weightMatrix(arrayWGraph<double>& g)
{
    int n = g.numberOfVertices();
    const double INF = numeric_limits<double>::infinity();
    vector<vector<double> > w(n + 1, vector<double>(n + 1, INF));
    for (int v = 1; v <= n; ++v)
    {
        w[v][v] = 0.0;
        vertexIterator<double>* it = g.iterator(v);
        int u;
        double wt;
        while ((u = it->next(wt)) != 0)
            w[v][u] = wt;
        delete it;
    }
    return w;
}

// 完全图前置校验。
// 本文件的路由算法都假定完全对称图（坐标构图必然满足）。若用户手工构造缺边图，
// 不该让∞进入DP（可能出现∞-∞或错误的“不可行”），也不能让最近邻在找不到邻点时
// 使用 best=-1 越界。因此只检查上三角任意一项为∞就带求解器名字抛异常。
// 时间 O(n²)，只在每次求解开始时做一次；节点数含仓库，矩阵行列0不使用。
// All routing solvers in this file are defined for complete symmetric graphs
// (the coordinate builder always produces one).  Check explicitly so an
// incomplete hand-built graph fails with a clear exception instead of letting
// +infinity enter DP arithmetic or making nearest-neighbour select vertex -1.
static inline void requireComplete(const vector<vector<double> >& w, const char* who)
{
    const double INF = numeric_limits<double>::infinity();
    int size = (int)w.size();
    for (int i = 1; i < size; ++i)
        for (int j = i + 1; j < size; ++j)
            if (w[i][j] == INF || w[j][i] == INF)
                throw illegalParameterValue(string(who) + ": graph is not complete");
}

// 前向声明：2-opt与Or-opt的具体实现放在文件后半部分（CVRP附近）。
// 因为TSP启发式solveTSPNN2Opt也要复用这两个局部改进函数，所以先声明原型。
static inline bool polishRoute2Opt(vector<int>& r, const vector<vector<double> >& w);
static inline bool improveTourOrOpt(vector<int>& tour, const vector<vector<double> >& w);

// TSP求解结果：cost为回路总费用（欧氏距离和）；tour为闭合序列 1,...,1。
// 约定：n<=1时特例处理（n=1给单点序列{n}，n=0空序列），其余正常访问每个顶点一次。
struct TSPResult
{
    double cost;
    vector<int> tour;       // 1, ..., 1
    TSPResult() : cost(0.0) {}
};

// 计算闭合/半闭合序列的路径费用：对相邻元素 tour[i]->tour[i+1] 累加 w。
// 本文件传入的路线/回路均形如 [1,...,1]，首尾仓库相同由末尾重复的1自然计入最后一段。
// 若传入空路线返回0（用于表示未使用车辆）。时间 O(|tour|)。
static inline double tourCost(const vector<int>& tour, const vector<vector<double> >& w)
{
    double c = 0.0;
    for (size_t i = 0; i + 1 < tour.size(); ++i)
        c += w[tour[i]][tour[i + 1]];
    return c;
}

// ============================ 精确TSP：暴力枚举 ============================
// 固定从仓库1出发，把所有客户2..n放入p升序，使用 next_permutation 枚举 (n-1)! 个次序，
// 对每个排列计算 1->p0->...->pk->1 的费用取最小并记录排列。
// 思路最直接、无剪枝，复杂度 O(n·(n-1)!)；只用于小规模与DP/启发式对拍，不用于大实例。
// n<=1特例：0点无回路；1点只有仓库，tour={1},cost=0。
// ---------- exact TSP: brute force (small n only, for cross-check) ----------
inline TSPResult solveTSPBrute(arrayWGraph<double>& g)
{
    int n = g.numberOfVertices();
    TSPResult res;
    if (n <= 1) { if (n == 1) res.tour.push_back(1); return res; }
    vector<vector<double> > w = weightMatrix(g);
    requireComplete(w, "solveTSPBrute");
    vector<int> p;
    for (int v = 2; v <= n; ++v) p.push_back(v);
    sort(p.begin(), p.end());
    double best = numeric_limits<double>::infinity();
    vector<int> bestP;
    do
    {
        double c = w[1][p[0]];
        for (size_t i = 0; i + 1 < p.size(); ++i)
            c += w[p[i]][p[i + 1]];
        c += w[p.back()][1];
        if (c < best)
        {
            best = c;
            bestP = p;
        }
    } while (next_permutation(p.begin(), p.end()));

    res.cost = best;
    res.tour.push_back(1);
    for (size_t i = 0; i < bestP.size(); ++i) res.tour.push_back(bestP[i]);
    res.tour.push_back(1);
    return res;
}

// ============================ 精确TSP：Held-Karp ============================
// 采用“从短集合向长集合推送”的实现。m=n-1个客户，客户 j 对应原图顶点 j+2。
// 状态数组拉平成一维：dp[(size_t)mask*m + j]。
// 初始化：只访问j自身的路径 1->(j+2) 费用 w[1][j+2]。
// 转移：当前状态(mask,j)已知，枚举未访问客户k，新状态 nm=mask|(1<<k)，
//      费用 nw=cur+w[j+2][k+2]，若更优则更新dp[nm,k]并把前驱parent[nm,k]=j。
// 最终：对全掩码full的每个终点j，加回仓库边 w[j+2][1] 取最小bestJ。
// 回溯：mask从full开始，记录curJ+2顶点，取parent，清掉curJ位，直到mask=0；反序即访问顺序。
// parent用 signed char 存储（m<=18），负值-1表示无前驱，避免int大数组。
// 时间 O(m²2^m)，空间 O(m2^m)；m>18拒绝（内存随2^m增长）。
// ---------- exact TSP: Held-Karp DP ----------
// dp[mask][j] = min cost from depot 1, visiting customers in mask (customer
// j = vertex j+2), ending at j.  O(m^2 2^m) time, O(m 2^m) space, m = n-1.
inline TSPResult solveTSP(arrayWGraph<double>& g)
{
    int n = g.numberOfVertices();
    TSPResult res;
    if (n <= 1) { if (n == 1) res.tour.push_back(1); return res; }
    int m = n - 1;
    if (m > 18)
        throw illegalParameterValue("TSP DP: number of customers must be <= 18");

    vector<vector<double> > w = weightMatrix(g);
    requireComplete(w, "solveTSP");
    const double INF = numeric_limits<double>::infinity();
    int S = 1 << m;
    vector<double> dp((size_t)S * m, INF);
    vector<signed char> parent((size_t)S * m, static_cast<signed char>(-1));

    for (int j = 0; j < m; ++j)
        dp[(size_t)(1 << j) * m + j] = w[1][j + 2];

    for (int mask = 1; mask < S; ++mask)
    {
        for (int j = 0; j < m; ++j)
        {
            if (!(mask & (1 << j))) continue;
            double cur = dp[(size_t)mask * m + j];
            if (cur == INF) continue;
            for (int k = 0; k < m; ++k)
            {
                if (mask & (1 << k)) continue;
                int nm = mask | (1 << k);
                double nw = cur + w[j + 2][k + 2];
                if (nw < dp[(size_t)nm * m + k])
                {
                    dp[(size_t)nm * m + k] = nw;
                    parent[(size_t)nm * m + k] = static_cast<signed char>(j);
                }
            }
        }
    }

    int full = S - 1;
    double best = INF;
    int bestJ = -1;
    for (int j = 0; j < m; ++j)
    {
        double tot = dp[(size_t)full * m + j] + w[j + 2][1];
        if (tot < best) { best = tot; bestJ = j; }
    }

    vector<int> order;
    int mask = full, curJ = bestJ;
    while (mask != 0)
    {
        order.push_back(curJ + 2);
        int prev = static_cast<int>(parent[(size_t)mask * m + curJ]);
        mask ^= (1 << curJ);
        curJ = prev;
    }
    reverse(order.begin(), order.end());

    res.cost = best;
    res.tour.push_back(1);
    for (size_t i = 0; i < order.size(); ++i) res.tour.push_back(order[i]);
    res.tour.push_back(1);
    return res;
}

// ======================= TSP最便宜插入构造 =======================
// 先构造两客户边的初始小环 [1, seed, 1]（仅仓库和种子客户）。
// 每一步在所有未访问客户v和当前环上每条边(a,b)中，选插入增量
//      Δ = w[a][v] + w[v][b] - w[a][b]
// 最小的位置，把v插到a与b之间。循环 n-2次即把所有客户插完。
// 思路：直接利用“绕路代价”最小的贪心，常比最近邻更稳健；复杂度 O(n³)（朴素枚举）。
// 返回闭合序列，起点仍为仓库1，结尾回到1。不保证最优，作为多起点候选之一。
static inline vector<int> cheapestInsertionTour(const vector<vector<double> >& w, int seed)
{
    int n = (int)w.size() - 1;
    const double INF = numeric_limits<double>::infinity();
    vector<char> used(n + 1, 0);
    vector<int> tour;
    tour.reserve(n + 1);
    tour.push_back(1); tour.push_back(seed); tour.push_back(1);
    used[1] = used[seed] = 1;
    for (int step = 2; step < n; ++step)
    {
        int bestV = -1, bestPos = -1;
        double bestDelta = INF;
        for (int v = 2; v <= n; ++v)
        {
            if (used[v]) continue;
            for (int pos = 1; pos < (int)tour.size(); ++pos)
            {
                int a = tour[pos - 1], b = tour[pos];
                double delta = w[a][v] + w[v][b] - w[a][b];
                if (delta < bestDelta - 1e-12)
                {
                    bestDelta = delta; bestV = v; bestPos = pos;
                }
            }
        }
        vector<int> next;
        next.reserve(tour.size() + 1);
        for (int i = 0; i < (int)tour.size(); ++i)
        {
            if (i == bestPos) next.push_back(bestV);
            next.push_back(tour[i]);
        }
        tour.swap(next);
        used[bestV] = 1;
    }
    return tour;
}

// ======================= TSP多起点混合启发式 =======================
// 候选池：
//   (1) 最近邻NN：对n<=65尝试每个客户作为离开仓库后的首个客户；n>65取前64个，
//       每个候选贪心每次走向最近的未访问客户，最后回到仓库。时间复杂度 O(s·n²)，s=起点数。
//   (2) 最便宜插入：只以“离仓库最近”和“离仓库最远”的两个客户分别作种子，生成两条额外候选。
// 对每条候选路线统一做局部改进：
//   - polishRoute2Opt：反转连续子段直到无对称改进；
//   - improveTourOrOpt：搬移连续1..5个客户到同路线其他位置（含反向）；
//   两者在 while 中交替调用，直到一次完整通过两者都无改进（局部最优）。
// 最后选路径总费用最小的候选。重复首客户候选是有意的简单实现，不影响正确性只多花少量时间。
// 仍为启发式：样例上常命中欧氏最优，但没有任何理论保证。
// ---------- heuristic: multi-start NN/cheapest-insertion + 2-opt + Or-opt ----------
// Deterministic starts: NN from every possible first customer (n<=65; first 64
// for larger n), plus cheapest insertion seeded at the nearest-to-depot and
// farthest-from-depot customers.  Each tour is polished by 2-opt and Or-opt
// (relocate chains 1..5, both orientations) until neither improves.
inline TSPResult solveTSPNN2Opt(arrayWGraph<double>& g)
{
    int n = g.numberOfVertices();
    TSPResult res;
    if (n <= 1) { if (n == 1) res.tour.push_back(1); return res; }

    vector<vector<double> > w = weightMatrix(g);
    requireComplete(w, "solveTSPNN2Opt");
    const double INF = numeric_limits<double>::infinity();
    int maxStarts = n - 1 < 64 ? n - 1 : 64;
    double bestCost = INF;
    vector<int> bestTour;

    vector<int> startFirsts;
    for (int off = 0; off < maxStarts; ++off) startFirsts.push_back(2 + off);
    // Two additional construction starts: cheapest insertion seeded nearest/farthest.
    int nearSeed = 2, farSeed = 2;
    for (int v = 3; v <= n; ++v)
    {
        if (w[1][v] < w[1][nearSeed]) nearSeed = v;
        if (w[1][v] > w[1][farSeed]) farSeed = v;
    }
    startFirsts.push_back(nearSeed);
    startFirsts.push_back(farSeed);

    for (size_t si = 0; si < startFirsts.size(); ++si)
    {
        int first = startFirsts[si];
        vector<char> used(n + 1, 0);
        vector<int> tour;
        if (si < (size_t)maxStarts)
        {
            tour.reserve(n + 1);
            used[1] = 1;
            tour.push_back(1);
            used[first] = 1;
            tour.push_back(first);
            int cur = first;
            for (int step = 2; step < n; ++step)
            {
                int best = -1;
                double bd = INF;
                for (int v = 2; v <= n; ++v)
                    if (!used[v] && w[cur][v] < bd) { bd = w[cur][v]; best = v; }
                if (best == -1)
                    throw illegalParameterValue("solveTSPNN2Opt: graph is not complete");
                used[best] = 1;
                tour.push_back(best);
                cur = best;
            }
            tour.push_back(1);
        }
        else
        {
            tour = cheapestInsertionTour(w, first);
        }

        bool improved = true;
        while (improved)
        {
            improved = false;
            if (polishRoute2Opt(tour, w)) improved = true;
            if (improveTourOrOpt(tour, w)) improved = true;
        }
        double c = tourCost(tour, w);
        if (c + 1e-12 < bestCost)
        {
            bestCost = c;
            bestTour = tour;
        }
    }
    res.tour = bestTour;
    res.cost = tourCost(bestTour, w);
    return res;
}

// ====================== CVRP结果状态与精确/启发式求解 ======================
// VRPStatus是本文件区分“数学结论”和“算法是否成功”的关键。调用者必须看status，
// 不能只看totalCost是否为∞就断言实例不可行。
// ---------- CVRP results, exact subset-partition DP and enhanced savings ----------
enum class VRPStatus
{
    ExactOptimal,       // 已证明最优：仅由solveVRP（m<=16）返回
    Infeasible,         // 已证明不可行：总需求>KQ、单车>Q，或精确DP穷尽后无可行划分
    HeuristicFeasible,  // 启发式找到合法解；不保证最优，totalCost有限
    HeuristicFailed     // 启发式所有起点都没压到K辆路线；不是不可行证明，totalCost=+∞
};

// 将状态枚举转为稳定的英文标签，便于演示输出、测试断言和报告记录。
// 注意UNKNOWN仅作switch穷尽后的防御性返回，正常枚举值都会命中。
inline const char* vrpStatusName(VRPStatus s)
{
    switch (s)
    {
        case VRPStatus::ExactOptimal: return "EXACT_OPTIMAL";
        case VRPStatus::Infeasible: return "INFEASIBLE";
        case VRPStatus::HeuristicFeasible: return "HEURISTIC_FEASIBLE";
        case VRPStatus::HeuristicFailed: return "HEURISTIC_FAILED";
    }
    return "UNKNOWN";
}

// ====================== CVRP合法下界（度数界 + MST界） ======================
// 取两个经典、易于证明且本科生可理解的松弛下界中的较大值：
//
// (1) 度数弛豫界：
//     任一CVRP可行解中，每个客户恰好被一条回路访问：有一条入边和一条出边，
//     在无向路线并中度为2（单客户回路也计两条到仓库的边）。对每个客户 i，
//     取所有可能关联边中权值最小的两条（若只有仓库一个邻点则同一条边计两次），
//     记和为 m1_i+m2_i。因为所选的任意两条实际关联边之和≥最小两条之和，
//     所有客户求和：Σ_i(m1_i+m2_i) ≤ Σ_i incidentCost_i
//     = 2*(客户-客户边权和) + (仓库-客户边权和) = 2*totalCost - depotEdgeCost ≤ 2*totalCost。
//     所以 degreeBound = 0.5*Σ_i(m1_i+m2_i) ≤ 最优总路程。时间 O(n²)。
//
// (2) 最小生成树界：
//     把所有车辆路线包含的边取并集（去掉重边），仓库能到达每个客户，因此是包含了
//     全部n个顶点的连通生成子图。其边权和≤所有路线实际行走边权和 totalCost
//     （重复走/重复边只会让路线费用更多）。而MST是连通生成子图中权值最小的，
//     所以 MST ≤ 该并集权值和 ≤ totalCost。这里用稠密Prim求MST，O(n²)。
//
// 本项目的路由图为对称欧氏完全图；Prim求MST对一般权值也可用，而度数界依赖
// 无向带权图中每个客户度数为2。最终返回max(degreeBound,mst)仍是合法下界；
// 它们通常较松，主要用于给启发式一个“距下界多远”的参考，不可当作真实最优gap。
// Valid lower bound for symmetric CVRP: every customer has degree 2 in the
// union of route cycles.  The sum of each customer's two cheapest incident
// edges cannot exceed the selected incident sum = 2*cc + depot_edges, while
// total route cost = cc + depot_edges >= half of that sum.  Useful quality
// indicator for heuristic solutions (gap_to_LB is an upper bound on the gap
// to the unknown true optimum, potentially loose).
static inline double vrpDegreeLowerBound(const vector<vector<double> >& w)
{
    const double INF = numeric_limits<double>::infinity();
    int n = (int)w.size() - 1;
    if (n <= 1) return 0.0;
    double sum = 0.0;
    for (int i = 2; i <= n; ++i)
    {
        double m1 = INF, m2 = INF;
        for (int j = 1; j <= n; ++j)
        {
            if (j == i) continue;
            double c = w[i][j];
            if (c < m1) { m2 = m1; m1 = c; }
            else if (c < m2) m2 = c;
        }
        if (m2 == INF) m2 = m1;          // only one neighbour (depot) exists
        sum += m1 + m2;
    }
    double degreeBound = 0.5 * sum;

    // Also combine with the MST bound: every CVRP solution's union of routes is
    // a connected spanning subgraph on all vertices, so MST weight <= total
    // route cost.  Prim O(n^2) on the dense weight matrix.  max(degree, MST)
    // remains a valid lower bound and is usually much tighter than either alone.
    vector<double> key(n + 1, INF);
    vector<char> used(n + 1, 0);
    key[1] = 0.0;
    double mst = 0.0;
    for (int it = 1; it <= n; ++it)
    {
        int v = -1;
        for (int i = 1; i <= n; ++i)
            if (!used[i] && (v == -1 || key[i] < key[v])) v = i;
        used[v] = 1;
        mst += key[v];
        for (int u = 1; u <= n; ++u)
            if (!used[u] && w[v][u] < key[u]) key[u] = w[v][u];
    }
    return degreeBound > mst ? degreeBound : mst;
}

// 计算启发式解相对给定下界的百分比差距：100*(cost-LB)/LB。
// 若下界非正或成本不是有限数（无解/∞），返回0避免除零/NaN传播；正常调用只对
// VRPResult::hasSolution()为真的结果调用。注意因为LB只是合法下界，该值是真实
// optimality gap的一个（可能很松的）上界；LB越紧参考价值越大。
static inline double vrpGapToLowerBoundPercent(double cost, double lowerBound)
{
    if (!(lowerBound > 0.0) || !std::isfinite(cost)) return 0.0;
    return (cost - lowerBound) / lowerBound * 100.0;
}

// VRPResult：一次CVRP求解的完整输出。
// totalCost  —— 可行时为实际路线重算的总路程；不可行/失败时为+∞。
// lowerBound —— 求解器算出的合法下界（仅对通过基本检查并读到完全图的实例填充，否则0）。
// routes     —— 大小为K的数组：每条是闭合路线[1,...,1]；空vector表示该车未使用。
// loads      —— 对应每辆车实际服务的需求总和；未使用车辆为0。
// status/note—— 精确/不可行/启发式可行/启发式失败及人类可读说明。
// startsTried/startsFeasible—— 启发式尝试构造起点总数、其中压到<=K辆的可行起点数。
// ilsRounds/ilsImprovements —— ILS扰动轮数、其中严格改善历史最好解的轮数。
// 默认构造为无解的Infeasible占位，具体求解函数返回前必须显式设置正确状态。
struct VRPResult
{
    double totalCost;                  // finite iff hasSolution(); +inf otherwise
    double lowerBound;                 // valid degree-relaxation lower bound
    vector<vector<int> > routes;       // per vehicle; empty vector = unused vehicle
    vector<double> loads;
    VRPStatus status;
    string note;                       // human-readable meaning of status / limitation
    int startsTried;                   // heuristic: number of parameterized starts attempted
    int startsFeasible;                // heuristic: starts that produced <=K routes
    int ilsRounds;                     // heuristic: ILS perturbation rounds attempted
    int ilsImprovements;               // heuristic: rounds that improved the global best
    VRPResult() : totalCost(numeric_limits<double>::infinity()), lowerBound(0.0),
                  status(VRPStatus::Infeasible), note("not solved"),
                  startsTried(0), startsFeasible(0), ilsRounds(0), ilsImprovements(0) {}
    bool hasSolution() const
    {
        return status == VRPStatus::ExactOptimal || status == VRPStatus::HeuristicFeasible;
    }
    bool isExact() const { return status == VRPStatus::ExactOptimal; }
};

// 从Held-Karp的parent表回溯某个客户子集的访问顺序，并组装成闭合路线 [1, ..., 1]。
// 参数：mask是被分配为一辆车的客户子集；endJ是该子集回路最后停的客户下标(0..m-1)；
//       parent扁平表保存前驱；m为总客户数。
// 思路：当前终点cur，把实际顶点cur+2压入order；读取parent[mask*m+cur]得到前一个终点，
//       mask去掉cur位，重复直到mask为空；order此时是逆序，reverse后依次接在仓库1后，
//       最后再补一个1形成闭合回路。单客户子集得到 [1, 客户, 1]，parent=-1但下一轮mask=0不再使用。
// 时间 O(路线客户数)。
static inline vector<int> buildRouteFromMask(int mask, int endJ,
                                             const vector<signed char>& parent, int m)
{
    vector<int> order;
    int cur = endJ;
    while (mask != 0)
    {
        order.push_back(cur + 2);
        int prev = static_cast<int>(parent[(size_t)mask * m + cur]);
        mask ^= (1 << cur);
        cur = prev;
    }
    reverse(order.begin(), order.end());
    vector<int> r;
    r.push_back(1);
    for (size_t i = 0; i < order.size(); ++i) r.push_back(order[i]);
    r.push_back(1);
    return r;
}

// ============================ 精确CVRP：集划分DP ============================
// 输入：demand是1-based数组（大小至少n+1），demand[1]仓库需求忽略，客户v需求demand[v]；
//       K辆车（K>=1）、每车容量capacity>=0；m=n-1个客户。
// 输出：VRPResult，成功时status=ExactOptimal，totalCost为数学最优值，routes长度为K
//       （允许少于K辆非空，其余为空路线），loads准确。
// 基本检查与早退：
//   - m==0：不需要服务客户，费用0、K条空路线、精确最优；
//   - 负需求非法抛异常；单车需求>Q或总需求>KQ：这是必要条件被违反，可证明不可行，
//     返回status=Infeasible、totalCost=∞；
//   - m>16：精确DP内存/时间过大，抛异常拒绝。
// 阶段1（子集路径费用）：
//   对每个mask用Held-Karp求一辆车从仓库出发遍历mask所有客户再回仓库的最短费用。
//   先按已给的状态推送转移得到dp[mask][j]；计算routeCost[mask]=min_j(dp+返程边)。
//   容量过滤：maskLoad=Σdem[j]>capacity+eps 的子集不可作为单车路线，routeCost保持∞。
// 阶段2（集合划分）：
//   kmax=min(K,m)（超过客户数的车必为空，不需作为非空分组）。
//   best[k][mask]：用恰好k条非空路线覆盖mask的最小总费用；chosen记录该状态选中的一组。
//   边界best[0][0]=0，其他∞。对k=1..kmax、mask=1..S-1且popcount(mask)>=k：
//      anchor=mask&-mask 取mask中最低位客户；restBits=mask^anchor。
//      枚举restBits的全部子集t（经典 (t-1)&restBits 子集枚举），sub=t|anchor。
//      即只考虑包含anchor的组：若最多有K辆车，一个无序划分中恰好有一个组含anchor，
//      把它单独枚举为sub后剩下部分递归由k-1组覆盖，因此每个无序划分只计一次，无K!重复。
//      若routeCost[sub]与best[k-1][mask^sub]都有限，则cand=两者之和，更新最小。
// 选最优：最终客户全集full=S-1，k的范围从容量下界kmin=ceil((totalDemand-eps)/Q)到kmax。
//   若totalDemand极小/为0，kmin至少1，避免 (0-eps)/极小容量 产生巨大负数转换溢出。
//   取best[k][full]最小者bestK；若不存在可行划分返回Infeasible（精确搜索已穷尽，是证明）。
// 重构：从full、k=bestK开始，取sub=chosen[k][mask]，用routeCost阶段记录的routeEnd[sub]
//   调用buildRouteFromMask得到路线及顺序；遍历sub各位累加dem得到loads；mask^=sub,k--。
//   依次填入前bestK个槽，其余K-bestK槽保持空路线，status=ExactOptimal。
// 复杂度：时间 O(m²2^m + K·3^m)（内层枚举所有含锚点的子集总计约3^m量级），
//         空间 O((K+m)2^m)。m<=16实测可控（K4约百毫秒级）。
// demand is 1-based (size n+1); demand[1] (depot) is ignored.
// K identical vehicles of capacity Q; exact for small m <= 16 customers.
//
// Improvement over labeled assignment enumeration (O(K^m)):
//   Stage 1: Held-Karp DP once -> routeCost[S] for every customer subset S.
//   Stage 2: exact set-partition DP:
//            best[k][mask] = min cost to partition mask into exactly k nonempty routes.
//            The route containing the least-numbered customer of mask is chosen as
//            the distinguished subset sub, so every unordered partition is visited
//            once (no K! labeling duplicates).
//            best[k][mask] = min_{sub subset mask, anchor in sub} routeCost[sub]
//                            + best[k-1][mask \ sub].
//   Time  O(m^2 2^m + K 3^m), space O(K 2^m + m 2^m).  Much more predictable than K^m.
inline VRPResult solveVRP(arrayWGraph<double>& g, const vector<double>& demand,
                          int K, double capacity)
{
    int n = g.numberOfVertices();
    int m = n - 1;
    VRPResult res;
    res.totalCost = numeric_limits<double>::infinity();
    res.status = VRPStatus::Infeasible;
    if (K < 1) throw illegalParameterValue("VRP: K must be >= 1");
    if (m < 0) throw illegalParameterValue("VRP: invalid number of vertices");
    if (m > 16)
        throw illegalParameterValue("VRP: number of customers must be <= 16");
    if ((int)demand.size() < n + 1)
        throw illegalParameterValue("VRP: demand array is too short");
    if (m == 0)
    {
        res.totalCost = 0.0;
        res.routes.resize(K);
        res.loads.assign(K, 0.0);
        res.status = VRPStatus::ExactOptimal;
        res.note = "exact optimum: no customers to serve";
        return res;
    }

    vector<vector<double> > w = weightMatrix(g);
    requireComplete(w, "solveVRP");
    res.lowerBound = vrpDegreeLowerBound(w);
    const double INF = numeric_limits<double>::infinity();
    int S = 1 << m;

    vector<double> dem(m);
    double totalDemand = 0.0;
    for (int i = 0; i < m; ++i)
    {
        dem[i] = demand[i + 2];
        if (dem[i] < 0.0) throw illegalParameterValue("VRP: negative demand");
        totalDemand += dem[i];
    }
    if (capacity < 0.0 || totalDemand > K * capacity + 1e-9)
    {
        res.note = "INFEASIBLE: total demand exceeds K*capacity (or negative capacity)";
        return res;
    }
    for (int i = 0; i < m; ++i)
        if (dem[i] > capacity + 1e-9)
        {
            res.note = "INFEASIBLE: a single customer exceeds vehicle capacity";
            return res;
        }

    // ----- Stage 1: optimal single-vehicle tour cost for every nonempty subset -----
    vector<double> dp((size_t)S * m, INF);
    vector<signed char> parent((size_t)S * m, static_cast<signed char>(-1));
    for (int j = 0; j < m; ++j)
        dp[(size_t)(1 << j) * m + j] = w[1][j + 2];
    for (int mask = 1; mask < S; ++mask)
    {
        for (int j = 0; j < m; ++j)
        {
            if (!(mask & (1 << j))) continue;
            double cur = dp[(size_t)mask * m + j];
            if (cur == INF) continue;
            for (int k = 0; k < m; ++k)
            {
                if (mask & (1 << k)) continue;
                int nm = mask | (1 << k);
                double nw = cur + w[j + 2][k + 2];
                if (nw < dp[(size_t)nm * m + k])
                {
                    dp[(size_t)nm * m + k] = nw;
                    parent[(size_t)nm * m + k] = static_cast<signed char>(j);
                }
            }
        }
    }
    vector<double> routeCost(S, INF);
    vector<int> routeEnd(S, -1);
    routeCost[0] = 0.0;
    for (int mask = 1; mask < S; ++mask)
    {
        double maskLoad = 0.0;
        for (int j = 0; j < m; ++j)
            if (mask & (1 << j)) maskLoad += dem[j];
        if (maskLoad > capacity + 1e-9)
            continue;                       // this customer subset cannot be one vehicle's route
        for (int j = 0; j < m; ++j)
        {
            if (!(mask & (1 << j))) continue;
            double tot = dp[(size_t)mask * m + j] + w[j + 2][1];
            if (tot < routeCost[mask]) { routeCost[mask] = tot; routeEnd[mask] = j; }
        }
    }

    // ----- Stage 2: exact unlabeled set-partition DP -----
    int kmax = K < m ? K : m;              // more than m nonempty vehicles is unnecessary
    vector<vector<double> > best(kmax + 1, vector<double>(S, INF));
    vector<vector<int> > chosen(kmax + 1, vector<int>(S, 0));
    vector<int> bits(S, 0);
    for (int mask = 1; mask < S; ++mask) bits[mask] = bits[mask >> 1] + (mask & 1);
    best[0][0] = 0.0;
    for (int k = 1; k <= kmax; ++k)
    {
        for (int mask = 1; mask < S; ++mask)
        {
            if (bits[mask] < k) continue;
            int anchor = mask & -mask;      // lowest set bit: canonical group representative
            int restBits = mask ^ anchor;
            // enumerate every subset sub of mask that contains anchor
            for (int t = restBits; ; t = (t - 1) & restBits)
            {
                int sub = t | anchor;
                double rc = routeCost[sub];
                if (rc != INF)
                {
                    int rest = mask ^ sub;
                    double prev = best[k - 1][rest];
                    if (prev != INF)
                    {
                        double cand = prev + rc;
                        if (cand < best[k][mask])
                        {
                            best[k][mask] = cand;
                            chosen[k][mask] = sub;
                        }
                    }
                }
                if (t == 0) break;
            }
        }
    }
    double bestCost = INF;
    int bestK = -1;
    // Guard the floating-point ceiling before converting to int.  In particular
    // totalDemand==0 with a tiny positive capacity would otherwise compute a
    // huge negative value and make the double-to-int conversion undefined.
    int kmin = 1;
    if (capacity > 0.0 && totalDemand > 1e-9)
    {
        double requiredRoutes = ceil((totalDemand - 1e-9) / capacity);
        if (requiredRoutes > (double)kmax) kmin = kmax;
        else if (requiredRoutes > 1.0) kmin = (int)requiredRoutes;
    }
    for (int k = kmin; k <= kmax; ++k)     // volume lower bound prunes final candidates
        if (best[k][S - 1] < bestCost) { bestCost = best[k][S - 1]; bestK = k; }
    if (bestK < 0 || bestCost == INF)
    {
        res.note = "INFEASIBLE: no capacity-feasible assignment exists (exact search)";
        return res;
    }

    res.totalCost = bestCost;
    res.routes.resize(K);
    res.loads.assign(K, 0.0);
    int mask = S - 1;
    int k = bestK;
    int slot = 0;
    while (k > 0)
    {
        int sub = chosen[k][mask];
        res.routes[slot] = buildRouteFromMask(sub, routeEnd[sub], parent, m);
        double ld = 0.0;
        for (int i = 0; i < m; ++i)
            if (sub & (1 << i)) ld += dem[i];
        res.loads[slot] = ld;
        mask ^= sub;
        --k;
        ++slot;
    }
    res.status = VRPStatus::ExactOptimal;
    res.note = "EXACT_OPTIMAL: Held-Karp route costs + canonical subset-partition DP";
    return res;
}

// ======================= CVRP启发式：多起点构造 + VND + ILS =======================
// 该区域所有函数协同完成solveVRPSavings。路线统一表示：非空路线是闭合[1,...,1]，
// 未使用车辆为空vector；loads[k]记录该车需求之和。所有移动必须保持：
//   (a)每个客户恰好出现在一条路线；(b)每车需求<=capacity；(c)首尾都是仓库1。
// 大致执行链：
//   构造10个起点（7个λ节约法 + 3个最便宜插入） -> 每个可行起点polishVRPSolution做VND
//   -> 选当前最好 -> 固定种子ILS做32轮扰动/再VND/仅严格改进接受 -> 汇总为VRPResult。
// ---------- heuristic CVRP: enhanced parallel Clarke-Wright savings ----------
// 1) Start with one route per customer; merge in decreasing positive saving
//    s(i,j)=d(1,i)+d(1,j)-d(i,j) while endpoints/capacity allow.  Merging is
//    continued even after routeCount <= K: using fewer than K vehicles is legal
//    and every accepted positive saving lowers total distance.
// 2) Polish each route with 2-opt.
// 3) Repeatedly apply first-improving inter-route relocate and swap moves,
//    each guarded by the capacity limit, until no improving move remains.
// The result is a feasible local-search heuristic, never a proof of optimality.
// Failure to reach <= K routes is reported as HEURISTIC_FAILED (not INFEASIBLE).
// 辅助：计算一条路线的费用，空vector（未使用车辆）费用定义为0。
// 非空路线按tourCost求和；避免对空路线调用时下标/访问逻辑出错，也用于邻域比较。
static inline double routeOrZeroCost(const vector<int>& r, const vector<vector<double> >& w)
{
    return r.empty() ? 0.0 : tourCost(r, w);
}

// ============================ 邻域1：路线内2-opt ============================
// 针对一条闭合路线 r=[1,c1,...,ct,1]。若路线客户数<2（size<4）反转无意义，直接false。
// 对每个 i<=j 的内部子段 [i..j]（1<=i<j<=size-2），原边为 (a,b)=(r[i-1],r[i]) 与
// (c,d)=(r[j],r[j+1])；反转该段后内部边顺序反向但欧氏对称费用和不变，只有两条切口边
// 变为 (a,c)与(b,d)。若 w[a][c]+w[b][d]+1e-12 < w[a][b]+w[c][d]，则反转一段严格降费。
// 采用反复扫描的first-improvement，每次接受后继续扫描，直到一整轮无改进。终止性由
// 总费用严格下降且排列有限保证。返回是否至少接受过一次改进。
// 时间最坏 O(n³)（每轮扫描O(n²)，严格降费且排列有限保证终止），n<=几十时很快。
// 反复执行到无改进后，该路线在当前2-opt邻域内已是局部最优（没有单段反转可降费），
// 但这只是局部最优，不保证全局最优。
static inline bool polishRoute2Opt(vector<int>& r, const vector<vector<double> >& w)
{
    if (r.size() < 4) return false;          // fewer than two customers
    bool any = false;
    bool improved = true;
    while (improved)
    {
        improved = false;
        for (int i = 1; i <= (int)r.size() - 3; ++i)
        {
            for (int j = i + 1; j <= (int)r.size() - 2; ++j)
            {
                int a = r[i - 1], b = r[i], c = r[j], d = r[j + 1];
                if (w[a][c] + w[b][d] + 1e-12 < w[a][b] + w[c][d])
                {
                    reverse(r.begin() + i, r.begin() + j + 1);
                    improved = true;
                    any = true;
                }
            }
        }
    }
    return any;
}

// ============================ 邻域2：路线内/单回路Or-opt ============================
// Or-opt是2-opt的补充：搬移一段连续1..5个客户链（不要求反转整条路线）到同一条
// 闭合回路中的另一个位置；链可保持原顺序或反向（对称权下反向内部费用不变，但插入
// 两端的连接边不同，故两种方向都要试）。TSP和CVRP的每条路线都复用此函数。
// 实现步骤：当前环tour=[1,客户...,1]，customers=size-2。
//   固定链长len∈[1,min(5,customers-1)]，链起点i∈[1,customers-len+1]；
//   构造rem=删掉tour[i..i+len-1]后的剩余闭合序列；
//   对rev∈{0,1}生成正向/反向链，对每个插入位置p∈[1,rem.size()-1]（可插在最后一个仓库前）
//   构造cand并完整tourCost比较；首次发现严格更优就接受并重新开始整轮扫描。
// 限制len<=customers-1避免搬整条环只产生等价旋转；允许链跨原位置前后移动。
// 返回是否接受过改进。它只改客户顺序不改需求/分配，所以VRP中调用后无需改loads。
// 复杂度较高（枚举长链和位置需复制O(n)并算费用O(n)），但在n<=31的VRP里开销很小；
// 若规模扩大到数百，应改为增量边差/候选表加速。
// Or-opt: relocate a consecutive chain of 1..5 customers (either orientation)
// to another position of the same closed tour.  First-improvement descent.
static inline bool improveTourOrOpt(vector<int>& tour, const vector<vector<double> >& w)
{
    int customers = (int)tour.size() - 2;    // tour = [1, customers..., 1]
    if (customers < 2) return false;
    bool any = false;
    double bestCost = tourCost(tour, w);
    bool restart = true;
    while (restart)
    {
        restart = false;
        int maxLen = customers - 1 < 5 ? customers - 1 : 5;
        for (int len = 1; len <= maxLen && !restart; ++len)
        {
            for (int i = 1; i + len - 1 <= customers && !restart; ++i)
            {
                vector<int> rem;
                rem.reserve(tour.size() - len);
                for (int k = 0; k < (int)tour.size(); ++k)
                    if (k < i || k >= i + len) rem.push_back(tour[k]);
                for (int rev = 0; rev < (len > 1 ? 2 : 1) && !restart; ++rev)
                {
                    vector<int> chain;
                    for (int t = 0; t < len; ++t) chain.push_back(tour[i + t]);
                    if (rev) reverse(chain.begin(), chain.end());
                    for (int p = 1; p < (int)rem.size() && !restart; ++p)
                    {
                        vector<int> cand;
                        cand.reserve(rem.size() + chain.size());
                        for (int k = 0; k < (int)rem.size(); ++k)
                        {
                            if (k == p)
                                for (int t = 0; t < (int)chain.size(); ++t) cand.push_back(chain[t]);
                            cand.push_back(rem[k]);
                        }
                        double c = tourCost(cand, w);
                        if (c + 1e-12 < bestCost)
                        {
                            tour.swap(cand);
                            bestCost = c;
                            any = true;
                            restart = true;
                        }
                    }
                }
            }
        }
    }
    return any;
}

// ==================== 邻域3：跨路线广义relocate（链Or-opt） ====================
// 从路线a中取连续len个客户链（len=1..5，len不能超过a的客户数），移动到另一条
// 路线b的任意插入位置；链可保持方向或反转。b可以为空车（空路线按[1,1]基础插入）。
// 容量：need=链上demand之和，只有loads[b]+need<=capacity才允许；a卸下need，b增加need。
// 若a被搬空则规范化为空vector，loads[a]清零（未使用车辆）。
// 关键优化——O(1)对称边差delta：
//   a中链的前驱prevA、后继nextA；链首first、链尾last。删链时只失去边界边
//   (prevA,first),(last,nextA)并新增(prevA,nextA)；链内部边暂不计入removeDelta。
//   b中待插入边的两端prevB,nextB，插入方向首insFirst尾insLast，新增连接边
//   (prevB,insFirst),(insLast,nextB)并移除旧边(prevB,nextB)；链内部边不计入insertDelta。
//   两条内部边在“从a删除”和“插入b”中相互抵消（反向在对称欧氏权下内部边权和不变），
//   故总费用变化 = removeDelta + insertDelta：
//     removeDelta = w[prevA][nextA] - w[prevA][first] - w[last][nextA]
//     insertDelta = w[prevB][insFirst] + w[insLast][nextB] - w[prevB][nextB]
//   delta < -1e-12 即严格改进。只有接受时才真正构造na/cand两个vector并更新路线/装载。
// 枚举顺序：len升序 -> 源路线a -> 起点pa -> 目标路线b -> 是否反向 -> 插入位置pb，
// 返回首个接受的改进（first-improvement），调用方重新扫描直到无改进。
// 对VRP中n31，O(K² n²)级别很小；避免此前每个候选复制两条路线并整条重算的开销。
// 说明：该函数只考虑a!=b的跨路线搬移；同路线内的链搬移由improveTourOrOpt负责。
// Generalized inter-route Or-opt relocate: move a chain of 1..5 consecutive
// customers (either orientation) from route a to any insertion position of
// route b, respecting capacity.  First-improvement; returns true after one move.
// Candidate evaluation uses O(1) symmetric edge deltas instead of copying both
// routes and recomputing their full costs; routes are materialized only on accept.
static inline bool relocateOnce(vector<vector<int> >& routes, vector<double>& loads,
                                const vector<double>& dem, double capacity,
                                const vector<vector<double> >& w)
{
    int K = (int)routes.size();
    const vector<int> emptyRoute(2, 1);       // depot -> depot for an unused vehicle
    for (int len = 1; len <= 5; ++len)
    {
        for (int a = 0; a < K; ++a)
        {
            if (routes[a].empty()) continue;
            int customers = (int)routes[a].size() - 2;
            if (len > customers) continue;
            for (int pa = 1; pa + len - 1 <= customers; ++pa)
            {
                int prevA = routes[a][pa - 1];
                int first = routes[a][pa];
                int last = routes[a][pa + len - 1];
                int nextA = routes[a][pa + len];
                // removing internal chain edges cancels with re-inserting the
                // same undirected chain (order reversed still has equal weight)
                double removeDelta = w[prevA][nextA] - w[prevA][first] - w[last][nextA];
                double need = 0.0;
                for (int t = 0; t < len; ++t) need += dem[routes[a][pa + t] - 2];
                for (int b = 0; b < K; ++b)
                {
                    if (b == a) continue;
                    if (loads[b] + need > capacity + 1e-9) continue;
                    const vector<int>& nb = routes[b].empty() ? emptyRoute : routes[b];
                    for (int rev = 0; rev < (len > 1 ? 2 : 1); ++rev)
                    {
                        int insFirst = rev ? last : first;
                        int insLast = rev ? first : last;
                        for (int pb = 1; pb < (int)nb.size(); ++pb)
                        {
                            int prevB = nb[pb - 1], nextB = nb[pb];
                            double delta = removeDelta
                                         + w[prevB][insFirst] + w[insLast][nextB] - w[prevB][nextB];
                            if (delta < -1e-12)
                            {
                                vector<int> na;
                                na.reserve(routes[a].size() - len);
                                for (int k = 0; k < (int)routes[a].size(); ++k)
                                    if (k < pa || k >= pa + len) na.push_back(routes[a][k]);
                                if (na.size() == 2) na.clear();
                                vector<int> cand;
                                cand.reserve(nb.size() + len);
                                for (int i = 0; i < (int)nb.size(); ++i)
                                {
                                    if (i == pb)
                                    {
                                        if (!rev)
                                            for (int t = 0; t < len; ++t) cand.push_back(routes[a][pa + t]);
                                        else
                                            for (int t = len - 1; t >= 0; --t) cand.push_back(routes[a][pa + t]);
                                    }
                                    cand.push_back(nb[i]);
                                }
                                routes[a] = na;
                                routes[b] = cand;
                                loads[a] -= need;
                                loads[b] += need;
                                if (routes[a].empty()) loads[a] = 0.0;
                                return true;
                            }
                        }
                    }
                }
            }
        }
    }
    return false;
}

// ==================== 邻域4：跨路线单客户swap ====================
// 从两条不同非空路线a,b各选一个客户ca,cb交换位置（pa,pb为各自内部下标）。
// 容量：换入cb后a车新载重 la=loads[a]-dem[ca]+dem[cb]；b车 lb=loads[b]-dem[cb]+dem[ca]，
//       两者均不得超过capacity+eps才允许；接受后loads同步更新。
// O(1)增量成本：交换只影响两个位置相邻的四条边：
//   a中原局部 prevA-ca-nextA 变为 prevA-cb-nextA；
//   b中原局部 prevB-cb-nextB 变为 prevB-ca-nextB。
//   delta=(w[prevA][cb]+w[cb][nextA]-w[prevA][ca]-w[ca][nextA])
//        +(w[prevB][ca]+w[ca][nextB]-w[prevB][cb]-w[cb][nextB])
// 若路线只有一个客户，则prev=next=1，公式恰好把两条仓库往返边都计入，仍正确。
// delta<-1e-12严格改进才原地交换两客户并更新loads，返回true；调用方重新VND。
// 时间每候选O(1)，总枚举O(K²·n²)；无路线复制，规模适应性比完整重算好。
// Swap one customer between two routes.  Cost change touches only the four
// edges adjacent to the two swapped positions, evaluated in O(1) without copies.
static inline bool swapOnce(vector<vector<int> >& routes, vector<double>& loads,
                            const vector<double>& dem, double capacity,
                            const vector<vector<double> >& w)
{
    int K = (int)routes.size();
    for (int a = 0; a < K; ++a)
    {
        if (routes[a].empty()) continue;
        for (int b = a + 1; b < K; ++b)
        {
            if (routes[b].empty()) continue;
            for (int pa = 1; pa + 1 < (int)routes[a].size(); ++pa)
                for (int pb = 1; pb + 1 < (int)routes[b].size(); ++pb)
                {
                    int ca = routes[a][pa], cb = routes[b][pb];
                    double da = dem[ca - 2], db = dem[cb - 2];
                    double la = loads[a] - da + db;
                    double lb = loads[b] - db + da;
                    if (la > capacity + 1e-9 || lb > capacity + 1e-9) continue;
                    int prevA = routes[a][pa - 1], nextA = routes[a][pa + 1];
                    int prevB = routes[b][pb - 1], nextB = routes[b][pb + 1];
                    double delta = (w[prevA][cb] + w[cb][nextA] - w[prevA][ca] - w[ca][nextA])
                                 + (w[prevB][ca] + w[ca][nextB] - w[prevB][cb] - w[cb][nextB]);
                    if (delta < -1e-12)
                    {
                        routes[a][pa] = cb;
                        routes[b][pb] = ca;
                        loads[a] = la;
                        loads[b] = lb;
                        return true;
                    }
                }
        }
    }
    return false;
}

// ==================== 邻域5：2-opt* 尾部交换 ====================
// 传统2-opt*用于多路线CVRP：在路线A切在位置i后、B切在位置j后，交换两条尾巴：
//   A=[1,...,A_i | A_{i+1},...,1], B=[1,...,B_j | B_{j+1},...,1]
//   新A = A[0..i] + B[j+1..end]；新B = B[0..j] + A[i+1..end]。
// 几何直觉：两条原本分别回仓库的线在中间“交叉”，交换尾部可同时改变多个客户的
// 车辆归属，并可能省掉各自回仓库再出发的绕路；它能跨越单客户relocate/swap到不了的区域。
// 实现：对每对非空路线a<b，枚举内部切点i∈[1,A.size-2]、j∈[1,B.size-2]；
//   按上式构造候选na,nb（各自仍以仓库1开头结尾，且至少含一个客户保证size>=3）；
//   重新遍历两条新路线的客户累加实际需求la,lb，任一>Q+eps则不可行跳过；
//   计算newCost=tourCost(na)+tourCost(nb)与oldCost比较，new+eps<old才接受并更新
//   routes/loads并返回true。这里保持整数/近零容差，容量与成本都独立重算，避免增量误差。
// 候选仍是完整构造+重算，较朴素但正确直观；两路线均非空，不新增车辆。
// 2-opt*: exchange the tails of two routes after cut positions i and j.
// NewA = A[0..i] + B[j+1..end], NewB = B[0..j] + A[i+1..end].
// This can relocate several customers between vehicles in one move and is
// particularly useful for CVRP; capacity is recomputed before accepting.
static inline bool twoOptStarOnce(vector<vector<int> >& routes, vector<double>& loads,
                                  const vector<double>& dem, double capacity,
                                  const vector<vector<double> >& w)
{
    int K = (int)routes.size();
    for (int a = 0; a < K; ++a)
    {
        if (routes[a].empty()) continue;
        for (int b = a + 1; b < K; ++b)
        {
            if (routes[b].empty()) continue;
            const vector<int>& A = routes[a];
            const vector<int>& B = routes[b];
            double oldCost = tourCost(A, w) + tourCost(B, w);
            for (int i = 1; i + 1 < (int)A.size(); ++i)
                for (int j = 1; j + 1 < (int)B.size(); ++j)
                {
                    vector<int> na, nb;
                    na.reserve(A.size() + B.size());
                    nb.reserve(A.size() + B.size());
                    for (int t = 0; t <= i; ++t) na.push_back(A[t]);
                    for (int t = j + 1; t < (int)B.size(); ++t) na.push_back(B[t]);
                    for (int t = 0; t <= j; ++t) nb.push_back(B[t]);
                    for (int t = i + 1; t < (int)A.size(); ++t) nb.push_back(A[t]);
                    if (na.size() < 3 || nb.size() < 3) continue; // each keeps >=1 customer? optional; allow empty route? skip empty to avoid no-customer route
                    double la = 0.0, lb = 0.0;
                    for (int t = 1; t + 1 < (int)na.size(); ++t) la += dem[na[t] - 2];
                    for (int t = 1; t + 1 < (int)nb.size(); ++t) lb += dem[nb[t] - 2];
                    if (la > capacity + 1e-9 || lb > capacity + 1e-9) continue;
                    double newCost = tourCost(na, w) + tourCost(nb, w);
                    if (newCost + 1e-12 < oldCost)
                    {
                        routes[a] = na;
                        routes[b] = nb;
                        loads[a] = la;
                        loads[b] = lb;
                        return true;
                    }
                }
        }
    }
    return false;
}

// ---------------------------------------------------------------------------
// 共享的变邻域下降VND + 确定性构造起点 + ILS扰动辅助。
// ---------------------------------------------------------------------------
// 设计意图：把“给定一个初始可行解，反复用邻域改进到局部最优”的逻辑抽出为
// polishVRPSolution，让7个节约法起点、3个最便宜插入起点和ILS的每一轮都使用
// 同一套下降引擎，保证比较公平、行为一致、便于测试局部最优性。
// ---------------------------------------------------------------------------
// 变邻域下降VND：把给定可行解打磨到内置邻域集合下的局部最优。
// 外层while(changed)：
//   1) 对每条非空路线，反复交替执行2-opt与Or-opt直到该路线内部无改进；
//      任一成功都置changed=true。这两者只改顺序不改客户分配，所以loads不变。
//   2) 依次尝试 relocateOnce -> swapOnce -> twoOptStarOnce；
//      一旦某个返回true（已执行一次改进），continue回到外层顶部重新做路线内精修。
//   3) 如果一整轮内所有路线内、所有路线间邻域都无改进，changed保持false退出。
// 采用“首个接受”的首次改进策略，每个return true都是严格降费，有限排列下保证终止。
// 注意：最终解在当前内置邻域（2-opt、Or-opt1..5、relocate1..5、swap、2-opt*）下
// 是局部最优，但邻域仍有限且不保证全局最优。每次接受后重新完整扫描较耗时，n31仍很小。
static inline void polishVRPSolution(vector<vector<int> >& routes, vector<double>& loads,
                                     const vector<double>& dem, double capacity,
                                     const vector<vector<double> >& w)
{
    int K = (int)routes.size();
    bool changed = true;
    while (changed)
    {
        changed = false;
        for (int k = 0; k < K; ++k)
        {
            if (routes[k].empty()) continue;
            bool intra = true;
            while (intra)
            {
                intra = false;
                if (polishRoute2Opt(routes[k], w)) { intra = true; changed = true; }
                if (improveTourOrOpt(routes[k], w)) { intra = true; changed = true; }
            }
        }
        if (relocateOnce(routes, loads, dem, capacity, w)) { changed = true; continue; }
        if (swapOnce(routes, loads, dem, capacity, w)) { changed = true; continue; }
        if (twoOptStarOnce(routes, loads, dem, capacity, w)) { changed = true; continue; }
    }
}

// ==================== 确定性构造起点：顺序最便宜插入CVRP ====================
// 思路：依次用车，每次尽可能把当前路线填满再开下一辆，而不是同时长K条线。
// mode决定每条新路线第一个种子客户（在所有未服务客户中选）：
//   mode=0：离仓库最远者（距离w[1][i+2]最大）——优先照顾远端客户；
//   mode=1：离仓库最近者（距离最小）——优先从近处成团；
//   mode=2：需求最大者（score=demand*100000+距离，需求同则更远者优先）——先安置大客户。
// 确定一条种子后先建[1,seed,1]，然后反复：
//   对每个未服务客户v（若load+dem[v]<=Q）和当前路线每条边(a,b)，计算插入增量
//   Δ=w[a][v]+w[v][b]-w[a][b]；在全部(v,边)中选Δ最小且合法者，插入a与b之间；
//   若无客户能再装入则结束这条路线；剩余需求继续下一辆车。
// 若K辆车用尽仍有客户未服务，返回false表示“此贪心构造未成功”，不是实例不可行。
// 输出outRoutes长K（前部分非空闭合路线，剩余空）、outLoads对应需求总和。
// 复杂度：最多m次插入，每次枚举O(m·n)候选，总O(m²n²)量级；n<=几十时快且确定。
// mode0/1/2分别调用一次作为多起点中3个不同于节约法的初始解。
// Deterministic sequential cheapest-insertion construction.
// mode 0: new route seeded by farthest customer from depot
// mode 1: new route seeded by nearest customer to depot
// mode 2: new route seeded by largest demand (ties: farthest)
// Each route is filled by repeatedly inserting the unrouted customer with the
// smallest insertion delta that still fits.  Returns false if this greedy
// construction cannot serve all customers within K vehicles (not infeasibility).
static inline bool buildCheapestInsertion(const vector<vector<double> >& w,
                                          const vector<double>& dem, int K,
                                          double capacity, int mode,
                                          vector<vector<int> >& outRoutes,
                                          vector<double>& outLoads)
{
    int m = (int)dem.size();
    const double INF = numeric_limits<double>::infinity();
    outRoutes.assign(K, vector<int>());
    outLoads.assign(K, 0.0);
    if (m == 0) return true;
    vector<char> used(m, 0);
    int remaining = m;
    for (int r = 0; r < K && remaining > 0; ++r)
    {
        int seed = -1;
        double bestScore = -INF;
        for (int i = 0; i < m; ++i)
        {
            if (used[i]) continue;
            double score;
            if (mode == 0) score = w[1][i + 2];
            else if (mode == 1) score = -w[1][i + 2];
            else score = dem[i] * 100000.0 + w[1][i + 2];
            if (seed == -1 || score > bestScore)
            {
                seed = i;
                bestScore = score;
            }
        }
        vector<int> route;
        route.reserve(m + 2);
        route.push_back(1);
        route.push_back(seed + 2);
        route.push_back(1);
        used[seed] = 1;
        --remaining;
        double load = dem[seed];
        while (true)
        {
            int bestV = -1, bestPos = -1;
            double bestDelta = INF;
            for (int v = 0; v < m; ++v)
            {
                if (used[v]) continue;
                if (load + dem[v] > capacity + 1e-9) continue;
                for (int pos = 1; pos < (int)route.size(); ++pos)
                {
                    int a = route[pos - 1], b = route[pos];
                    double delta = w[a][v + 2] + w[v + 2][b] - w[a][b];
                    if (delta < bestDelta - 1e-12)
                    {
                        bestDelta = delta; bestV = v; bestPos = pos;
                    }
                }
            }
            if (bestV < 0) break;
            vector<int> next;
            next.reserve(route.size() + 1);
            for (int i = 0; i < (int)route.size(); ++i)
            {
                if (i == bestPos) next.push_back(bestV + 2);
                next.push_back(route[i]);
            }
            route.swap(next);
            used[bestV] = 1;
            load += dem[bestV];
            --remaining;
        }
        outRoutes[r] = route;
        outLoads[r] = load;
    }
    return remaining == 0;
}

// ==================== 构造起点：参数化Clarke-Wright节约法 ====================
// 对给定λ计算每对客户的无向节约值 sλ(i,j)=d(0,i)+d(0,j)-λ*d(i,j)，
// 只保留正节约并按从大到小排序（值相同按i,j字典序稳定确定性）。
// 初始每个客户i单独成为一条路线[i+2]，载重dem[i]，routeOf记录所属路线索引，active标记在用。
// 依次考察排好序的每个客户对(i,j)：
//   1) 若已同属一条路线（ri==rj）则合并会成环/无意义，跳过；
//   2) 若两车需求之和超capacity+eps，容量不允许，跳过；
//   3) 节约法只从路线端点合并：i必须是A的端点，j必须是B的端点；否则合并会分叉，跳过。
//      通过把A反向确保i在A尾、把B反向确保j在B头，然后把B接在A后面，更新B所有客户的
//      routeOf为ri，load[ri]+=load[rj]，active[rj]=false并清空B，routeCount--。
//   4) 不在routeCount降到K时停止，而是继续尝试所有正节约直到列表结束：题目允许最多K辆，
//      用更少车辆合法且正节约的合并使目标总路程下降；只有最终routeCount>K才返回false。
// 输出：active路线转成闭合[1,...,1]放入outRoutes前routeCount个槽，其余为空；outLoads同步。
// 返回false仅表示“这种λ合并顺序得到的路线数超过K”，不证明CVRP不可行。
// 复杂度：生成并排序O(m²logm)，合并O(m²)；m<=30-几百适量。
// Build one Clarke-Wright solution for a given route-shape parameter lambda:
// s_lambda(i,j) = d(0,i)+d(0,j)-lambda*d(i,j).  Returns false when this merge
// order needs more than K routes (heuristic failure, not a proof).
static inline bool buildSavingsForLambda(const vector<vector<double> >& w,
                                         const vector<double>& dem, int K,
                                         double capacity, double lambda,
                                         vector<vector<int> >& outRoutes,
                                         vector<double>& outLoads)
{
    int m = (int)dem.size();
    vector<vector<int> > routes(m);
    vector<double> load(m, 0.0);
    vector<int> routeOf(m);
    vector<char> active(m, 0);
    for (int i = 0; i < m; ++i)
    {
        routes[i].push_back(i + 2);
        load[i] = dem[i];
        routeOf[i] = i;
        active[i] = 1;
    }
    int routeCount = m;
    struct Sav { double s; int i, j; };
    vector<Sav> sv;
    for (int i = 0; i < m; ++i)
        for (int j = i + 1; j < m; ++j)
        {
            double s = w[1][i + 2] + w[1][j + 2] - lambda * w[i + 2][j + 2];
            if (s > 1e-12)
            {
                Sav e; e.s = s; e.i = i; e.j = j;
                sv.push_back(e);
            }
        }
    struct SavCmp
    {
        bool operator()(const Sav& a, const Sav& b) const
        {
            if (a.s != b.s) return a.s > b.s;
            if (a.i != b.i) return a.i < b.i;
            return a.j < b.j;
        }
    };
    sort(sv.begin(), sv.end(), SavCmp());
    // Continue through all positive savings; using fewer than K routes is legal.
    for (size_t k = 0; k < sv.size() && routeCount > 1; ++k)
    {
        int i = sv[k].i, j = sv[k].j;
        int ri = routeOf[i], rj = routeOf[j];
        if (ri == rj) continue;
        if (load[ri] + load[rj] > capacity + 1e-9) continue;
        vector<int>& A = routes[ri];
        vector<int>& B = routes[rj];
        bool iAtEnd = (A.back() == i + 2 || A.front() == i + 2);
        bool jAtEnd = (B.back() == j + 2 || B.front() == j + 2);
        if (!iAtEnd || !jAtEnd) continue;
        if (A.back() != i + 2) reverse(A.begin(), A.end());
        if (B.front() != j + 2) reverse(B.begin(), B.end());
        for (size_t t = 0; t < B.size(); ++t)
        {
            int cust = B[t];
            routeOf[cust - 2] = ri;
            A.push_back(cust);
        }
        load[ri] += load[rj];
        active[rj] = 0;
        B.clear();
        --routeCount;
    }
    if (routeCount > K) return false;
    outRoutes.assign(K, vector<int>());
    outLoads.assign(K, 0.0);
    int slot = 0;
    for (int r = 0; r < m; ++r)
    {
        if (!active[r]) continue;
        const vector<int>& R = routes[r];
        vector<int>& full = outRoutes[slot];
        full.push_back(1);
        for (size_t t = 0; t < R.size(); ++t) full.push_back(R[t]);
        full.push_back(1);
        outLoads[slot] = load[r];
        ++slot;
    }
    return true;
}

// ==================== ILS扰动：随机容量可行swap ====================
// 从当前解的所有“路线-客户位置”对中构造pos列表（排除路线首尾仓库）。
// 若客户总数<2无法扰动返回false；最多尝试60次随机选两个不同位置(i1,i2)：
//   - 若在同一路线：直接交换两个位置上的客户（只改变访问顺序，装载不变、天然可行）；
//   - 若在不同路线：ca与cb对调，计算两车新载重la,lb；若任一超容量则本次抽样作废继续试，
//     否则交换并更新loads后返回true。
// 目的：给局部最优解一个“可接受劣化”的随机踢动，使其离开当前VND吸引域；VND之后
// 若总成本比历史最好更好才保留。算法固定mt19937种子，所以随机序列可复现。
// 返回false表示60次都没找到合法的两个客户交换（例如只有1个客户或容量极紧全部跨车不合法）。
// Random feasible swap used as an ILS perturbation: either swap two customers
// inside one route or between two routes when both capacity checks pass.
static inline bool randomSwapPerturb(vector<vector<int> >& routes, vector<double>& loads,
                                     const vector<double>& dem, double capacity,
                                     mt19937& rng)
{
    vector<pair<int, int> > pos;
    for (int k = 0; k < (int)routes.size(); ++k)
        for (int p = 1; p + 1 < (int)routes[k].size(); ++p)
            pos.push_back(make_pair(k, p));
    if (pos.size() < 2) return false;
    for (int tries = 0; tries < 60; ++tries)
    {
        size_t i1 = (size_t)(rng() % pos.size());
        size_t i2 = (size_t)(rng() % (pos.size() - 1));
        if (i2 >= i1) ++i2;
        int a = pos[i1].first, pa = pos[i1].second;
        int b = pos[i2].first, pb = pos[i2].second;
        if (a == b)
        {
            swap(routes[a][pa], routes[a][pb]);   // intra-route order perturbation
            return true;
        }
        int ca = routes[a][pa], cb = routes[b][pb];
        double da = dem[ca - 2], db = dem[cb - 2];
        double la = loads[a] - da + db;
        double lb = loads[b] - db + da;
        if (la > capacity + 1e-9 || lb > capacity + 1e-9) continue;
        routes[a][pa] = cb;
        routes[b][pb] = ca;
        loads[a] = la;
        loads[b] = lb;
        return true;
    }
    return false;
}

// ======================= 启发式CVRP总入口 =======================
// solveVRPSavings(g,demand,K,capacity)完整流程（对应文件头CVRP启发式说明）：
// 1. 读取n,m；K<1/负顶点数/需求数组太短抛异常；m==0返回空路线费用0可行。
// 2. 转稠密权阵w并requireComplete；取零基dem数组；负需求抛异常；
//    单车需求>Q或capacity<0或总需求>K*Q（超+1e-9容差）→数学必要条件违反，
//    返回status=Infeasible、totalCost=仅∞，注明总需求下界/单客户超载；
//    其他情况不能直接断言不可行，要继续尝试构造。
// 3. 计算合法下界lowerBound（度数+MST），startsTried=10（7节约+3插入）。
// 4. 阶段一多起点：
//    - λ数组7个值逐个调用buildSavingsForLambda；失败只跳过；
//    - mode=0,1,2逐个调用buildCheapestInsertion；失败只跳过；
//    每个成功构造调用evaluate lambda：foundStarts++，polishVRPSolution局部打磨，
//    再用tourCost重新求总费用；若严格小于历史bestCost则复制为bestRoutes/bestLoads。
// 5. 若foundStarts==0：返回默认的HeuristicFailed，totalCost=∞，note强调不证明不可行。
// 6. 阶段二ILS：固定mt19937 rng(20261222u)，32轮。
//    每轮trial从当前历史最好解复制；希望做2或3次随机swap扰动（desired=2+rng()%2），
//    每次调用randomSwapPerturb，最多尝试20次收集done>0即可；若一个都没扰动成功跳过。
//    对trial运行polishVRPSolution，再重新算总cost；若比历史bestCost严格下降，
//    接受为新最好（交换routes/loads）并ilsImprovements++；否则丢弃trial保持原最好。
// 7. 填充res.startsFeasible=foundStarts，res.ilsRounds=32，totalCost=bestCost，
//    routes/loads为最终最好；status=HeuristicFeasible；note注明组成与无最优保证。
// 复杂度：10个构造+VND约毫秒级（n31约16ms），ILS再乘约32轮；质量提升来自多样化起点、
// 更强邻域和跳出局部最优，但始终是启发式，不能保证全局最优，也不能取代精确m<=16。
// Multi-start parameterized Clarke-Wright + cheapest-insertion starts
// + variable-neighborhood descent + iterated local search (ILS).
// Starts (10 total): lambda in {0.4,0.6,0.8,1.0,1.2,1.5,2.0}, plus three
// deterministic cheapest-insertion constructions (farthest/nearest/largest
// demand seed).  Every feasible start is polished under:
//   intra-route 2-opt, Or-opt chains 1..5 (both orientations),
//   inter-route Or-opt relocate chains 1..5, swap(1,1), 2-opt* tail exchange.
// ILS then runs fixed-seed randomized perturbations from the best solution:
// 2 feasible swaps followed by full VND; a round is kept only if total cost
// improves.  Still a heuristic: no optimality or approximation guarantee.
inline VRPResult solveVRPSavings(arrayWGraph<double>& g, const vector<double>& demand,
                                 int K, double capacity)
{
    int n = g.numberOfVertices();
    int m = n - 1;
    VRPResult res;
    res.totalCost = numeric_limits<double>::infinity();
    res.status = VRPStatus::HeuristicFailed;
    res.note = "HEURISTIC_FAILED: all multi-start savings/insertion runs used more than K routes; infeasibility is NOT proven";
    if (K < 1) throw illegalParameterValue("VRP: K must be >= 1");
    if (m < 0) throw illegalParameterValue("VRP: invalid number of vertices");
    if ((int)demand.size() < n + 1)
        throw illegalParameterValue("VRP: demand array is too short");
    if (m == 0)
    {
        res.totalCost = 0.0;
        res.routes.resize(K);
        res.loads.assign(K, 0.0);
        res.status = VRPStatus::HeuristicFeasible;
        res.note = "HEURISTIC_FEASIBLE: no customers, empty solution";
        return res;
    }

    vector<vector<double> > w = weightMatrix(g);
    requireComplete(w, "solveVRPSavings");
    vector<double> dem(m);
    double totalDemand = 0.0;
    for (int i = 0; i < m; ++i)
    {
        dem[i] = demand[i + 2];
        if (dem[i] < 0.0) throw illegalParameterValue("VRP: negative demand");
        if (dem[i] > capacity + 1e-9)
        {
            res.status = VRPStatus::Infeasible;
            res.note = "INFEASIBLE: a single customer exceeds vehicle capacity";
            return res;
        }
        totalDemand += dem[i];
    }
    if (capacity < 0.0 || totalDemand > K * capacity + 1e-9)
    {
        res.status = VRPStatus::Infeasible;
        res.note = "INFEASIBLE: total demand exceeds K*capacity (proven lower bound)";
        return res;
    }

    res.lowerBound = vrpDegreeLowerBound(w);
    res.startsTried = 10;                  // 7 lambda savings + 3 insertion variants
    const double lambdas[7] = {0.4, 0.6, 0.8, 1.0, 1.2, 1.5, 2.0};
    double bestCost = numeric_limits<double>::infinity();
    vector<vector<int> > bestRoutes;
    vector<double> bestLoads;
    int foundStarts = 0;

    // Evaluate one feasible initial solution after full local-search descent.
    // (C++11 lambda; captures best state by reference.)
    auto evaluate = [&](vector<vector<int> >& curRoutes, vector<double>& curLoads)
    {
        ++foundStarts;
        polishVRPSolution(curRoutes, curLoads, dem, capacity, w);
        double total = 0.0;
        for (int k = 0; k < K; ++k)
            if (!curRoutes[k].empty()) total += tourCost(curRoutes[k], w);
        if (total + 1e-12 < bestCost)
        {
            bestCost = total;
            bestRoutes = curRoutes;
            bestLoads = curLoads;
        }
    };

    // Start family 1: seven parameterized savings variants.
    for (int li = 0; li < 7; ++li)
    {
        vector<vector<int> > curRoutes;
        vector<double> curLoads;
        if (!buildSavingsForLambda(w, dem, K, capacity, lambdas[li], curRoutes, curLoads))
            continue;
        evaluate(curRoutes, curLoads);
    }
    // Start family 2: three deterministic cheapest-insertion constructions.
    for (int mode = 0; mode < 3; ++mode)
    {
        vector<vector<int> > curRoutes;
        vector<double> curLoads;
        if (!buildCheapestInsertion(w, dem, K, capacity, mode, curRoutes, curLoads))
            continue;
        evaluate(curRoutes, curLoads);
    }

    if (foundStarts == 0)
        return res;                        // HeuristicFailed, note already set

    // Iterated local search: perturb the best solution with 2 feasible swaps,
    // re-run full VND, accept only a strict improvement.  Fixed seed makes all
    // outputs and tests deterministic.
    const int ILS_ROUNDS = 32;
    res.ilsRounds = ILS_ROUNDS;
    mt19937 rng(20261222u);
    for (int round = 0; round < ILS_ROUNDS; ++round)
    {
        vector<vector<int> > trialRoutes = bestRoutes;
        vector<double> trialLoads = bestLoads;
        int desired = 2 + (int)(rng() % 2);      // perturb with 2 or 3 random swaps
        int done = 0;
        for (int attempts = 0; attempts < 20 && done < desired; ++attempts)
            if (randomSwapPerturb(trialRoutes, trialLoads, dem, capacity, rng))
                ++done;
        if (done == 0) continue;
        polishVRPSolution(trialRoutes, trialLoads, dem, capacity, w);
        double total = 0.0;
        for (int k = 0; k < K; ++k)
            if (!trialRoutes[k].empty()) total += tourCost(trialRoutes[k], w);
        if (total + 1e-12 < bestCost)
        {
            bestCost = total;
            bestRoutes.swap(trialRoutes);
            bestLoads.swap(trialLoads);
            ++res.ilsImprovements;
        }
    }

    res.startsFeasible = foundStarts;
    res.totalCost = bestCost;
    res.routes.swap(bestRoutes);
    res.loads.swap(bestLoads);
    res.status = VRPStatus::HeuristicFeasible;
    res.note = "HEURISTIC_FEASIBLE: multi-start parameterized savings + cheapest insertion + VND(2-opt/Or-opt/relocate/swap/2-opt*) + ILS; optimality not guaranteed";
    return res;
}

#endif
