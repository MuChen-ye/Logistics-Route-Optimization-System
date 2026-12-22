/**
 * @file test_logistics.cpp
 * @brief 物流算法库单元测试（200项断言）：TSP精确/启发式、精确/启发式CVRP、状态与下界
 *
 * ================================ 测试设计思路 ================================
 * 1) 结构与合法性检查：validTour确认TSP回路长度、首尾仓库、每个客户恰好一次；
 *    随机坐标由固定种子生成，保证可复现。closeTo用1e-9比较费用。
 * 2) TSP：小规模暴力枚举作为独立基准对拍Held-Karp；已知线性算例校验精确值；
 *    多起点启发式检查费用>=精确最优、路线合法，并断言结果为2-opt与Or-opt局部最优；
 *    边界包括n=0/1、m>18拒绝、非完全图抛异常。
 * 3) 精确CVRP：直线小例手算最优8；需求/容量边界含不可行、零需求极小容量溢出回归；
 *    随机小实例用文件内独立暴力oracle bruteVRP逐项枚举车辆分配和组内全排列对拍；
 *    所有可行解检查路线、载重、客户覆盖；m=16规模护卫检查能完成且状态/路线正确。
 * 4) 启发式CVRP：直线例验证会继续合并到少于K辆；n10/n31核验所有客户一次、容量、总成本重算、
 *    不劣于旧基准；直接调用polish/relocate/swap/twoOptStar检查达到相应邻域局部最优；
 *    参数化多起点统计startsTried/startsFeasible/ilsRounds；下界lowerBound<=精确值/启发式值。
 * 5) 状态语义：构造经典λ=1失败但多起点可救回的实例；构造所有起点失败但精确最优存在
 *    43.8866的更难实例，断言返回HeuristicFailed且∞而非Infeasible，note注明不证明不可行。
 *    数学不可行（超总容量等）必须返回Infeasible。
 * 6) 所有断言用CHECK计数，失败打印行号，main返回非0当且仅当failures>0。
 */
#include <iostream>
#include <vector>
#include <cmath>
#include <limits>
#include "logistics.h"

using namespace std;

static int checks = 0, failures = 0;
#define CHECK(cond) \
    do { ++checks; if (!(cond)) { ++failures; \
        cout << "FAIL line " << __LINE__ << ": " #cond << endl; } } while (0)

// 浮点近似比较：绝对容差1e-9（输入坐标/费用在数百量级，足够严格且容忍累加顺序误差）。
static bool closeTo(double a, double b) { return fabs(a - b) < 1e-9; }

// 校验一条TSP闭合回路：长度应为n+1；首尾均为仓库1；每个顶点1..n恰好出现一次于序列内部。
// 用于所有TSP启发式/精确解，确保返回的不是缺客户/重复客户的非法排列。
static bool validTour(const vector<int>& tour, int n)
{
    if ((int)tour.size() != n + 1) return false;
    if (tour.front() != 1 || tour.back() != 1) return false;
    vector<int> seen(n + 1, 0);
    for (size_t i = 1; i + 1 < tour.size(); ++i)
    {
        int v = tour[i];
        if (v < 2 || v > n || seen[v]) return false;
        seen[v] = 1;
    }
    for (int v = 2; v <= n; ++v)
        if (!seen[v]) return false;
    return true;
}

// 测试输入生成：固定seed的srand/rand构造n个坐标，范围[0,99.9]两位小数，保持可复现。
static vector<Point> makeRandomPoints(int n, unsigned seed)
{
    srand(seed);
    vector<Point> pts(n);
    for (int i = 0; i < n; ++i)
    {
        Point p;
        p.x = (rand() % 1000) / 10.0;
        p.y = (rand() % 1000) / 10.0;
        pts[i] = p;
    }
    return pts;
}

// ===================== 独立暴力CVRP oracle（仅测试用） =====================
// 为了独立验证集合划分DP，不复用被测的Held-Karp/划分DP，而是在极小规模直接暴力：
//   - 枚举每个客户分给K辆有标号车之一（递归分配，超容量剪枝）；
//   - 对每辆车内的客户组枚举所有访问排列，计算最短出仓库-访问-回仓库费用；
//   - 所有分组费用相加，取最小值。这样得到的oracle=数学精确最优（可能∞无可行分配）。
// 仅用于m=5/6的小随机实例，指数级但可接受；与生产solveVRP实现完全独立。
//
// assignment to K labeled vehicles and every visiting order inside each route.
static double bruteRouteCost(const vector<int>& customers, const vector<vector<double> >& w)
{
    if (customers.empty()) return 0.0;
    vector<int> p = customers;
    sort(p.begin(), p.end());
    double best = numeric_limits<double>::infinity();
    do
    {
        double c = w[1][p[0]];
        for (size_t i = 0; i + 1 < p.size(); ++i) c += w[p[i]][p[i + 1]];
        c += w[p.back()][1];
        if (c < best) best = c;
    } while (next_permutation(p.begin(), p.end()));
    return best;
}

// 暴力分配递归第idx个客户：尝试放入每辆仍不超容量的车groups[k]（压入顶点idx+2），
// 递归到idx==m时对K组分别求bruteRouteCost并求和更新best；回溯pop并恢复loads。
static void bruteVrpDfs(int idx, int m, int K, double Q,
                        const vector<vector<double> >& w, const vector<double>& dem0,
                        vector<vector<int> >& groups, vector<double>& loads,
                        double& best)
{
    if (idx == m)
    {
        double total = 0.0;
        for (int k = 0; k < K; ++k) total += bruteRouteCost(groups[k], w);
        if (total < best) best = total;
        return;
    }
    for (int k = 0; k < K; ++k)
    {
        if (loads[k] + dem0[idx] > Q + 1e-9) continue;
        loads[k] += dem0[idx];
        groups[k].push_back(idx + 2);
        bruteVrpDfs(idx + 1, m, K, Q, w, dem0, groups, loads, best);
        groups[k].pop_back();
        loads[k] -= dem0[idx];
    }
}

// 暴力oracle入口：dem0是零基m个客户需求；初始化K个空组、负载0、best=+∞后调用DFS。
// 返回值有限表示存在容量可行分配及其真实最优费用；返回∞表示枚举证明无可行分配。
static double bruteVRP(const vector<vector<double> >& w, const vector<double>& dem0,
                       int K, double Q)
{
    vector<vector<int> > groups(K);
    vector<double> loads(K, 0.0);
    double best = numeric_limits<double>::infinity();
    bruteVrpDfs(0, (int)dem0.size(), K, Q, w, dem0, groups, loads, best);
    return best;
}

int main()
{
    // ---------- build graph from points ----------
    vector<Point> square;
    square.push_back(Point{0, 0}); square.push_back(Point{1, 0});
    square.push_back(Point{1, 1}); square.push_back(Point{0, 1});
    arrayWGraph<double> gsq(4);
    buildGraphFromPoints(gsq, square);
    CHECK(gsq.numberOfEdges() == 6);          // complete graph K4
    CHECK(gsq.existsEdge(1, 2) && gsq.existsEdge(2, 1));
    CHECK(gsq.existsEdge(1, 3) && gsq.existsEdge(1, 4));
    CHECK(closeTo(gsq.degree(1) + 0.0, 3.0));
    CHECK(gsq.cycle() == true);               // K4 has triangles
    // weight of diagonal (1,3) = sqrt(2)
    vertexIterator<double>* it = gsq.iterator(1);
    int to; double wt; double diagW = -1;
    while ((to = it->next(wt)) != 0)
        if (to == 3) diagW = wt;
    delete it;
    CHECK(closeTo(diagW, sqrt(2.0)));

    bool threw = false;
    try { vector<Point> p2(3); buildGraphFromPoints(gsq, p2); }
    catch (illegalParameterValue&) { threw = true; }
    CHECK(threw);

    // ---------- TSP DP vs brute force (n = 6, 8) ----------
    for (int n = 6; n <= 8; n += 2)
    {
        vector<Point> pts = makeRandomPoints(n, 100u + n);
        arrayWGraph<double> g(n);
        buildGraphFromPoints(g, pts);

        TSPResult dp = solveTSP(g);
        TSPResult br = solveTSPBrute(g);
        CHECK(validTour(dp.tour, n));
        CHECK(validTour(br.tour, n));
        CHECK(closeTo(dp.cost, br.cost));

        // DP cost equals cost recomputed from its own tour
        vector<vector<double> > w = weightMatrix(g);
        CHECK(closeTo(dp.cost, tourCost(dp.tour, w)));
    }

    // ---------- TSP DP medium (n = 11) ----------
    {
        vector<Point> pts = makeRandomPoints(11, 20261221u);
        arrayWGraph<double> g(11);
        buildGraphFromPoints(g, pts);
        TSPResult dp = solveTSP(g);
        CHECK(validTour(dp.tour, 11));
        vector<vector<double> > w = weightMatrix(g);
        CHECK(closeTo(dp.cost, tourCost(dp.tour, w)));
    }

    // ---------- TSP DP large (n = 16) ----------
    {
        vector<Point> pts = makeRandomPoints(16, 20261222u);
        arrayWGraph<double> g(16);
        buildGraphFromPoints(g, pts);
        TSPResult dp = solveTSP(g);
        CHECK(validTour(dp.tour, 16));
    }

    // ---------- NN + 2-opt: valid tour, cost >= optimum ----------
    {
        vector<Point> pts = makeRandomPoints(12, 42u);
        arrayWGraph<double> g(12);
        buildGraphFromPoints(g, pts);
        TSPResult dp = solveTSP(g);
        TSPResult h = solveTSPNN2Opt(g);
        CHECK(validTour(h.tour, 12));
        CHECK(h.cost + 1e-9 >= dp.cost);
        vector<vector<double> > w = weightMatrix(g);
        vector<int> checkTour = h.tour;
        CHECK(polishRoute2Opt(checkTour, w) == false);
        CHECK(improveTourOrOpt(checkTour, w) == false);   // multi-start result is 2-opt/Or-opt local optimum
    }

    // ---------- edge cases ----------
    {
        arrayWGraph<double> e0(0), e1(1);
        TSPResult r0 = solveTSP(e0), r1 = solveTSP(e1);
        CHECK(r0.cost == 0.0 && r0.tour.empty());
        CHECK(r1.cost == 0.0 && r1.tour.size() == 1 && r1.tour[0] == 1);

        arrayWGraph<double> big(20);
        bool thrown = false;
        try { solveTSP(big); }
        catch (illegalParameterValue&) { thrown = true; }
        CHECK(thrown);

        // Every routing solver accepts only complete graphs; hand-built incomplete
        // input must throw a clear exception (no +inf DP arithmetic / vertex -1).
        arrayWGraph<double> incomplete(4);
        incomplete.insertEdge(1, 2, 1.0);
        incomplete.insertEdge(2, 3, 1.0);
        incomplete.insertEdge(3, 4, 1.0);
        vector<double> zeroDem(5, 0.0);
        thrown = false; try { solveTSPBrute(incomplete); } catch (illegalParameterValue&) { thrown = true; }
        CHECK(thrown);
        thrown = false; try { solveTSP(incomplete); } catch (illegalParameterValue&) { thrown = true; }
        CHECK(thrown);
        thrown = false; try { solveTSPNN2Opt(incomplete); } catch (illegalParameterValue&) { thrown = true; }
        CHECK(thrown);
        thrown = false; try { solveVRP(incomplete, zeroDem, 2, 10.0); } catch (illegalParameterValue&) { thrown = true; }
        CHECK(thrown);
        thrown = false; try { solveVRPSavings(incomplete, zeroDem, 2, 10.0); } catch (illegalParameterValue&) { thrown = true; }
        CHECK(thrown);

        // Zero demand with a sub-1e-9 capacity used to make the volume-bound
        // ceiling produce an out-of-range double-to-int conversion.
        vector<Point> tinyPts;
        tinyPts.push_back(Point{0, 0}); tinyPts.push_back(Point{1, 0});
        tinyPts.push_back(Point{2, 0}); tinyPts.push_back(Point{3, 0});
        arrayWGraph<double> zeroGraph(4);
        buildGraphFromPoints(zeroGraph, tinyPts);
        vector<double> zero4(5, 0.0);
        VRPResult z = solveVRP(zeroGraph, zero4, 2, 1e-300);
        CHECK(z.status == VRPStatus::ExactOptimal && z.hasSolution());
        CHECK(std::isfinite(z.totalCost) && z.totalCost >= 0.0);
        VRPResult zh = solveVRPSavings(zeroGraph, zero4, 2, 1e-300);
        CHECK(zh.status == VRPStatus::HeuristicFeasible && zh.hasSolution());
    }

    // ---------- CVRP: line instance, 1 depot + 3 customers at x=1,2,3 ----------
    {
        vector<Point> line;
        line.push_back(Point{0, 0});
        line.push_back(Point{1, 0});
        line.push_back(Point{2, 0});
        line.push_back(Point{3, 0});
        arrayWGraph<double> g(4);
        buildGraphFromPoints(g, line);

        // demands: depot 0; customers 6,6,6 ; K=2, Q=12
        // optimal: {2} (cost 2) + {3,4} (1->3->4->1 = 2+1+3=6) => 8
        vector<double> dem(5, 0.0);
        dem[2] = 6; dem[3] = 6; dem[4] = 6;
        VRPResult v = solveVRP(g, dem, 2, 12.0);
        CHECK(closeTo(v.totalCost, 8.0));
        CHECK(v.routes.size() == 2);
        CHECK(v.status == VRPStatus::ExactOptimal && v.isExact() && v.hasSolution());
        CHECK(v.lowerBound > 0.0 && v.lowerBound <= v.totalCost + 1e-9);
        double sumLoad = 0.0;
        int visited = 0;
        vector<int> seen(5, 0);
        for (size_t k = 0; k < v.routes.size(); ++k)
        {
            sumLoad += v.loads[k];
            CHECK(v.loads[k] <= 12.0 + 1e-9);
            if (!v.routes[k].empty())
            {
                CHECK(v.routes[k].front() == 1 && v.routes[k].back() == 1);
                for (size_t i = 1; i + 1 < v.routes[k].size(); ++i)
                {
                    int c = v.routes[k][i];
                    seen[c]++;
                    ++visited;
                }
            }
        }
        CHECK(closeTo(sumLoad, 18.0));
        CHECK(visited == 3);
        CHECK(seen[2] == 1 && seen[3] == 1 && seen[4] == 1);

        // infeasible: K=1, cap=12 (total demand 18)
        VRPResult inf = solveVRP(g, dem, 1, 12.0);
        CHECK(std::isinf(inf.totalCost));
        CHECK(inf.status == VRPStatus::Infeasible && !inf.hasSolution());

        // K=1 with large capacity == TSP
        VRPResult one = solveVRP(g, dem, 1, 1000.0);
        TSPResult tsp = solveTSP(g);
        CHECK(closeTo(one.totalCost, tsp.cost));
    }

    // ---------- CVRP random 10-vertex instance (depot + 9 customers) ----------
    {
        vector<Point> pts = makeRandomPoints(10, 20261223u);
        arrayWGraph<double> g(10);
        buildGraphFromPoints(g, pts);
        vector<double> dem(11, 0.0);
        double dd[9] = {12, 18, 15, 20, 10, 14, 16, 11, 13};
        for (int i = 0; i < 9; ++i) dem[i + 2] = dd[i];

        VRPResult v = solveVRP(g, dem, 3, 50.0);
        CHECK(!std::isinf(v.totalCost));
        CHECK(v.routes.size() == 3);
        CHECK(v.status == VRPStatus::ExactOptimal && v.isExact() && v.hasSolution());
        double sumLoad = 0.0;
        vector<int> seen(11, 0);
        vector<vector<double> > w = weightMatrix(g);
        double totalCheck = 0.0;
        for (size_t k = 0; k < v.routes.size(); ++k)
        {
            sumLoad += v.loads[k];
            CHECK(v.loads[k] <= 50.0 + 1e-9);
            if (!v.routes[k].empty())
            {
                CHECK(v.routes[k].front() == 1 && v.routes[k].back() == 1);
                totalCheck += tourCost(v.routes[k], w);
                for (size_t i = 1; i + 1 < v.routes[k].size(); ++i)
                    seen[v.routes[k][i]]++;
            }
        }
        CHECK(closeTo(sumLoad, 129.0));
        CHECK(closeTo(totalCheck, v.totalCost));
        for (int c = 2; c <= 10; ++c)
            CHECK(seen[c] == 1);
    }

    // ---------- Clarke-Wright savings heuristic ----------
    {
        vector<Point> line;
        line.push_back(Point{0, 0});
        line.push_back(Point{1, 0});
        line.push_back(Point{2, 0});
        line.push_back(Point{3, 0});
        arrayWGraph<double> g(4);
        buildGraphFromPoints(g, line);
        vector<double> dem(5, 0.0);
        dem[2] = 6; dem[3] = 6; dem[4] = 6;
        VRPResult v = solveVRPSavings(g, dem, 2, 12.0);
        CHECK(closeTo(v.totalCost, 8.0));
        CHECK(v.routes.size() == 2);
        CHECK(v.status == VRPStatus::HeuristicFeasible && v.hasSolution() && !v.isExact());
        // With capacity 20 all three customers fit one vehicle.  A full savings
        // implementation must keep merging past routeCount<=K (using fewer than
        // K vehicles is legal) and find the single-route cost 6, not stop at 2 routes.
        VRPResult collapsed = solveVRPSavings(g, dem, 2, 20.0);
        CHECK(collapsed.status == VRPStatus::HeuristicFeasible && collapsed.hasSolution());
        CHECK(closeTo(collapsed.totalCost, 6.0));
        int nonEmptyRoutes = 0;
        for (size_t k = 0; k < collapsed.routes.size(); ++k)
            if (!collapsed.routes[k].empty()) ++nonEmptyRoutes;
        CHECK(nonEmptyRoutes == 1);
    }
    {
        vector<Point> pts = makeRandomPoints(10, 20261223u);
        arrayWGraph<double> g(10);
        buildGraphFromPoints(g, pts);
        vector<double> dem(11, 0.0);
        double dd[9] = {12, 18, 15, 20, 10, 14, 16, 11, 13};
        for (int i = 0; i < 9; ++i) dem[i + 2] = dd[i];
        VRPResult ex = solveVRP(g, dem, 3, 50.0);
        VRPResult hv = solveVRPSavings(g, dem, 3, 50.0);
        CHECK(!std::isinf(hv.totalCost));
        CHECK(hv.totalCost + 1e-9 >= ex.totalCost);
        CHECK(hv.status == VRPStatus::HeuristicFeasible && hv.hasSolution() && !hv.isExact());
        CHECK(hv.lowerBound > 0.0 && hv.lowerBound <= ex.totalCost + 1e-9);
        CHECK(hv.lowerBound <= hv.totalCost + 1e-9);
        CHECK(hv.startsTried == 10 && hv.startsFeasible >= 1 && hv.ilsRounds == 32);
        int visited = 0; double sumLoad = 0.0;
        vector<int> seen(11, 0);
        for (size_t k = 0; k < hv.routes.size(); ++k)
        {
            sumLoad += hv.loads[k];
            CHECK(hv.loads[k] <= 50.0 + 1e-9);
            if (!hv.routes[k].empty())
            {
                CHECK(hv.routes[k].front() == 1 && hv.routes[k].back() == 1);
                for (size_t i = 1; i + 1 < hv.routes[k].size(); ++i)
                {
                    seen[hv.routes[k][i]]++;
                    ++visited;
                }
            }
        }
        CHECK(visited == 9);
        for (int c = 2; c <= 10; ++c) CHECK(seen[c] == 1);
        CHECK(closeTo(sumLoad, 129.0));
        // The returned heuristic is polished to local optimality in all built-in neighborhoods.
        vector<vector<double> > hw = weightMatrix(g);
        vector<vector<int> > copyRoutes = hv.routes;
        vector<double> copyLoads = hv.loads;
        vector<double> demInternal(10);
        for (int i = 0; i < 9; ++i) demInternal[i] = dem[i + 2];
        for (size_t k = 0; k < copyRoutes.size(); ++k)
            if (!copyRoutes[k].empty())
            {
                CHECK(polishRoute2Opt(copyRoutes[k], hw) == false);
                CHECK(improveTourOrOpt(copyRoutes[k], hw) == false);
            }
        CHECK(relocateOnce(copyRoutes, copyLoads, demInternal, 50.0, hw) == false);
        CHECK(swapOnce(copyRoutes, copyLoads, demInternal, 50.0, hw) == false);
        CHECK(twoOptStarOnce(copyRoutes, copyLoads, demInternal, 50.0, hw) == false);
    }
    // larger instance: 1 depot + 30 customers, K=4, Q=100
    {
        vector<Point> pts = makeRandomPoints(31, 20261224u);
        arrayWGraph<double> g(31);
        buildGraphFromPoints(g, pts);
        vector<double> dem(32, 0.0);
        srand(999u);
        double totalDemand = 0.0;
        for (int c = 2; c <= 31; ++c) { dem[c] = 5 + rand() % 16; totalDemand += dem[c]; }
        VRPResult hv = solveVRPSavings(g, dem, 4, 100.0);
        CHECK(!std::isinf(hv.totalCost));
        CHECK(hv.status == VRPStatus::HeuristicFeasible && hv.hasSolution() && !hv.isExact());
        CHECK(hv.lowerBound > 0.0 && hv.lowerBound <= hv.totalCost + 1e-9);
        CHECK(hv.startsTried == 10 && hv.startsFeasible >= 1 && hv.ilsRounds == 32);
        int usedVeh = 0; int visited = 0; double sumLoad = 0.0;
        vector<int> seen(32, 0);
        for (size_t k = 0; k < hv.routes.size(); ++k)
        {
            sumLoad += hv.loads[k];
            CHECK(hv.loads[k] <= 100.0 + 1e-9);
            if (!hv.routes[k].empty())
            {
                ++usedVeh;
                CHECK(hv.routes[k].front() == 1 && hv.routes[k].back() == 1);
                for (size_t i = 1; i + 1 < hv.routes[k].size(); ++i)
                {
                    seen[hv.routes[k][i]]++;
                    ++visited;
                }
            }
        }
        CHECK(usedVeh <= 4);
        CHECK(visited == 30);
        for (int c = 2; c <= 31; ++c) CHECK(seen[c] == 1);
        CHECK(closeTo(sumLoad, totalDemand));
        CHECK(hv.totalCost <= 798.186 + 1e-6);   // not worse than the old pure-savings baseline
    }

    // ---------- status semantics: heuristic failure is NOT infeasibility ----------
    {
        // Total demand 40 <= K*Q = 42 and an exact solution exists, but the classic
        // lambda=1 greedy merge cannot pack these customers into K=2 routes.
        // Multi-start parameterized savings rescues this instance.
        vector<Point> pts;
        double xx[8] = {0, 0.9, 2.4, 6.6, 5.8, 4.3, 6.5, 0.4};
        double yy[8] = {3.1, 8.8, 6.9, 3.5, 0.3, 3.7, 4.9, 6.4};
        for (int i = 0; i < 8; ++i) pts.push_back(Point{xx[i], yy[i]});
        arrayWGraph<double> g(8);
        buildGraphFromPoints(g, pts);
        double dd[7] = {3, 5, 9, 8, 8, 5, 2};
        vector<double> dem(9, 0.0);
        for (int i = 0; i < 7; ++i) dem[i + 2] = dd[i];
        VRPResult ex = solveVRP(g, dem, 2, 21.0);
        CHECK(ex.status == VRPStatus::ExactOptimal && ex.hasSolution() && std::isfinite(ex.totalCost));
        vector<double> internalDem(dd, dd + 7);
        vector<vector<int> > classicRoutes;
        vector<double> classicLoads;
        CHECK(buildSavingsForLambda(weightMatrix(g), internalDem, 2, 21.0, 1.0,
                                    classicRoutes, classicLoads) == false);
        VRPResult hv = solveVRPSavings(g, dem, 2, 21.0);
        CHECK(hv.status == VRPStatus::HeuristicFeasible && hv.hasSolution());
        CHECK(hv.startsTried == 10 && hv.startsFeasible >= 1 && hv.ilsRounds == 32);
        CHECK(hv.totalCost + 1e-9 >= ex.totalCost);
    }
    {
        // Harder feasible instance (total demand 70 = K*Q): every savings and
        // cheapest-insertion start fails to pack into K=2 routes, while exact
        // solver still proves optimum 43.8866 exists.  Public heuristic must say
        // HeuristicFailed, never Infeasible.
        double xx[11] = {0.8, 7.5, 2.7, 1.7, 8.1, 6.1, 0.5, 5.4, 6.6, 3.7, 4.7};
        double yy[11] = {7.7, 3.2, 3.9, 9.1, 9.6, 6.8, 9.5, 3, 2.3, 7, 1.2};
        vector<Point> pts;
        for (int i = 0; i < 11; ++i) pts.push_back(Point{xx[i], yy[i]});
        arrayWGraph<double> g(11);
        buildGraphFromPoints(g, pts);
        double dd[10] = {10, 6, 9, 4, 4, 9, 8, 8, 5, 7};
        vector<double> dem(12, 0.0);
        for (int i = 0; i < 10; ++i) dem[i + 2] = dd[i];
        VRPResult ex = solveVRP(g, dem, 2, 35.0);
        CHECK(ex.status == VRPStatus::ExactOptimal && ex.hasSolution());
        VRPResult hv = solveVRPSavings(g, dem, 2, 35.0);
        CHECK(hv.status == VRPStatus::HeuristicFailed);
        CHECK(!hv.hasSolution() && std::isinf(hv.totalCost));
        CHECK(hv.note.find("NOT proven") != string::npos);
    }

    // ---------- independent brute-force oracle for exact CVRP (small random) ----------
    {
        for (unsigned seed = 1; seed <= 8; ++seed)
        {
            int m = 5 + (seed % 2);            // 5 or 6 customers
            int K = 2 + (seed % 2);            // 2 or 3 vehicles
            int n = m + 1;
            vector<Point> pts = makeRandomPoints(n, 800u + seed);
            arrayWGraph<double> g(n);
            buildGraphFromPoints(g, pts);
            vector<double> dem(n + 1, 0.0), dem0(m, 0.0);
            srand(900u + seed);
            double total = 0.0;
            for (int i = 0; i < m; ++i) { dem0[i] = 1.0 + (rand() % 5); dem[i + 2] = dem0[i]; total += dem0[i]; }
            double Q = ceil(total / K) + 1.0;
            VRPResult v = solveVRP(g, dem, K, Q);
            double oracle = bruteVRP(weightMatrix(g), dem0, K, Q);
            if (std::isfinite(oracle))
            {
                CHECK(v.status == VRPStatus::ExactOptimal && v.hasSolution());
                CHECK(std::isfinite(v.totalCost) && closeTo(v.totalCost, oracle));
            }
            else
            {
                CHECK(v.status == VRPStatus::Infeasible && !v.hasSolution());
            }
        }
    }

    // ---------- exact CVRP raised-size guard: m=16 customers, K=4 ----------
    {
        const int m16 = 16;
        vector<Point> pts = makeRandomPoints(m16 + 1, 20261230u);
        arrayWGraph<double> g(m16 + 1);
        buildGraphFromPoints(g, pts);
        vector<double> dem(m16 + 2, 0.0);
        for (int c = 2; c <= m16 + 1; ++c) dem[c] = 1.0;
        VRPResult v = solveVRP(g, dem, 4, 16.0);   // every customer subset fits one vehicle
        CHECK(v.status == VRPStatus::ExactOptimal && v.isExact() && v.hasSolution());
        CHECK(v.routes.size() == 4 && std::isfinite(v.totalCost) && v.totalCost > 0.0);
        int used = 0; double loadSum = 0.0; vector<int> seen(m16 + 2, 0);
        for (size_t k = 0; k < v.routes.size(); ++k)
        {
            loadSum += v.loads[k];
            CHECK(v.loads[k] <= 16.0 + 1e-9);
            if (!v.routes[k].empty())
            {
                ++used;
                CHECK(v.routes[k].front() == 1 && v.routes[k].back() == 1);
                for (size_t i = 1; i + 1 < v.routes[k].size(); ++i) seen[v.routes[k][i]]++;
            }
        }
        CHECK(used <= 4 && closeTo(loadSum, 16.0));
        for (int c = 2; c <= 17; ++c) CHECK(seen[c] == 1);
    }

    cout << "logistics checks: " << checks << ", failures: " << failures << endl;
    return failures == 0 ? 0 : 1;
}
