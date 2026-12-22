/**
 * @file app/main.cpp
 * @brief 物流配送路径优化系统的固定演示入口（输出纯文本，可重定向保存）
 *
 * ================================ 演示思路 ================================
 * 本文件不实现算法，只做四件事：
 *   1) 生成或给出算例坐标和客户需求，建立 arrayWGraph<double> 完全图；
 *   2) 调用 logistics.h 中的精确求解器与启发式求解器，分别计时；
 *   3) 把结果格式化打印（费用、耗时、路线、各车装载、状态、下界等）；
 *   4) 通过固定随机种子保证每次运行的输入数据相同，便于对拍与写入报告。
 *
 * 五个算例的设计目的：
 *   (1) small n=6 固定手工坐标：DP、暴力枚举、多起点启发式三方对拍，并顺带演示 cycle()。
 *   (2) medium n=11 固定种子随机坐标：Held-Karp精确TSP对比启发式，看质量与耗时差异。
 *   (3) large n=16：精确DP已接近指数复杂度上限，观察其耗时与启发式加速比。
 *   (4) VRP n=10（1仓库+9客户,K=3,Q=50）：有已知精确解，展示精确CVRP及启发式、
 *       状态、可行起点数、ILS改进次数、相对下界与相对精确解gap。
 *   (5) VRP n=31（K=4,Q=100）：规模超出m<=16精确上限，只用启发式，展示实际物流规模
 *       下的路线、各车载重、用料与状态。总需求382>3*100且4辆车载重均接近容量100。
 *
 * 输出约定：fixed保留三位小数；车辆1始终是仓库；未用车辆打印用量0与(unused)。
 * 编译示例（在项目根目录）：
 *   g++ -std=c++11 -O2 -Wall -Wextra -I src -I src/sahni app/main.cpp -o build/logistics_demo.exe
 * 运行示例：build/logistics_demo.exe > docs/app_results.txt
 * 注意：耗时受机器负载影响，报告引用时应注明实测环境；质量值由固定实例与固定种子决定，可复现。
 */

#include <iostream>
#include <vector>
#include <iomanip>
#include <chrono>
#include <cstdlib>
#include "logistics.h"

using namespace std;

// 生成 n 个确定性伪随机平面坐标，坐标范围为 [0,99.9]（两位小数效果）。
// 使用C的srand(seed)/rand()仅用于生成测试输入（不是算法随机性）；每次调用重置种子，
// 因此相同seed在相同C运行库下得到同一批点。点数少，输入本身不构成性能瓶颈。
static vector<Point> makeRandomPoints(int n, unsigned seed)
{
    srand(seed);
    vector<Point> pts(n);
    for (int i = 0; i < n; ++i)
    {
        pts[i].x = (rand() % 1000) / 10.0;
        pts[i].y = (rand() % 1000) / 10.0;
    }
    return pts;
}

// 按 "1 -> v2 -> ... -> 1" 的格式打印一条路线/回路，不换行（换行由调用方输出）。
// 第一个元素前不加箭头，之后每项前加" -> "；空序列不打印任何内容。
static void printTour(const vector<int>& t)
{
    for (size_t i = 0; i < t.size(); ++i)
        cout << (i ? " -> " : "") << t[i];
}

// 使用 C++11 高精度单调时钟 steady_clock 测耗时，转成毫秒的 double 返回。
// 只包围目标算法调用，不把结果打印计入算法耗时；单次运行仅用于课堂展示量级。
typedef chrono::steady_clock Clock;
static double msSince(Clock::time_point t0)
{
    return chrono::duration_cast<chrono::duration<double, milli> >(Clock::now() - t0).count();
}

int main()
{
    // 全程固定三位小数输出，后续某些装载量处临时 setprecision(0)/(2)，再恢复3。
    cout << fixed << setprecision(3);

    // ========================= 算例1：小规模TSP三方对拍 =========================
    // 仓库(0,0)+5个客户。完全图应有 C(6,2)=15条边；调用cycle()检查图有环（完全图n>=3必有环）。
    // 同一张图分别跑Held-Karp DP、暴力全排列、最终多起点启发式，各自计时输出路线与费用。
    // 三者在欧氏小例上应得相同最优费用25.521（启发式的路径可能只是等价循环移位）。

    // ---------- small: 6 vertices (depot + 5 customers) ----------
    {
        vector<Point> pts;
        pts.push_back(Point{0, 0});
        pts.push_back(Point{4, 1});
        pts.push_back(Point{6, 4});
        pts.push_back(Point{2, 5});
        pts.push_back(Point{7, 7});
        pts.push_back(Point{1, 8});
        arrayWGraph<double> g(6);
        buildGraphFromPoints(g, pts);

        Clock::time_point t0 = Clock::now();
        TSPResult dp = solveTSP(g);
        double tDP = msSince(t0);
        t0 = Clock::now();
        TSPResult br = solveTSPBrute(g);
        double tBR = msSince(t0);
        t0 = Clock::now();
        TSPResult h = solveTSPNN2Opt(g);
        double tH = msSince(t0);

        cout << "== small (n=6: depot 1 + 5 customers) ==" << endl;
        cout << "edges = " << g.numberOfEdges() << ", cycle() = "
             << (g.cycle() ? "true" : "false") << endl;
        cout << "DP     : cost=" << dp.cost << " ms=" << tDP << " tour=";
        printTour(dp.tour); cout << endl;
        cout << "Brute  : cost=" << br.cost << " ms=" << tBR << " tour=";
        printTour(br.tour); cout << endl;
        cout << "NN+2opt: cost=" << h.cost << " ms=" << tH << " tour=";
        printTour(h.tour); cout << endl;
        cout << endl;
    }

    // ===================== 算例2：中等规模TSP（n=11） =====================
    // 固定seed=20261221生成11点；精确DP(m=10<=18)作为基准，对比多起点启发式。
    // gap按 (heuristic-dp)/dp*100% 计算；启发式费用不可能小于精确最优，出现负值是错误。
    // ---------- medium: 11 vertices (depot + 10 customers) ----------
    {
        vector<Point> pts = makeRandomPoints(11, 20261221u);
        arrayWGraph<double> g(11);
        buildGraphFromPoints(g, pts);

        Clock::time_point t0 = Clock::now();
        TSPResult dp = solveTSP(g);
        double tDP = msSince(t0);
        t0 = Clock::now();
        TSPResult h = solveTSPNN2Opt(g);
        double tH = msSince(t0);

        cout << "== medium (n=11) ==" << endl;
        cout << "edges = " << g.numberOfEdges() << endl;
        cout << "DP     : cost=" << dp.cost << " ms=" << tDP << " tour=";
        printTour(dp.tour); cout << endl;
        cout << "NN+2opt: cost=" << h.cost << " ms=" << tH
             << " gap=" << (h.cost - dp.cost) / dp.cost * 100.0 << "%" << endl;
        cout << endl;
    }

    // ===================== 算例3：较大TSP（n=16） =====================
    // 固定seed=20261222。m=15，Held-Karp状态约15*2^15≈49万，已能明显看到DP指数耗时；
    // 启发式增加起点与Or-opt链长后仍约2ms，展示“精确小规模、启发式较大规模”的分工。
    // ---------- large: 16 vertices (depot + 15 customers) ----------
    {
        vector<Point> pts = makeRandomPoints(16, 20261222u);
        arrayWGraph<double> g(16);
        buildGraphFromPoints(g, pts);

        Clock::time_point t0 = Clock::now();
        TSPResult dp = solveTSP(g);
        double tDP = msSince(t0);
        t0 = Clock::now();
        TSPResult h = solveTSPNN2Opt(g);
        double tH = msSince(t0);

        cout << "== large (n=16) ==" << endl;
        cout << "edges = " << g.numberOfEdges() << endl;
        cout << "DP     : cost=" << dp.cost << " ms=" << tDP << " tour=";
        printTour(dp.tour); cout << endl;
        cout << "NN+2opt: cost=" << h.cost << " ms=" << tH
             << " gap=" << (h.cost - dp.cost) / dp.cost * 100.0 << "%" << endl;
        cout << endl;
    }

    // ================== 算例4：小规模精确CVRP对比增强启发式 ==================
    // n=10（仓库1+9客户），K=3，Q=50；需求数组1-based：dem[1]=0仓库不使用，dem[2..10]给定。
    // 先solveVRP得ExactOptimal及精确最优值、下界、各车路线；再solveVRPSavings得启发式解，
    // 输出两者gap=0可能说明小例找到最优，但状态仍只能标HEURISTIC_FEASIBLE。
    // 输出可行起点数x/10、ILS严格改进轮数y/32，以及相对宽松下界的gapToLB（勿当真实最优gap）。
    // 空路线是允许的（车辆数上限K）；精确解若少于K辆非空也是合法的。
    // ---------- VRP: 10 vertices (depot + 9 customers), 3 vehicles, Q=50 ----------
    {
        vector<Point> pts = makeRandomPoints(10, 20261223u);
        arrayWGraph<double> g(10);
        buildGraphFromPoints(g, pts);

        vector<double> dem(11, 0.0);
        double dd[9] = {12, 18, 15, 20, 10, 14, 16, 11, 13};
        for (int i = 0; i < 9; ++i) dem[i + 2] = dd[i];

        Clock::time_point t0 = Clock::now();
        VRPResult v = solveVRP(g, dem, 3, 50.0);
        double tV = msSince(t0);

        cout << "== VRP (n=10: depot 1 + 9 customers), K=3, Q=50 ==" << endl;
        cout << "totalCost=" << v.totalCost << " ms=" << tV
             << " status=" << vrpStatusName(v.status)
             << " lowerBound=" << v.lowerBound << endl;
        for (size_t k = 0; k < v.routes.size(); ++k)
        {
            cout << "vehicle " << (k + 1) << " load=" << setprecision(0) << v.loads[k]
                 << setprecision(3) << " : ";
            if (v.routes[k].empty()) cout << "(unused)";
            else printTour(v.routes[k]);
            cout << endl;
        }

        Clock::time_point t1 = Clock::now();
        VRPResult hv = solveVRPSavings(g, dem, 3, 50.0);
        double tS = msSince(t1);
        cout << "Multi-start savings/insertion + VND(2-opt/Or-opt/relocate/swap/2-opt*) + ILS: totalCost=" << hv.totalCost
             << " ms=" << tS << " status=" << vrpStatusName(hv.status)
             << " feasibleStarts=" << hv.startsFeasible << "/" << hv.startsTried
             << " ILSimproved=" << hv.ilsImprovements << "/" << hv.ilsRounds
             << " gapToLB=" << setprecision(2) << vrpGapToLowerBoundPercent(hv.totalCost, hv.lowerBound) << "%"
             << setprecision(3);
        if (hv.hasSolution() && v.hasSolution() && v.totalCost > 0.0)
            cout << " gap=" << (hv.totalCost - v.totalCost) / v.totalCost * 100.0 << "%";
        cout << endl;
        for (size_t k = 0; k < hv.routes.size(); ++k)
        {
            if (hv.routes[k].empty()) continue;
            cout << "vehicle " << (k + 1) << " load=" << setprecision(0) << hv.loads[k]
                 << setprecision(3) << " : ";
            printTour(hv.routes[k]);
            cout << endl;
        }
        cout << endl;
    }

    // ================== 算例5：30客户较大规模启发式CVRP ==================
    // n=31（仓库1+30客户，m=30>16不能用精确DP），K=4，Q=100。
    // 客户需求用独立种子999生成 5+rand()%16，范围5..20，总需求应为382（测试亦核对）。
    // 调用最终solveVRPSavings：7个λ节约法+3个最便宜插入起点 -> VND -> 32轮ILS。
    // 若hasSolution为false，打印note（HeuristicFailed不等于不可行）；可行则统计使用车辆数、
    // 展示每条路线访问顺序、装载量、停靠客户数(stops=路线长度-2，去掉首尾仓库)。
    // ---------- larger VRP by Clarke-Wright savings: 1 depot + 30 customers ----------
    {
        vector<Point> pts = makeRandomPoints(31, 20261224u);
        arrayWGraph<double> g(31);
        buildGraphFromPoints(g, pts);
        vector<double> dem(32, 0.0);
        srand(999u);
        double totalDemand = 0.0;
        for (int c = 2; c <= 31; ++c) { dem[c] = 5 + rand() % 16; totalDemand += dem[c]; }

        Clock::time_point t0 = Clock::now();
        VRPResult hv = solveVRPSavings(g, dem, 4, 100.0);
        double tS = msSince(t0);
        cout << "== VRP large (n=31: depot 1 + 30 customers), K=4, Q=100 ==" << endl;
        cout << "totalDemand=" << totalDemand << " totalCost=" << hv.totalCost
             << " ms=" << tS << " status=" << vrpStatusName(hv.status)
             << " lowerBound=" << hv.lowerBound
             << " gapToLB=" << setprecision(2) << vrpGapToLowerBoundPercent(hv.totalCost, hv.lowerBound) << "%"
             << setprecision(3)
             << " feasibleStarts=" << hv.startsFeasible << "/" << hv.startsTried
             << " ILSimproved=" << hv.ilsImprovements << "/" << hv.ilsRounds << endl;
        if (!hv.hasSolution())
        {
            cout << "note: " << hv.note << endl;
            cout << endl;
        }
        int used = 0;
        for (size_t k = 0; k < hv.routes.size(); ++k)
        {
            if (hv.routes[k].empty()) continue;
            ++used;
            cout << "vehicle " << (k + 1) << " load=" << setprecision(0) << hv.loads[k]
                 << setprecision(3) << " stops=" << (hv.routes[k].size() - 2)
                 << " : ";
            printTour(hv.routes[k]);
            cout << endl;
        }
        cout << "vehicles used = " << used << " / 4" << endl;
        cout << endl;
    }

    return 0;   // 全部固定演示完成，0表示正常退出
}
