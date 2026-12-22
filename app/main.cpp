// app/main.cpp
// Demo runner for the logistics application on top of arrayWGraph<double>.
// Output is plain text (redirect to docs/app_results.txt when saving results).
//
// Build:
//   g++ -std=c++11 -O2 -I src -I src/sahni app/main.cpp -o build/logistics_demo.exe

#include <iostream>
#include <vector>
#include <iomanip>
#include <chrono>
#include <cstdlib>
#include "logistics.h"

using namespace std;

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

static void printTour(const vector<int>& t)
{
    for (size_t i = 0; i < t.size(); ++i)
        cout << (i ? " -> " : "") << t[i];
}

typedef chrono::steady_clock Clock;
static double msSince(Clock::time_point t0)
{
    return chrono::duration_cast<chrono::duration<double, milli> >(Clock::now() - t0).count();
}

int main()
{
    cout << fixed << setprecision(3);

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

    return 0;
}
