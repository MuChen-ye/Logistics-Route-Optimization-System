// test_logistics.cpp
// Unit tests for src/logistics.h (build graph from points, TSP DP / brute / NN+2opt, CVRP).
// Build:
//   g++ -std=c++11 -I src -I src/sahni tests/test_logistics.cpp -o build/test_logistics.exe

#include <iostream>
#include <vector>
#include <cmath>
#include "logistics.h"

using namespace std;

static int checks = 0, failures = 0;
#define CHECK(cond) \
    do { ++checks; if (!(cond)) { ++failures; \
        cout << "FAIL line " << __LINE__ << ": " #cond << endl; } } while (0)

static bool closeTo(double a, double b) { return fabs(a - b) < 1e-9; }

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
                CHECK(polishRoute2Opt(copyRoutes[k], hw) == false);
        CHECK(relocateOnce(copyRoutes, copyLoads, demInternal, 50.0, hw) == false);
        CHECK(swapOnce(copyRoutes, copyLoads, demInternal, 50.0, hw) == false);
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
        // Total demand 40 <= K*Q = 42 and an exact solution of cost 38.153... exists,
        // but this greedy merge order cannot pack the customers into K=2 routes.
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
        VRPResult hv = solveVRPSavings(g, dem, 2, 21.0);
        CHECK(hv.status == VRPStatus::HeuristicFailed);
        CHECK(!hv.hasSolution() && std::isinf(hv.totalCost));
        CHECK(hv.note.find("NOT proven") != string::npos);
    }

    // ---------- exact CVRP worst-size guard: m=14 customers, K=4 ----------
    {
        const int m14 = 14;
        vector<Point> pts = makeRandomPoints(m14 + 1, 20261230u);
        arrayWGraph<double> g(m14 + 1);
        buildGraphFromPoints(g, pts);
        vector<double> dem(m14 + 2, 0.0);
        for (int c = 2; c <= m14 + 1; ++c) dem[c] = 1.0;
        VRPResult v = solveVRP(g, dem, 4, 14.0);   // every customer subset fits one vehicle
        CHECK(v.status == VRPStatus::ExactOptimal && v.isExact() && v.hasSolution());
        CHECK(v.routes.size() == 4 && std::isfinite(v.totalCost) && v.totalCost > 0.0);
        int used = 0; double loadSum = 0.0; vector<int> seen(m14 + 2, 0);
        for (size_t k = 0; k < v.routes.size(); ++k)
        {
            loadSum += v.loads[k];
            CHECK(v.loads[k] <= 14.0 + 1e-9);
            if (!v.routes[k].empty())
            {
                ++used;
                CHECK(v.routes[k].front() == 1 && v.routes[k].back() == 1);
                for (size_t i = 1; i + 1 < v.routes[k].size(); ++i) seen[v.routes[k][i]]++;
            }
        }
        CHECK(used <= 4 && closeTo(loadSum, 14.0));
        for (int c = 2; c <= 15; ++c) CHECK(seen[c] == 1);
    }

    cout << "logistics checks: " << checks << ", failures: " << failures << endl;
    return failures == 0 ? 0 : 1;
}
