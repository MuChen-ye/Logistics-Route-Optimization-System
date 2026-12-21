// route/vrp.hpp -- capacitated VRP (CVRP) on arrayWGraph<long long>.
//
// One depot (vertex 1), customers 2..n with a demand, a fleet of identical
// vehicles of capacity Q.  Every customer is visited exactly once; every
// route starts and ends at the depot; the total distance is minimised.
//
// Algorithm: Clarke-Wright savings
//   s(i,j) = d(1,i) + d(1,j) - d(i,j)
//   sort the pairs by decreasing saving and merge two routes (i at one end
//   of its route, j at one end of its route) whenever the merged load fits
//   the vehicle capacity.  Each merged route is then polished with 2-opt.
// The result is a FEASIBLE HEURISTIC solution, not necessarily optimal.

#ifndef ROUTE_VRP_HPP
#define ROUTE_VRP_HPP

#include <algorithm>
#include <stdexcept>
#include <string>
#include <vector>

#include "../arrayWGraph.h"
#include "instance.hpp"
#include "tsp.hpp"

namespace route {

struct VrpResult {
    std::vector<std::vector<int>> routes;  // each closed: 1 ... 1
    long long cost = 0;
    int vehicles_used = 0;
    bool feasible = false;
    std::string note;
};

// Full independent check of a CVRP solution.
inline bool validate_vrp(const arrayWGraph<long long>& g,
                         const std::vector<long long>& demand,
                         long long capacity,
                         const std::vector<std::vector<int>>& routes,
                         long long* costOut = nullptr,
                         std::string* why = nullptr) {
    const int n = g.numberOfVertices();
    auto fail = [&](const std::string& m) {
        if (why) *why = m;
        return false;
    };
    if (static_cast<int>(demand.size()) < n + 1) return fail("demand array too short");

    std::vector<int> seen(n + 1, 0);
    long long cost = 0;
    for (std::size_t r = 0; r < routes.size(); ++r) {
        const std::vector<int>& v = routes[r];
        if (v.size() < 3) return fail("route " + std::to_string(r) + " is too short");
        if (v.front() != 1 || v.back() != 1)
            return fail("route " + std::to_string(r) + " must start and end at the depot");
        long long load = 0;
        for (std::size_t k = 1; k + 1 < v.size(); ++k) {
            int u = v[k];
            if (u < 2 || u > n) return fail("route contains an invalid customer");
            if (seen[u]) return fail("customer " + std::to_string(u) + " is visited twice");
            seen[u] = 1;
            load += demand[u];
        }
        if (load > capacity) return fail("route " + std::to_string(r) + " exceeds the capacity");
        for (std::size_t k = 0; k + 1 < v.size(); ++k) {
            long long w = 0;
            if (!g.getWeight(v[k], v[k + 1], w))
                return fail("route uses a missing edge");
            cost += w;
        }
    }
    for (int u = 2; u <= n; ++u)
        if (!seen[u]) return fail("customer " + std::to_string(u) + " is not served");

    if (costOut) *costOut = cost;
    if (why) why->clear();
    return true;
}

// Clarke-Wright savings heuristic (+ per-route 2-opt).
inline VrpResult vrp_savings(const arrayWGraph<long long>& g,
                             const std::vector<long long>& demand,
                             long long capacity) {
    const int n = g.numberOfVertices();
    if (n < 2) throw std::invalid_argument("vrp_savings: need at least 2 vertices");
    for (int i = 2; i <= n; ++i)
        if (demand[i] > capacity)
            throw std::invalid_argument("vrp_savings: a single customer exceeds the capacity");

    auto W = [&](int a, int b) -> long long {
        long long w = 0;
        if (!g.getWeight(a, b, w)) throw std::runtime_error("vrp_savings: missing edge");
        return w;
    };

    struct Saving { long long s; int i, j; };
    std::vector<Saving> sav;
    sav.reserve(static_cast<std::size_t>(n - 1) * (n - 2) / 2);
    for (int i = 2; i <= n; ++i)
        for (int j = i + 1; j <= n; ++j)
            sav.push_back({W(1, i) + W(1, j) - W(i, j), i, j});

    std::sort(sav.begin(), sav.end(), [](const Saving& a, const Saving& b) {
        if (a.s != b.s) return a.s > b.s;
        if (a.i != b.i) return a.i < b.i;
        return a.j < b.j;
    });

    // seq[r] is the sequence of customers of route r (without the depot).
    std::vector<std::vector<int>> seq(n + 1);
    std::vector<int> rid(n + 1, 0);
    std::vector<long long> load(n + 1, 0);
    std::vector<char> alive(n + 1, 0);

    for (int c = 2; c <= n; ++c) {
        seq[c] = {c};
        rid[c] = c;
        load[c] = demand[c];
        alive[c] = 1;
    }

    for (const Saving& sv : sav) {
        const int i = sv.i, j = sv.j;
        const int ri = rid[i], rj = rid[j];
        if (ri == rj) continue;

        const bool iFront = (seq[ri].front() == i), iBack = (seq[ri].back() == i);
        if (!iFront && !iBack) continue;       // i is not an endpoint
        const bool jFront = (seq[rj].front() == j), jBack = (seq[rj].back() == j);
        if (!jFront && !jBack) continue;       // j is not an endpoint
        if (load[ri] + load[rj] > capacity) continue;

        std::vector<int> left = seq[ri];
        if (!iBack) std::reverse(left.begin(), left.end());   // ends with i
        std::vector<int> right = seq[rj];
        if (!jFront) std::reverse(right.begin(), right.end()); // starts with j
        left.insert(left.end(), right.begin(), right.end());

        seq[ri] = std::move(left);
        load[ri] += load[rj];
        for (int v : seq[ri]) rid[v] = ri;
        seq[rj].clear();
        alive[rj] = 0;
    }

    // polish each route with 2-opt (depot 1 stays fixed at the beginning)
    for (int r = 2; r <= n; ++r) {
        if (!alive[r] || seq[r].size() < 3) continue;
        std::vector<int> t;
        t.reserve(seq[r].size() + 1);
        t.push_back(1);
        t.insert(t.end(), seq[r].begin(), seq[r].end());
        tsp_two_opt_improve(g, t);
        seq[r].assign(t.begin() + 1, t.end());
    }

    VrpResult res;
    for (int r = 2; r <= n; ++r) {
        if (!alive[r]) continue;
        std::vector<int> closed;
        closed.reserve(seq[r].size() + 2);
        closed.push_back(1);
        closed.insert(closed.end(), seq[r].begin(), seq[r].end());
        closed.push_back(1);
        res.routes.push_back(std::move(closed));
    }
    res.vehicles_used = static_cast<int>(res.routes.size());

    std::string why;
    res.feasible = validate_vrp(g, demand, capacity, res.routes, &res.cost, &why);
    res.note = res.feasible ? "feasible (heuristic, not necessarily optimal)" : why;
    return res;
}

} // namespace route

#endif // ROUTE_VRP_HPP
