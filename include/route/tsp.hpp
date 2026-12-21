// route/tsp.hpp -- symmetric TSP on our arrayWGraph<long long>.
//
// Algorithms
//   * Held-Karp state-compressed DP : exact, O(n^2 2^n) time, O(n 2^n) space
//   * brute force                    : exact, for cross-checking on tiny n
//   * nearest neighbour (NN)         : O(n^2), produces a feasible tour
//   * 2-opt local search             : improves a tour by reversing segments
//
// All tours are std::vector<int> of vertices 1..n; the tour starts at 1 and
// lists every vertex exactly once (the closing edge back to 1 is implicit).

#ifndef ROUTE_TSP_HPP
#define ROUTE_TSP_HPP

#include <algorithm>
#include <chrono>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "../arrayWGraph.h"
#include "instance.hpp"

namespace route {

struct TspResult {
    std::vector<int> tour;
    long long cost = 0;
    std::string algorithm;
    bool exact = false;
    double elapsed_ms = 0.0;
};

inline double epoch_ms() {
    using namespace std::chrono;
    return duration<double, std::milli>(steady_clock::now().time_since_epoch()).count();
}

// Sum of the closed tour: t[0] -> t[1] -> ... -> t[n-1] -> t[0].
inline long long tour_length(const arrayWGraph<long long>& g, const std::vector<int>& tour) {
    const int n = g.numberOfVertices();
    if (static_cast<int>(tour.size()) != n || n < 1)
        throw std::invalid_argument("tour_length: tour must contain every vertex once");
    long long total = 0, w = 0;
    for (int i = 0; i < n; ++i) {
        int a = tour[i];
        int b = tour[(i + 1) % n];
        if (!g.getWeight(a, b, w))
            throw std::invalid_argument("tour_length: tour uses an edge that does not exist");
        total += w;
    }
    return total;
}

inline TspResult tsp_nearest_neighbor(const arrayWGraph<long long>& g) {
    const int n = g.numberOfVertices();
    if (n < 2) throw std::invalid_argument("tsp_nearest_neighbor: need at least 2 vertices");
    const double t0 = epoch_ms();

    TspResult r;
    r.algorithm = "nearest neighbour";
    r.exact = false;
    std::vector<char> used(n + 1, 0);
    r.tour.reserve(n);
    r.tour.push_back(1);
    used[1] = 1;

    for (int k = 1; k < n; ++k) {
        const int cur = r.tour.back();
        int bestV = -1;
        long long bestW = 0, w = 0;
        for (int v = 2; v <= n; ++v) {
            if (used[v]) continue;
            if (!g.getWeight(cur, v, w)) continue;
            if (bestV == -1 || w < bestW || (w == bestW && v < bestV)) {
                bestW = w;
                bestV = v;
            }
        }
        if (bestV == -1) throw std::invalid_argument("tsp_nearest_neighbor: graph is not complete");
        r.tour.push_back(bestV);
        used[bestV] = 1;
    }
    r.cost = tour_length(g, r.tour);
    r.elapsed_ms = epoch_ms() - t0;
    return r;
}

// One full pass of the classic 2-opt neighbourhood over a symmetric tour.
// Reverses t[i..j] whenever the exchange
//       (t[i-1],t[i]) + (t[j],t[j+1])  ->  (t[i-1],t[j]) + (t[i],t[j+1])
// strictly shortens the tour.  Repeats until no improving reversal exists.
// tour[0] stays fixed.  Returns true iff the tour was changed at least once.
inline bool tsp_two_opt_improve(const arrayWGraph<long long>& g, std::vector<int>& tour) {
    const int n = static_cast<int>(tour.size());
    bool any = false;
    bool improved = true;
    while (improved) {
        improved = false;
        for (int i = 1; i + 1 < n; ++i) {
            for (int j = i + 1; j < n; ++j) {
                const int a = tour[i - 1], b = tour[i];
                const int c = tour[j], e = tour[(j + 1) % n];
                long long wab, wac, wbe, wce;
                if (!g.getWeight(a, b, wab) || !g.getWeight(a, c, wac) ||
                    !g.getWeight(b, e, wbe) || !g.getWeight(c, e, wce))
                    continue;
                const long long delta = wac + wbe - wab - wce;
                if (delta < 0) {
                    std::reverse(tour.begin() + i, tour.begin() + j + 1);
                    improved = true;
                    any = true;
                }
            }
        }
    }
    return any;
}

// NN initial tour + 2-opt local search.
inline TspResult tsp_two_opt(const arrayWGraph<long long>& g) {
    const double t0 = epoch_ms();
    TspResult r = tsp_nearest_neighbor(g);
    tsp_two_opt_improve(g, r.tour);
    r.cost = tour_length(g, r.tour);
    r.algorithm = "nearest neighbour + 2-opt";
    r.exact = false;
    r.elapsed_ms = epoch_ms() - t0;
    return r;
}

// Brute force over all (n-1)! permutations.  Fine for n <= 10.
inline TspResult tsp_brute_force(const arrayWGraph<long long>& g) {
    const int n = g.numberOfVertices();
    if (n < 2) throw std::invalid_argument("tsp_brute_force: need at least 2 vertices");
    if (n > 10) throw std::invalid_argument("tsp_brute_force: n > 10 is too large, use Held-Karp");
    const double t0 = epoch_ms();

    std::vector<int> rest;
    for (int v = 2; v <= n; ++v) rest.push_back(v);
    std::sort(rest.begin(), rest.end());

    TspResult r;
    r.algorithm = "brute force";
    r.exact = true;
    r.cost = std::numeric_limits<long long>::max();
    std::vector<int> tour;
    tour.reserve(n);

    do {
        tour.clear();
        tour.push_back(1);
        tour.insert(tour.end(), rest.begin(), rest.end());
        const long long len = tour_length(g, tour);
        if (len < r.cost) { r.cost = len; r.tour = tour; }
    } while (std::next_permutation(rest.begin(), rest.end()));

    r.elapsed_ms = epoch_ms() - t0;
    return r;
}

// Held-Karp state compressed DP (exact).
//   dp[mask][j] = minimum length of a path that starts at vertex 1, visits
//                 exactly the customers in `mask` and ends at customer j.
//   Customers are vertices 2..n (bit j-1 corresponds to vertex j+1).
//   Answer = min_j dp[(1<<m)-1][j] + w(customer j, 1).
// Time O(m^2 2^m), space O(m 2^m), m = n-1.  n <= 20 is enforced.
inline TspResult tsp_held_karp(const arrayWGraph<long long>& g) {
    const int n = g.numberOfVertices();
    if (n < 2) throw std::invalid_argument("tsp_held_karp: need at least 2 vertices");
    if (n > 20) throw std::invalid_argument("tsp_held_karp: n > 20 is too large; use a heuristic");
    const double t0 = epoch_ms();

    const int m = n - 1;
    const std::size_t full = std::size_t(1) << m;
    const long long INF = std::numeric_limits<long long>::max() / 4;

    auto W = [&](int a, int b) -> long long {
        long long w = 0;
        if (!g.getWeight(a, b, w)) throw std::runtime_error("tsp_held_karp: missing edge");
        return w;
    };

    std::vector<long long> dp(full * static_cast<std::size_t>(m), INF);
    std::vector<signed char> par(full * static_cast<std::size_t>(m), -1);

    for (int j = 0; j < m; ++j)
        dp[(std::size_t(1) << j) * m + j] = W(1, j + 2);

    for (std::size_t mask = 1; mask < full; ++mask) {
        for (int j = 0; j < m; ++j) {
            if (!(mask & (std::size_t(1) << j))) continue;
            const std::size_t pm = mask ^ (std::size_t(1) << j);
            if (pm == 0) continue;  // singleton base case already filled
            long long best = INF;
            int bestI = -1;
            for (int i = 0; i < m; ++i) {
                if (!(pm & (std::size_t(1) << i))) continue;
                const long long cand = dp[pm * m + i] + W(i + 2, j + 2);
                if (cand < best) { best = cand; bestI = i; }
            }
            dp[mask * m + j] = best;
            par[mask * m + j] = static_cast<signed char>(bestI);
        }
    }

    long long bestCost = INF;
    int last = -1;
    for (int j = 0; j < m; ++j) {
        const long long cand = dp[(full - 1) * m + j] + W(j + 2, 1);
        if (cand < bestCost) { bestCost = cand; last = j; }
    }

    TspResult r;
    r.algorithm = "Held-Karp DP";
    r.exact = true;
    r.cost = bestCost;
    r.tour.reserve(n);
    std::vector<int> rev;
    rev.reserve(m);
    std::size_t mask = full - 1;
    int j = last;
    while (true) {
        rev.push_back(j + 2);
        const int pj = par[mask * m + j];
        mask ^= (std::size_t(1) << j);
        if (mask == 0) break;
        j = pj;
    }
    std::reverse(rev.begin(), rev.end());
    r.tour.push_back(1);
    r.tour.insert(r.tour.end(), rev.begin(), rev.end());
    r.elapsed_ms = epoch_ms() - t0;
    return r;
}

} // namespace route

#endif // ROUTE_TSP_HPP
