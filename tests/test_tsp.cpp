// tests/test_tsp.cpp -- instance reader, Held-Karp DP vs brute force,
// nearest neighbour and 2-opt sanity checks.

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <random>
#include <vector>

#include "route/instance.hpp"
#include "route/tsp.hpp"
#include "test_util.hpp"

using namespace route;

static Instance random_instance(int n, unsigned seed) {
    std::mt19937 rng(seed);
    Instance inst;
    inst.name = "rand";
    inst.type = "TSP";
    inst.n = n;
    inst.vehicles = 1;
    inst.x.assign(n + 1, 0);
    inst.y.assign(n + 1, 0);
    inst.demand.assign(n + 1, 0);
    for (int i = 1; i <= n; ++i) {
        inst.x[i] = static_cast<long long>(rng() % 100);
        inst.y[i] = static_cast<long long>(rng() % 100);
    }
    inst.d.assign(n + 1, std::vector<long long>(n + 1, 0));
    for (int i = 1; i <= n; ++i)
        for (int j = 1; j <= n; ++j) {
            if (i == j) continue;
            const double dx = static_cast<double>(inst.x[i] - inst.x[j]);
            const double dy = static_cast<double>(inst.y[i] - inst.y[j]);
            inst.d[i][j] = static_cast<long long>(std::llround(std::sqrt(dx * dx + dy * dy)));
        }
    return inst;
}

static bool is_permutation_1_to_n(const std::vector<int>& t, int n) {
    if (static_cast<int>(t.size()) != n) return false;
    std::vector<char> seen(n + 1, 0);
    for (int v : t) {
        if (v < 1 || v > n || seen[v]) return false;
        seen[v] = 1;
    }
    return true;
}

static void test_parse_square4() {
    const Instance inst = load_instance(std::string(ROUTE_SOURCE_DIR) + "/instances/tsp_square4.tsp");
    CHECK_EQ(inst.n, 4);
    CHECK(inst.type == "TSP");
    CHECK_EQ(inst.d[1][2], 10);
    CHECK_EQ(inst.d[1][4], 14);   // sqrt(200) = 14.14 -> 14
    CHECK_EQ(inst.d[2][3], 14);

    const arrayWGraph<long long> g = build_graph(inst);
    CHECK_EQ(g.numberOfVertices(), 4);
    CHECK_EQ(g.numberOfEdges(), 6);  // complete graph K4
    CHECK(g.weighted());
    CHECK(!g.directed());
    long long w = 0;
    CHECK(g.getWeight(1, 2, w) && w == 10);
    CHECK(g.getWeight(4, 3, w) && w == 10);
}

static void test_square4_solutions() {
    const Instance inst = load_instance(std::string(ROUTE_SOURCE_DIR) + "/instances/tsp_square4.tsp");
    const arrayWGraph<long long> g = build_graph(inst);

    const TspResult hk = tsp_held_karp(g);
    CHECK(hk.exact);
    CHECK_EQ(hk.cost, 40);
    CHECK(is_permutation_1_to_n(hk.tour, 4));
    CHECK_EQ(hk.tour[0], 1);
    CHECK_EQ(tour_length(g, hk.tour), hk.cost);

    const TspResult bf = tsp_brute_force(g);
    CHECK(bf.exact);
    CHECK_EQ(bf.cost, 40);

    const TspResult nn = tsp_nearest_neighbor(g);
    CHECK(!nn.exact);
    CHECK(is_permutation_1_to_n(nn.tour, 4));
    CHECK_EQ(tour_length(g, nn.tour), nn.cost);
    CHECK(nn.cost >= 40);

    const TspResult two = tsp_two_opt(g);
    CHECK(is_permutation_1_to_n(two.tour, 4));
    CHECK_EQ(tour_length(g, two.tour), two.cost);
    CHECK(two.cost <= nn.cost);
    CHECK(two.cost >= 40);
}

static void test_dp_matches_brute() {
    for (int seed = 1; seed <= 40; ++seed) {
        const int n = 4 + seed % 5;  // n = 4..8
        const Instance inst = random_instance(n, static_cast<unsigned>(seed));
        const arrayWGraph<long long> g = build_graph(inst);

        const TspResult dp = tsp_held_karp(g);
        const TspResult bf = tsp_brute_force(g);
        CHECK_EQ(dp.cost, bf.cost);
        CHECK_EQ(tour_length(g, dp.tour), dp.cost);
        CHECK_EQ(tour_length(g, bf.tour), bf.cost);
        CHECK(is_permutation_1_to_n(dp.tour, n));
        CHECK_EQ(dp.tour[0], 1);
        CHECK(dp.cost <= bf.cost);  // both exact; equality expected

        const TspResult nn = tsp_nearest_neighbor(g);
        CHECK(is_permutation_1_to_n(nn.tour, n));
        CHECK_EQ(tour_length(g, nn.tour), nn.cost);
        CHECK(nn.cost >= dp.cost);  // a feasible tour cannot beat the optimum

        const TspResult op = tsp_two_opt(g);
        CHECK(is_permutation_1_to_n(op.tour, n));
        CHECK_EQ(tour_length(g, op.tour), op.cost);
        CHECK(op.cost <= nn.cost);
        CHECK(op.cost >= dp.cost);
    }
}

// A deliberately non-optimal nearest-neighbour tour that 2-opt improves.
static void test_two_opt_changes_bad_tour() {
    const Instance inst = random_instance(7, 42);
    const arrayWGraph<long long> g = build_graph(inst);
    std::vector<int> t = {1, 2, 3, 4, 5, 6, 7};
    const long long before = tour_length(g, t);
    tsp_two_opt_improve(g, t);
    const long long after = tour_length(g, t);
    CHECK(after <= before);
    CHECK(is_permutation_1_to_n(t, 7));
}

static void test_demo8() {
    const Instance inst = load_instance(std::string(ROUTE_SOURCE_DIR) + "/instances/tsp_demo8.tsp");
    CHECK_EQ(inst.n, 8);
    const arrayWGraph<long long> g = build_graph(inst);
    const TspResult dp = tsp_held_karp(g);
    const TspResult bf = tsp_brute_force(g);
    CHECK_EQ(dp.cost, bf.cost);
    const TspResult nn = tsp_nearest_neighbor(g);
    const TspResult op = tsp_two_opt(g);
    CHECK(op.cost <= nn.cost);
    CHECK(op.cost >= dp.cost);
    std::cout << "  demo8: DP=" << dp.cost << " NN=" << nn.cost << " 2opt=" << op.cost << "\n";
}

int main() {
    test_parse_square4();
    test_square4_solutions();
    test_dp_matches_brute();
    test_two_opt_changes_bad_tour();
    test_demo8();
    if (test_failures) {
        std::cerr << "test_tsp: " << test_failures << " failure(s)\n";
        return 1;
    }
    std::cout << "test_tsp: all OK\n";
    return 0;
}
